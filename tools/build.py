#!/usr/bin/env python3
"""Ninja + PCH + Unity build system for Ironlark Webots.

Builds glad, libode, libwren, libController, webots-bin, webots-gate,
and the in-process ABI v2 probe plugin directly from source (no Makefiles).
"""

from __future__ import annotations

import argparse
import hashlib
import os
import pathlib
import re
import shutil
import subprocess
import sys
import tarfile
import time
import urllib.request

ROOT = pathlib.Path(__file__).resolve().parent.parent
SRC_WEBOTS = ROOT / "src" / "webots"
SRC_WREN = ROOT / "src" / "wren"
SRC_ODE = ROOT / "src" / "ode"
SRC_GLAD = ROOT / "src" / "glad"
SRC_CTRL = ROOT / "src" / "controller" / "c"

WEBOTS_SUBDIRS = [
    "app",
    "control",
    "core",
    "widgets",
    "editor",
    "engine",
    "external/siphash",
    "gui",
    "maths",
    "nodes",
    "nodes/utils",
    "ode",
    "wren",
    "plugins",
    "scene_tree",
    "sound",
    "user_commands",
    "vrml",
    "util",
    "external/compilation_timestamp",
]

EXCEPTION_FILES = {
    "WbApplication.cpp",
    "WbConcreteNodeFactory.cpp",
    "WbMesh.cpp",
    "WbNodeEditor.cpp",
    "WbNodeOperations.cpp",
    "WbNodeUtilities.cpp",
    "WbRobot.cpp",
    "WbSimulationWorld.cpp",
    "WbSingleTaskApplication.cpp",
    "WbSolid.cpp",
    "WbSphere.cpp",
    "WbWorld.cpp",
    "WbWorldInfo.cpp",
}

HOT_WEBOTS_FILES = {
    # Per-step physics, sensor/LiDAR compute, mesh, VRML parser & maths inner loops
    "engine/WbSimulationWorld.cpp",
    "engine/WbSimulationCluster.cpp",
    "control/WbControlledWorld.cpp",
    "control/WbController.cpp",
    "nodes/WbSolid.cpp",
    "nodes/WbMatter.cpp",
    "nodes/WbGeometry.cpp",
    "nodes/WbPose.cpp",
    "nodes/WbLidar.cpp",
    "nodes/WbSensor.cpp",
    "nodes/WbMotor.cpp",
    "nodes/WbRotationalMotor.cpp",
    "nodes/WbImageTexture.cpp",
    "nodes/utils/WbWorld.cpp",
    "nodes/utils/WbDxtCompressor.cpp",
    "nodes/utils/WbTriangleMesh.cpp",
    "wren/WbWrenCamera.cpp",
    "wren/WbWrenOpenGlContext.cpp",
    "vrml/WbTokenizer.cpp",
    "vrml/WbToken.cpp",
    "vrml/WbParser.cpp",
    "vrml/WbNodeReader.cpp",
    "vrml/WbMFVector3.cpp",
    "vrml/WbMFVector2.cpp",
    "vrml/WbMFInt.cpp",
    "vrml/WbMFDouble.cpp",
    "maths/WbMatrix3.cpp",
    "maths/WbMatrix4.cpp",
    "maths/WbRotation.cpp",
    "maths/WbMathsUtilities.cpp",
    "gui/WbWrenWindow.cpp",
}

Q_OBJECT_RE = re.compile(r"\bQ_OBJECT\b")


def discover_webots_sources() -> tuple[list[pathlib.Path], list[pathlib.Path]]:
    """Discover all compiled src/webots/*.cpp files and matching Q_OBJECT headers."""
    all_cpp: list[pathlib.Path] = []
    qt_headers: list[pathlib.Path] = []
    for sub in WEBOTS_SUBDIRS:
        d = SRC_WEBOTS / sub
        if not d.is_dir():
            continue
        for p in sorted(d.glob("*.cpp")):
            all_cpp.append(p)
            hpp = p.with_suffix(".hpp")
            if hpp.exists() and Q_OBJECT_RE.search(hpp.read_text(errors="ignore")):
                qt_headers.append(hpp)
    return all_cpp, qt_headers


def extract_conflict_keys(path: pathlib.Path, allow_using: set[str] | None = None) -> tuple[set[str], bool]:
    """Extract file-scope static/global/macro/using symbols that could collide in a unity TU."""
    txt = path.read_text(errors="ignore")
    allow_using = allow_using or set()
    keys: set[str] = set()
    isolate = bool(
        re.search(r"#define\s+STB_\w+_IMPLEMENTATION", txt)
        or re.search(r"#include\s*<X11/", txt)
        or re.search(r'#include\s*"WbOIS', txt)
        or re.search(r"^\s*#undef\s+", txt, re.M)
    )
    for ns in re.findall(r"^\s*using\s+namespace\s+([^;\s]+)\s*;", txt, re.M):
        if ns not in allow_using:
            isolate = True

    skip = ("if", "for", "while", "return", "new", "delete", "struct", "class", "enum", "else")
    for m in re.finditer(
        r"^(?:static|const|constexpr)\s+(?:const\s+)?(?:inline\s+)?[\w:<>*&\s]+\b([A-Za-z_]\w*)\s*(?:[=(;\[]|$)",
        txt,
        re.M,
    ):
        if m.group(1) not in skip:
            keys.add("sym:" + m.group(1))
    for m in re.finditer(r"^[A-Za-z_][\w:<>]*\s+[*&\s]*([A-Za-z_]\w*)\s*=", txt, re.M):
        if m.group(1) not in skip:
            keys.add("sym:" + m.group(1))
    for m in re.finditer(r"^\s*#define\s+([A-Za-z_]\w*)", txt, re.M):
        keys.add("mac:" + m.group(1))
    if re.search(r"^\s*namespace\s*\{", txt, re.M):
        for m in re.finditer(
            r"^\s*(?:const\s+|static\s+|inline\s+)?[\w:<>*&]+\s+([A-Za-z_]\w*)\s*[=(;\[]",
            txt,
            re.M,
        ):
            keys.add("anon:" + m.group(1))
    return keys, isolate


def pack_unity_batches(
    files: list[pathlib.Path],
    target_batches: int,
    always_isolate: set[str] | None = None,
    allow_using: set[str] | None = None,
) -> tuple[list[list[pathlib.Path]], list[pathlib.Path]]:
    """Conflict-aware balanced bin-packing of C/C++ files into unity TUs."""
    always_isolate = always_isolate or set()
    isolated: list[pathlib.Path] = []
    batchable: list[tuple[int, pathlib.Path, set[str]]] = []

    for f in files:
        keys, iso = extract_conflict_keys(f, allow_using=allow_using)
        if iso or f.name in always_isolate:
            isolated.append(f)
        else:
            batchable.append((f.stat().st_size, f, keys))

    batchable.sort(key=lambda x: -x[0])
    batches: list[list[pathlib.Path]] = [[] for _ in range(max(1, target_batches))]
    batch_sizes = [0] * len(batches)
    batch_keys: list[set[str]] = [set() for _ in range(len(batches))]

    for sz, f, keys in batchable:
        best_idx = -1
        best_sz = 1 << 60
        for i in range(len(batches)):
            if not (keys & batch_keys[i]) and batch_sizes[i] < best_sz:
                best_sz = batch_sizes[i]
                best_idx = i
        if best_idx == -1:
            batches.append([f])
            batch_sizes.append(sz)
            batch_keys.append(set(keys))
        else:
            batches[best_idx].append(f)
            batch_sizes[best_idx] += sz
            batch_keys[best_idx] |= keys

    return [b for b in batches if b], isolated


def write_if_changed(path: pathlib.Path, content: str) -> None:
    if path.exists() and path.read_text() == content:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(content)


def generate_pch(pch_path: pathlib.Path, include_widgets: bool = True) -> None:
    widgets_block = (
        """
#include <QtWidgets/QApplication>
#include <QtWidgets/QBoxLayout>
#include <QtWidgets/QCheckBox>
#include <QtWidgets/QComboBox>
#include <QtWidgets/QDialog>
#include <QtWidgets/QDockWidget>
#include <QtWidgets/QFrame>
#include <QtWidgets/QGridLayout>
#include <QtWidgets/QGroupBox>
#include <QtWidgets/QHBoxLayout>
#include <QtWidgets/QLabel>
#include <QtWidgets/QLineEdit>
#include <QtWidgets/QMainWindow>
#include <QtWidgets/QMenu>
#include <QtWidgets/QMenuBar>
#include <QtWidgets/QMessageBox>
#include <QtWidgets/QPushButton>
#include <QtWidgets/QScrollArea>
#include <QtWidgets/QSpinBox>
#include <QtWidgets/QSplitter>
#include <QtWidgets/QToolBar>
#include <QtWidgets/QTreeView>
#include <QtWidgets/QVBoxLayout>
#include <QtWidgets/QWidget>
"""
        if include_widgets
        else ""
    )
    content = f"""#pragma once
// Precompiled header for Ironlark Webots
#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <limits>
#include <list>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <QtCore/QByteArray>
#include <QtCore/QCoreApplication>
#include <QtCore/QDir>
#include <QtCore/QElapsedTimer>
#include <QtCore/QEvent>
#include <QtCore/QFile>
#include <QtCore/QFileInfo>
#include <QtCore/QHash>
#include <QtCore/QIODevice>
#include <QtCore/QList>
#include <QtCore/QMap>
#include <QtCore/QMutex>
#include <QtCore/QObject>
#include <QtCore/QPointer>
#include <QtCore/QRegularExpression>
#include <QtCore/QSet>
#include <QtCore/QStack>
#include <QtCore/QString>
#include <QtCore/QStringList>
#include <QtCore/QTextStream>
#include <QtCore/QTimer>
#include <QtCore/QUrl>
#include <QtCore/QVariant>
#include <QtCore/QVector>

#include <QtGui/QAction>
#include <QtGui/QColor>
#include <QtGui/QFont>
#include <QtGui/QIcon>
#include <QtGui/QImage>
#include <QtGui/QKeyEvent>
#include <QtGui/QMouseEvent>
#include <QtGui/QPainter>
#include <QtGui/QPixmap>
{widgets_block}
#include <ode/ode.h>
"""
    write_if_changed(pch_path, content)


def nesc(p: pathlib.Path | str) -> str:
    return str(p).replace(" ", "$ ").replace(":", "$:")


def emit_compile_pool(
    ninja: list[str],
    gen_dir: pathlib.Path,
    obj_dir: pathlib.Path,
    tag: str,
    files: list[pathlib.Path],
    rule: str,
    flags: str,
    ext: str,
    unity: bool,
    nbatches: int,
    implicit_dep: pathlib.Path | None = None,
    always_isolate: set[str] | None = None,
    allow_using: set[str] | None = None,
    per_file_flags: dict[str, str] | None = None,
) -> list[pathlib.Path]:
    """Emit Ninja compile edges for either unity batches or per-file dev mode."""
    dep_suffix = f" | {nesc(implicit_dep)}" if implicit_dep else ""
    objs: list[pathlib.Path] = []
    if unity:
        batches, iso = pack_unity_batches(files, nbatches, always_isolate=always_isolate, allow_using=allow_using)
        for bi, batch in enumerate(batches):
            ufile = gen_dir / f"{tag}_u{bi}{ext}"
            write_if_changed(ufile, "".join(f'#include "{p}"\n' for p in batch))
            o = obj_dir / f"{tag}_u{bi}.o"
            objs.append(o)
            ninja.append(f"build {nesc(o)}: {rule} {nesc(ufile)}{dep_suffix}")
            ninja.append(f"  flags = {flags}")
            ninja.append(f"  desc = {tag}_u{bi} ({len(batch)} files)")
        single_files = iso
    else:
        single_files = files

    for p in single_files:
        o = obj_dir / f"{tag}_{p.stem}.o"
        objs.append(o)
        fl = per_file_flags.get(p.name, flags) if per_file_flags else flags
        ninja.append(f"build {nesc(o)}: {rule} {nesc(p)}{dep_suffix}")
        ninja.append(f"  flags = {fl}")
        ninja.append(f"  desc = {tag}/{p.name}")
    return objs


def build(args: argparse.Namespace) -> None:
    t0 = time.monotonic()
    bdir = ROOT / "build_ninja" / f"{args.compiler}_{args.mode}"
    if args.clean and bdir.exists():
        shutil.rmtree(bdir)
    gen_dir = bdir / "gen"
    moc_dir = bdir / "moc"
    obj_dir = bdir / "obj"
    for d in (bdir, gen_dir, moc_dir, obj_dir):
        d.mkdir(parents=True, exist_ok=True)

    is_clang = args.compiler == "clang"
    unity = args.mode == "unity"
    cc = "clang" if is_clang else "gcc"
    cxx = "clang++" if is_clang else "g++"
    use_ccache = not args.no_cache and bool(shutil.which("ccache"))
    cc_cmd = f"ccache {cc}" if use_ccache else cc
    cxx_cmd = f"ccache {cxx}" if use_ccache else cxx

    prefix_map = f"-ffile-prefix-map={ROOT}=."
    common_opt = f"-O3 -DNDEBUG -march=native -mtune=native -fno-plt -ffunction-sections -fdata-sections {prefix_map}"
    cold_opt = (
        f"-Os -DNDEBUG -march=native -mtune=native -fno-plt -ffunction-sections -fdata-sections {prefix_map}"
        if args.cold_os
        else common_opt
    )
    no_exc = "-fno-exceptions -fno-asynchronous-unwind-tables -fno-unwind-tables"
    if is_clang:
        warn_sup = (
            "-Wno-deprecated-declarations -Wno-unused-private-field -Wno-overloaded-virtual -Wno-switch "
            "-Wno-tautological-compare -Wno-deprecated-copy -Wno-inconsistent-missing-override "
            "-Wno-unused-function -Wno-unused-variable -Wno-sign-compare -Wno-cast-align -Wno-format-security "
            "-Wno-uninitialized -Wno-parentheses -Wno-vla-cxx-extension -Wno-macro-redefined "
            "-Wno-single-bit-bitfield-constant-conversion -Wno-implicit-const-int-float-conversion"
        )
    else:
        warn_sup = (
            "-Wno-deprecated-declarations -Wno-unused-function -Wno-unused-variable -Wno-sign-compare "
            "-Wno-cast-align -Wno-misleading-indentation -Wno-nonnull-compare -Wno-stringop-truncation"
        )

    ninja: list[str] = [
        "ninja_required_version = 1.7",
        f"builddir = {nesc(bdir)}",
        f"cc = {cc_cmd}",
        f"cxx = {cxx_cmd}",
        f"moc = {ROOT}/bin/qt/moc",
        "",
        "rule cc_rule",
        "  depfile = $out.d",
        "  deps = gcc",
        "  command = $cc -MMD -MF $out.d $flags -c $in -o $out",
        "  description = CC $desc",
        "",
        "rule cxx_rule",
        "  depfile = $out.d",
        "  deps = gcc",
        "  command = $cxx -MMD -MF $out.d $flags -c $in -o $out",
        "  description = CXX $desc",
        "",
        "rule pch_rule",
        "  depfile = $out.d",
        "  deps = gcc",
        "  command = $cxx -MMD -MF $out.d -x c++-header $flags -c $in -o $out",
        "  description = PCH $desc",
        "",
        "rule moc_rule",
        "  command = $moc $flags $in -o $out",
        "  description = MOC $desc",
        "",
        "rule ar_rule",
        "  command = rm -f $out && ar rcs $out $in",
        "  description = AR $desc",
        "",
        "rule link_rule",
        "  command = $linker $flags $in $libs -o $out",
        "  description = LINK $desc",
        "",
    ]

    # 1. GLAD (libglad.a)
    glad_o = obj_dir / "glad.o"
    glad_a = SRC_GLAD / "libglad.a"
    ninja += [
        f"build {nesc(glad_o)}: cc_rule {nesc(SRC_GLAD / 'glad.c')}",
        f"  flags = -fPIC {cold_opt} -fno-asynchronous-unwind-tables -fno-unwind-tables -I{ROOT}/include -I{ROOT}/include/glad",
        "  desc = glad.c",
        f"build {nesc(glad_a)}: ar_rule {nesc(glad_o)}",
        "  desc = libglad.a",
    ]

    # 2. libController.so
    ctrl_ver = (ROOT / "resources" / "version.txt").read_text().strip()
    ctrl_c_files = sorted(SRC_CTRL.glob("*.c"))
    ctrl_inc = f'-DLIBCONTROLLER_VERSION=\'"{ctrl_ver}"\' -I{ROOT}/include/controller/c -I{ROOT}/include -isystem {ROOT}/src/stb'
    ctrl_flags = f"-fPIC {common_opt} {warn_sup} {ctrl_inc}"
    ctrl_cold_flags = f"-fPIC {cold_opt} {warn_sup} {ctrl_inc}"
    ctrl_objs = emit_compile_pool(
        ninja, gen_dir, obj_dir, "ctrl", ctrl_c_files, "cc_rule", ctrl_flags, ".c", unity, 4,
        per_file_flags={"g_image.c": ctrl_cold_flags},
    )
    ctrl_so = ROOT / "lib" / "controller" / "libController.so"
    ninja += [
        f"build {nesc(ctrl_so)}: link_rule {' '.join(nesc(o) for o in ctrl_objs)}",
        f"  linker = {cc}",
        f"  flags = -shared -Wl,-soname,libController.so -s -fuse-ld=lld -Wl,--gc-sections -Wl,--as-needed -Wl,--Map={bdir}/libController.map",
        "  libs = -lm -lpthread -ldl -lrt",
        "  desc = libController.so",
    ]

    # 3. libode.so
    ode_c_files = sorted(list((SRC_ODE / "libccd" / "src").glob("*.c")) + list((SRC_ODE / "ode" / "src").glob("*.c")))
    ode_cpp_files = [
        p
        for p in sorted(
            list((SRC_ODE / "ode" / "src").glob("*.cpp"))
            + list((SRC_ODE / "ode" / "src" / "joints").glob("*.cpp"))
            + list((SRC_ODE / "ode" / "src" / "ode_MT").glob("*.cpp"))
            + list((SRC_ODE / "ode" / "src" / "ode_MT").glob("*/*.cpp"))
            + list((SRC_ODE / "OPCODE").glob("*.cpp"))
            + list((SRC_ODE / "OPCODE" / "Ice").glob("*.cpp"))
            + list((SRC_ODE / "ode" / "src" / "fluid_dynamics").glob("*.cpp"))
            + list((SRC_ODE / "ode" / "src" / "fluid_dynamics" / "immersion_link").glob("*.cpp"))
        )
        if p.name != "export-dif.cpp"
    ]
    ode_inc = (
        f"-I{ROOT}/include/ode -I{ROOT}/include/ode/ode/fluid_dynamics "
        f"-I{SRC_ODE}/ode/src -I{SRC_ODE}/ode/src/fluid_dynamics "
        f"-I{SRC_ODE}/libccd/src -I{SRC_ODE}/libccd/src/custom -I{SRC_ODE}/OPCODE"
    )
    ode_defs = "-fPIC -DdTRIMESH_ENABLED -DdTRIMESH_OPCODE -DODE_MT -DODE_LIB -DODE_THREADMODE_PTHREAD -DdNODEBUG"
    ode_c_flags = f"{ode_defs} {common_opt} {no_exc} {warn_sup} {ode_inc}"
    ode_cpp_flags = f"-std=c++17 {ode_defs} {common_opt} {no_exc} {warn_sup} {ode_inc}"
    ode_iso = {"OPC_TreeBuilders.cpp", "collision_trimesh_opcode.cpp", "collision_trimesh_gimpact.cpp"}
    opcode_cpp = [p for p in ode_cpp_files if "OPCODE" in p.parts]
    core_ode_cpp = [p for p in ode_cpp_files if "OPCODE" not in p.parts]
    ode_objs = (
        emit_compile_pool(ninja, gen_dir, obj_dir, "ode_c", ode_c_files, "cc_rule", ode_c_flags, ".c", unity, 2)
        + emit_compile_pool(
            ninja, gen_dir, obj_dir, "ode_op", opcode_cpp, "cxx_rule", ode_cpp_flags, ".cpp", unity, 4,
            always_isolate=ode_iso, allow_using={"Opcode", "IceCore", "IceMaths"},
        )
        + emit_compile_pool(
            ninja, gen_dir, obj_dir, "ode_core", core_ode_cpp, "cxx_rule", ode_cpp_flags, ".cpp", unity, 6,
            always_isolate=ode_iso,
        )
    )
    ode_so = ROOT / "lib" / "webots" / "libode.so"
    ninja += [
        f"build {nesc(ode_so)}: link_rule {' '.join(nesc(o) for o in ode_objs)}",
        f"  linker = {cxx}",
        f"  flags = -shared -Wl,-soname,libode.so -s -fuse-ld=lld -Wl,--gc-sections -Wl,--as-needed -Wl,-z,pack-relative-relocs -Wl,--Map={bdir}/libode.map",
        "  libs = -lpthread -lm",
        "  desc = libode.so",
    ]

    # 4. libwren.a
    wren_cpp_files = sorted(list(SRC_WREN.glob("*.cpp")) + list((SRC_WREN / "mesh").glob("*.cpp")))
    wren_flags = (
        f"-std=c++17 -fPIC -fvisibility=hidden -fvisibility-inlines-hidden -DGLM_ENABLE_EXPERIMENTAL {common_opt} {no_exc} {warn_sup} "
        f"-I{ROOT}/include -I{ROOT}/include/glad -I{ROOT}/src/glm "
        f"-I{SRC_WEBOTS}/external/siphash -I/usr/include/freetype2 "
        f"-I{ROOT}/include/libassimp/include -I{SRC_WREN}"
    )
    wren_objs = emit_compile_pool(ninja, gen_dir, obj_dir, "wren", wren_cpp_files, "cxx_rule", wren_flags, ".cpp", unity, 6)
    wren_a = SRC_WREN / "libwren.a"
    ninja += [f"build {nesc(wren_a)}: ar_rule {' '.join(nesc(o) for o in wren_objs)}", "  desc = libwren.a"]

    # 5. webots-bin (PCH + parallel moc + unity/dev pools)
    qt_inc = " ".join(
        f"-isystem {ROOT}/include/qt/{m}"
        for m in ("QtCore", "QtGui", "QtWidgets", "QtQml", "QtOpenGL", "QtOpenGLWidgets", "QtNetwork")
    )
    wb_inc = (
        " ".join(f"-I{SRC_WEBOTS}/{s}" for s in WEBOTS_SUBDIRS)
        + f" -I{moc_dir} -I{ROOT}/include/controller/c -I{ROOT}/include"
        + f" -isystem {ROOT}/include/ode -I{ROOT}/include/libassimp/include"
        + f" -isystem {ROOT}/src/stb -I/usr/include/freetype2 {qt_inc}"
    )
    moc_inc = " ".join(f"-I{SRC_WEBOTS}/{s}" for s in WEBOTS_SUBDIRS) + f" -I{ROOT}/include"

    all_wb_cpp, qt_headers = discover_webots_sources()
    wb_base_flags = f"-std=c++17 -fPIC -fvisibility=hidden -fvisibility-inlines-hidden -DQT_NO_DEBUG {warn_sup} {wb_inc}"
    wb_hot_flags = f"{wb_base_flags} {common_opt} {no_exc}"
    wb_cold_flags = f"{wb_base_flags} {cold_opt} {no_exc}"
    wb_exc_flags = f"{wb_base_flags} {common_opt}"

    pch_ext = ".pch" if is_clang else ".gch"
    pch_hot_hpp, pch_cold_hpp, pch_exc_hpp = (
        gen_dir / "webots_pch_hot.hpp",
        gen_dir / "webots_pch_cold.hpp",
        gen_dir / "webots_pch_exc.hpp",
    )
    pch_hot_out, pch_cold_out, pch_exc_out = (
        bdir / f"webots_pch_hot.hpp{pch_ext}",
        bdir / f"webots_pch_cold.hpp{pch_ext}",
        bdir / f"webots_pch_exc.hpp{pch_ext}",
    )
    generate_pch(pch_hot_hpp, include_widgets=False)
    generate_pch(pch_exc_hpp, include_widgets=False)
    ninja += [
        f"build {nesc(pch_hot_out)}: pch_rule {nesc(pch_hot_hpp)}",
        f"  flags = {wb_hot_flags}",
        "  desc = webots_pch_hot",
        f"build {nesc(pch_exc_out)}: pch_rule {nesc(pch_exc_hpp)}",
        f"  flags = {wb_exc_flags}",
        "  desc = webots_pch_exc",
    ]
    if args.cold_os:
        generate_pch(pch_cold_hpp, include_widgets=True)
        ninja += [
            f"build {nesc(pch_cold_out)}: pch_rule {nesc(pch_cold_hpp)}",
            f"  flags = {wb_cold_flags}",
            "  desc = webots_pch_cold",
        ]
        dep_pch_cold = pch_cold_out
        use_pch_cold = f"-include-pch {pch_cold_out}" if is_clang else f"-include {pch_cold_hpp}"
    else:
        dep_pch_cold = pch_hot_out
        use_pch_cold = f"-include-pch {pch_hot_out}" if is_clang else f"-include {pch_hot_hpp}"
    use_pch_hot = f"-include-pch {pch_hot_out}" if is_clang else f"-include {pch_hot_hpp}"
    use_pch_exc = f"-include-pch {pch_exc_out}" if is_clang else f"-include {pch_exc_hpp}"

    moc_files: list[pathlib.Path] = []
    for hpp in qt_headers:
        mf = moc_dir / (hpp.stem + ".moc.cpp")
        moc_files.append(mf)
        ninja += [
            f"build {nesc(mf)}: moc_rule {nesc(hpp)}",
            f"  flags = {moc_inc}",
            f"  desc = {hpp.name}",
        ]

    wb_objs: list[pathlib.Path] = []
    moc_groups: list[list[pathlib.Path]] = [[] for _ in range(4)]
    for i, mf in enumerate(moc_files):
        moc_groups[i % 4].append(mf)
    for bi, grp in enumerate(moc_groups):
        ufile = gen_dir / f"moc_u{bi}.cpp"
        write_if_changed(ufile, "".join(f'#include "{p}"\n' for p in grp))
        o = obj_dir / f"moc_u{bi}.o"
        wb_objs.append(o)
        deps = " ".join(nesc(p) for p in grp)
        ninja += [
            f"build {nesc(o)}: cxx_rule {nesc(ufile)} | {nesc(dep_pch_cold)} {deps}",
            f"  flags = {wb_cold_flags} {use_pch_cold}",
            f"  desc = moc_u{bi} ({len(grp)} mocs)",
        ]

    hot_cpp, cold_cpp, exc_cpp = [], [], []
    for p in all_wb_cpp:
        if p.parent.name == "vrml" or p.name in EXCEPTION_FILES:
            exc_cpp.append(p)
        elif str(p.relative_to(SRC_WEBOTS)) in HOT_WEBOTS_FILES:
            hot_cpp.append(p)
        else:
            cold_cpp.append(p)

    wb_objs += emit_compile_pool(
        ninja, gen_dir, obj_dir, "wb_exc", exc_cpp, "cxx_rule", f"{wb_exc_flags} {use_pch_exc}", ".cpp", unity, 4,
        implicit_dep=pch_exc_out,
    )
    wb_objs += emit_compile_pool(
        ninja, gen_dir, obj_dir, "wb_hot", hot_cpp, "cxx_rule", f"{wb_hot_flags} {use_pch_hot}", ".cpp", unity, args.hot_batches,
        implicit_dep=pch_hot_out,
    )
    wb_objs += emit_compile_pool(
        ninja, gen_dir, obj_dir, "wb_cold", cold_cpp, "cxx_rule", f"{wb_cold_flags} {use_pch_cold}", ".cpp", unity, args.cold_batches,
        implicit_dep=dep_pch_cold,
    )

    webots_bin = ROOT / "bin" / "webots-bin"
    wb_libs = (
        f"{wren_a} {glad_a} -Wl,-rpath,'$$ORIGIN/../lib/webots' -L{ROOT}/lib/webots "
        "-lQt6Core -lQt6Network -lQt6Gui -lQt6OpenGL -lQt6OpenGLWidgets "
        "-lQt6Widgets -lQt6Qml "
        "-lGL -ldl -lfreetype -lpng16 -ljpeg -lz -lassimp -lrt -lode -lpthread"
    )
    ninja += [
        f"build {nesc(webots_bin)}: link_rule {' '.join(nesc(o) for o in wb_objs)} | {nesc(wren_a)} {nesc(glad_a)} {nesc(ode_so)}",
        f"  linker = {cxx}",
        f"  flags = -s -fuse-ld=lld -Wl,--gc-sections -Wl,--as-needed -Wl,--icf=safe -Wl,-z,pack-relative-relocs -Wl,--Map={bdir}/webots-bin.map -L{ROOT}/dependencies",
        f"  libs = {wb_libs}",
        "  desc = webots-bin",
    ]

    # 6. C++20 Zero-Regression Gate & In-Process ABI v2 Probe
    default_targets = [webots_bin, ctrl_so]
    gate_src = ROOT / "tools" / "gate.cpp"
    if gate_src.exists():
        gate_o = obj_dir / "webots_gate.o"
        gate_bin = ROOT / "bin" / "webots-gate"
        ninja += [
            f"build {nesc(gate_o)}: cxx_rule {nesc(gate_src)}",
            f"  flags = -std=c++20 {common_opt} -fvisibility=hidden -fvisibility-inlines-hidden -Wall -Wextra -Werror -Wno-unknown-warning-option -Wno-invalid-feature-combination -pthread",
            "  desc = tools/gate.cpp",
            f"build {nesc(gate_bin)}: link_rule {nesc(gate_o)}",
            f"  linker = {cxx}",
            "  flags = -s -fuse-ld=lld -Wl,--gc-sections -Wl,--as-needed -Wl,--icf=safe -Wl,-z,pack-relative-relocs",
            "  libs = -pthread -lm -ldl",
            "  desc = bin/webots-gate",
        ]
        default_targets.append(gate_bin)

    probe_src = ROOT / "tests" / "inproc_probe" / "controllers" / "probe_ctrl" / "probe_ctrl.cpp"
    if probe_src.exists():
        probe_o = obj_dir / "probe_ctrl.o"
        probe_so = probe_src.with_name("probe_ctrl.wbplugin.so")
        ninja += [
            f"build {nesc(probe_o)}: cxx_rule {nesc(probe_src)}",
            f"  flags = -std=c++20 -fPIC {cold_opt} {no_exc} -fvisibility=hidden -fvisibility-inlines-hidden -Wall -Wextra -Werror -Wno-unknown-warning-option -Wno-invalid-feature-combination -I{ROOT}/include/controller/c",
            "  desc = probe_ctrl.cpp",
            f"build {nesc(probe_so)}: link_rule {nesc(probe_o)}",
            f"  linker = {cxx}",
            f"  flags = -shared -s -fuse-ld=lld -Wl,--gc-sections -Wl,--as-needed -Wl,-z,pack-relative-relocs -Wl,--Map={bdir}/probe_ctrl.map",
            "  libs = -lm",
            "  desc = probe_ctrl.wbplugin.so",
        ]
        default_targets.append(probe_so)

    ninja.append("default " + " ".join(nesc(t) for t in default_targets))

    ninja_path = bdir / "build.ninja"
    write_if_changed(ninja_path, "\n".join(ninja) + "\n")
    print(
        f"[build.py] generated {ninja_path} in {time.monotonic() - t0:.2f}s "
        f"({len(all_wb_cpp)} webots sources, {len(qt_headers)} mocs, compiler={args.compiler}, mode={args.mode}, cold_os={args.cold_os}, cache={use_ccache})"
    )

    t_ninja = time.monotonic()
    cmd = ["ninja", "-f", str(ninja_path), f"-j{args.jobs}"]
    if args.targets:
        cmd.extend(str(ROOT / t) if not os.path.isabs(t) else t for t in args.targets)
    env = os.environ.copy()
    if args.no_cache:
        env["CCACHE_DISABLE"] = "1"
    res = subprocess.run(cmd, env=env)
    if res.returncode != 0:
        sys.exit(res.returncode)
    print(f"[build.py] SUCCESS in {time.monotonic() - t0:.2f}s total (ninja={time.monotonic() - t_ninja:.2f}s)")


def ensure_prebuilt_deps(targets: list[str]) -> None:
    """Fetch prebuilt Qt6 + Assimp SDK on a fresh Linux checkout if absent."""
    for d in ("bin", "lib/webots", "lib/controller", "include"):
        (ROOT / d).mkdir(parents=True, exist_ok=True)
    if targets and all("libController" in t or "libode" in t for t in targets):
        return
    need_qt = (
        not (ROOT / "include/qt/QtCore").exists()
        or not (ROOT / "bin/qt/moc").exists()
        or not (ROOT / "lib/webots/libQt6Core.so.6").exists()
    )
    has_sys_assimp = pathlib.Path("/usr/include/assimp/Importer.hpp").exists()
    need_assimp = not has_sys_assimp and (
        not (ROOT / "include/libassimp/include").exists() or not (ROOT / "lib/webots/libassimp.so").exists()
    )
    if need_qt:
        print("[build.py] installing Qt 6.5.3 SDK...")
        subprocess.run(["bash", str(ROOT / "scripts/install/qt_linux_installer.sh")], check=True)
    if need_assimp:
        url = "https://cyberbotics.com/files/repository/dependencies/linux64/release/libassimp-5.2.3.tar.bz2"
        expected_sha256 = "31c12e4e9f6bf52259dc599c8fcdb77c511c170e18cdc70543b10903aa28c697"
        archive = ROOT / "dependencies/libassimp-5.2.3.tar.bz2"
        if not archive.exists() or hashlib.sha256(archive.read_bytes()).hexdigest() != expected_sha256:
            print("[build.py] downloading libassimp-5.2.3...")
            if shutil.which("curl"):
                subprocess.run(
                    ["curl", "-4", "-fsSL", "--retry", "4", "--retry-delay", "2", "--connect-timeout", "15", "-o", str(archive), url],
                    check=True,
                )
            else:
                urllib.request.urlretrieve(url, archive)
            actual = hashlib.sha256(archive.read_bytes()).hexdigest()
            if actual != expected_sha256:
                archive.unlink(missing_ok=True)
                raise RuntimeError(f"SHA-256 mismatch for {archive.name}: {actual} != {expected_sha256}")
        print("[build.py] extracting libassimp-5.2.3...")
        with tarfile.open(archive, "r:bz2") as tf:
            tf.extractall(ROOT, filter="data")


def main() -> None:
    ap = argparse.ArgumentParser(description="Fast Ninja+PCH+Unity builder for Ironlark Webots")
    ap.add_argument("--compiler", choices=["clang", "gcc"], default="clang")
    ap.add_argument("--mode", choices=["unity", "dev"], default="unity")
    ap.add_argument("--clean", action="store_true", help="Wipe build dir before building")
    ap.add_argument("--no-cache", action="store_true", help="Disable ccache (true cold build)")
    ap.add_argument("--no-cold-os", "--no-cold-o1", dest="cold_os", action="store_false", default=True)
    ap.add_argument("--hot-batches", type=int, default=4)
    ap.add_argument("--cold-batches", type=int, default=12)
    ap.add_argument("-j", "--jobs", type=int, default=os.cpu_count() or 4)
    ap.add_argument("targets", nargs="*")
    args = ap.parse_args()
    ensure_prebuilt_deps(args.targets)
    build(args)


if __name__ == "__main__":
    main()
