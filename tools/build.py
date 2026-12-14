#!/usr/bin/env python3
"""High-speed Ninja + PCH + Unity build system for Ironlark Webots.

Builds glad, libode, libwren, libController, and webots-bin from scratch at
maximum throughput (zero cache required) as well as sub-second incremental builds.
"""

from __future__ import annotations

import argparse
import collections
import os
import pathlib
import re
import shutil
import subprocess
import sys
import time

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
    # True per-step physics, sensor/LiDAR compute, DXT/BC5 compression, mesh, VRML tokenizer/parser & maths inner loops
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
    "wren/WbWrenMeshBuffers.cpp",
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


def parse_makefile_list(makefile_text: str, var_name: str) -> list[str]:
    """Extract space-separated filenames from a multiline Makefile variable."""
    pattern = re.compile(rf"^{var_name}\s*=\s*(.*)$", re.M)
    m = pattern.search(makefile_text)
    if not m:
        raise RuntimeError(f"Could not find {var_name} in src/webots/Makefile")
    lines = makefile_text[m.start() :].splitlines()
    items: list[str] = []
    first = lines[0].split("=", 1)[1]
    buf = first
    idx = 1
    while buf.rstrip().endswith("\\") and idx < len(lines):
        buf = buf.rstrip()[:-1] + " " + lines[idx]
        idx += 1
    for tok in buf.split():
        if tok and tok != "\\":
            items.append(tok)
    return items


def resolve_webots_files(names: list[str]) -> list[pathlib.Path]:
    """Resolve bare filenames using Webots vpath directories."""
    index: dict[str, pathlib.Path] = {}
    for sub in WEBOTS_SUBDIRS:
        d = SRC_WEBOTS / sub
        if not d.is_dir():
            continue
        for p in d.iterdir():
            if p.is_file() and p.name not in index:
                index[p.name] = p
    out: list[pathlib.Path] = []
    for n in names:
        if n not in index:
            raise FileNotFoundError(f"Could not resolve {n} in {SRC_WEBOTS}")
        out.append(index[n])
    return out


def extract_conflict_keys(path: pathlib.Path, allow_using: set[str] | None = None) -> tuple[set[str], bool]:
    """Extract file-scope static/global/macro/using symbols that could collide in a unity TU."""
    txt = path.read_text(errors="ignore")
    allow_using = allow_using or set()
    keys: set[str] = set()
    # Isolate files pulling in X11/OpenVR/STB_IMPLEMENTATION or defining problematic macros
    isolate = False
    if re.search(r"#define\s+STB_\w+_IMPLEMENTATION", txt):
        isolate = True
    if re.search(r"#include\s*<X11/", txt) or re.search(r"#include\s*\"WbOIS", txt):
        isolate = True
    if re.search(r"^\s*#undef\s+", txt, re.M):
        isolate = True
    for ns in re.findall(r"^\s*using\s+namespace\s+([^;\s]+)\s*;", txt, re.M):
        if ns not in allow_using:
            isolate = True

    # Top-level static/const/global variables & functions
    for m in re.finditer(
        r"^(?:static|const|constexpr)\s+(?:const\s+)?(?:inline\s+)?[\w:<>*&\s]+\b([A-Za-z_]\w*)\s*(?:[=(;\[]|$)",
        txt,
        re.M,
    ):
        name = m.group(1)
        if name not in ("if", "for", "while", "return", "new", "delete", "struct", "class", "enum"):
            keys.add("sym:" + name)
    for m in re.finditer(
        r"^[A-Za-z_][\w:<>]*\s+[*&\s]*([A-Za-z_]\w*)\s*=",
        txt,
        re.M,
    ):
        name = m.group(1)
        if name not in ("return", "if", "for", "while", "else"):
            keys.add("sym:" + name)

    # Top-level #define macros
    for m in re.finditer(r"^\s*#define\s+([A-Za-z_]\w*)", txt, re.M):
        keys.add("mac:" + m.group(1))

    # Anonymous namespace declarations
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

    # Largest-first bin packing with zero symbol collisions per batch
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
            # Open an extra batch to keep zero collisions
            batches.append([f])
            batch_sizes.append(sz)
            batch_keys.append(set(keys))
        else:
            batches[best_idx].append(f)
            batch_sizes[best_idx] += sz
            batch_keys[best_idx] |= keys

    non_empty = [b for b in batches if b]
    return non_empty, isolated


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


def build(args: argparse.Namespace) -> None:
    t0 = time.monotonic()
    bdir = ROOT / "build_ninja" / f"{args.compiler}_{args.mode}"
    if args.clean and bdir.exists():
        shutil.rmtree(bdir)
    bdir.mkdir(parents=True, exist_ok=True)
    gen_dir = bdir / "gen"
    gen_dir.mkdir(exist_ok=True)
    moc_dir = bdir / "moc"
    moc_dir.mkdir(exist_ok=True)
    obj_dir = bdir / "obj"
    obj_dir.mkdir(exist_ok=True)

    is_clang = args.compiler == "clang"
    cc = "clang" if is_clang else "gcc"
    cxx = "clang++" if is_clang else "g++"

    if not args.no_cache and shutil.which("ccache"):
        cc_cmd = f"ccache {cc}"
        cxx_cmd = f"ccache {cxx}"
    else:
        cc_cmd = cc
        cxx_cmd = cxx

    prefix_map = f"-ffile-prefix-map={ROOT}=."
    common_opt = f"-O3 -DNDEBUG -march=native -mtune=native -fno-plt -ffunction-sections -fdata-sections {prefix_map}"
    cold_opt = (
        f"-Os -DNDEBUG -march=native -mtune=native -fno-plt -ffunction-sections -fdata-sections {prefix_map}"
        if args.cold_o1
        else common_opt
    )
    no_exc = "-fno-exceptions -fno-asynchronous-unwind-tables -fno-unwind-tables"
    if is_clang:
        # Suppress legacy Webots R2025a warnings on Clang 23
        warn_sup = "-Wno-deprecated-declarations -Wno-unused-private-field -Wno-overloaded-virtual -Wno-switch -Wno-tautological-compare -Wno-deprecated-copy -Wno-inconsistent-missing-override -Wno-unused-function -Wno-unused-variable -Wno-sign-compare -Wno-cast-align -Wno-format-security -Wno-uninitialized -Wno-parentheses -Wno-vla-cxx-extension -Wno-macro-redefined -Wno-single-bit-bitfield-constant-conversion -Wno-implicit-const-int-float-conversion"
    else:
        warn_sup = "-Wno-deprecated-declarations -Wno-unused-function -Wno-unused-variable -Wno-sign-compare -Wno-cast-align -Wno-misleading-indentation -Wno-nonnull-compare -Wno-stringop-truncation"

    qt_inc = " ".join(
        f"-isystem {ROOT}/include/qt/{m}"
        for m in (
            "QtCore",
            "QtGui",
            "QtWidgets",
            "QtQml",
            "QtOpenGL",
            "QtOpenGLWidgets",
            "QtNetwork",
        )
    )
    wb_inc = (
        " ".join(f"-I{SRC_WEBOTS}/{s}" for s in WEBOTS_SUBDIRS)
        + f" -I{moc_dir} -I{ROOT}/include/controller/c -I{ROOT}/include"
        + f" -isystem {ROOT}/include/ode -I{ROOT}/include/libassimp/include"
        + f" -isystem {ROOT}/src/stb -I/usr/include/freetype2 {qt_inc}"
    )
    moc_inc = " ".join(f"-I{SRC_WEBOTS}/{s}" for s in WEBOTS_SUBDIRS) + f" -I{ROOT}/include"

    # Parse Makefile source lists
    mk_text = (SRC_WEBOTS / "Makefile").read_text()
    qt_sources = resolve_webots_files(parse_makefile_list(mk_text, "QT_SOURCES"))
    other_names = parse_makefile_list(mk_text, "OTHER_SOURCES")
    other_names.append("WbPosixMemoryMappedFile.cpp")
    other_sources = resolve_webots_files(other_names)
    all_wb_cpp = qt_sources + other_sources

    # Resolve headers for moc
    qt_headers: list[pathlib.Path] = []
    for cpp in qt_sources:
        hpp = cpp.with_suffix(".hpp")
        if not hpp.exists():
            raise FileNotFoundError(f"Missing moc header {hpp}")
        qt_headers.append(hpp)

    # Generate PCH
    pch_hpp = gen_dir / "webots_pch.hpp"
    generate_pch(pch_hpp)
    pch_out = bdir / ("webots_pch.hpp.pch" if is_clang else "webots_pch.hpp.gch")
    pch_use = f"-include-pch {pch_out}" if is_clang else f"-include {pch_hpp}"

    # Ninja header & rules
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
        "rule link_so",
        "  command = $linker $flags $in $libs -o $out",
        "  description = LINK $desc",
        "",
        "rule link_bin",
        "  command = $cxx $flags $in $libs -o $out && cp "
        + str(SRC_WEBOTS / "launcher/webots-linux.sh")
        + " "
        + str(ROOT / "webots")
        + " && chmod 755 "
        + str(ROOT / "webots"),
        "  description = LINK $desc",
        "",
    ]

    # ------------------------------------------------------------------
    # 1. GLAD (libglad.a)
    # ------------------------------------------------------------------
    glad_o = obj_dir / "glad.o"
    glad_a = SRC_GLAD / "libglad.a"
    ninja.append(f"build {nesc(glad_o)}: cc_rule {nesc(SRC_GLAD / 'glad.c')}")
    ninja.append(f"  flags = -fPIC {cold_opt} -fno-asynchronous-unwind-tables -fno-unwind-tables -I{ROOT}/include -I{ROOT}/include/glad")
    ninja.append("  desc = glad.c")
    ninja.append(f"build {nesc(glad_a)}: ar_rule {nesc(glad_o)}")
    ninja.append("  desc = libglad.a")

    # ------------------------------------------------------------------
    # 2. libController.so
    # ------------------------------------------------------------------
    ctrl_ver = (ROOT / "resources" / "version.txt").read_text().strip()
    ctrl_c_files = sorted(SRC_CTRL.glob("*.c"))
    ctrl_flags = (
        f"-fPIC {common_opt} {warn_sup} -DLIBCONTROLLER_VERSION='\"{ctrl_ver}\"' "
        f"-I{ROOT}/include/controller/c -I{ROOT}/include -isystem {ROOT}/src/stb"
    )
    ctrl_cold_flags = (
        f"-fPIC {cold_opt} {warn_sup} -DLIBCONTROLLER_VERSION='\"{ctrl_ver}\"' "
        f"-I{ROOT}/include/controller/c -I{ROOT}/include -isystem {ROOT}/src/stb"
    )
    ctrl_objs: list[pathlib.Path] = []
    if args.mode == "unity":
        c_batches, c_iso = pack_unity_batches(ctrl_c_files, 4)
        for bi, batch in enumerate(c_batches):
            ufile = gen_dir / f"ctrl_u{bi}.c"
            write_if_changed(ufile, "".join(f'#include "{p}"\n' for p in batch))
            o = obj_dir / f"ctrl_u{bi}.o"
            ctrl_objs.append(o)
            ninja.append(f"build {nesc(o)}: cc_rule {nesc(ufile)}")
            ninja.append(f"  flags = {ctrl_flags}")
            ninja.append(f"  desc = ctrl_u{bi} ({len(batch)} files)")
        for p in c_iso:
            o = obj_dir / f"ctrl_{p.stem}.o"
            ctrl_objs.append(o)
            ninja.append(f"build {nesc(o)}: cc_rule {nesc(p)}")
            ninja.append(f"  flags = {ctrl_cold_flags if p.name == 'g_image.c' else ctrl_flags}")
            ninja.append(f"  desc = ctrl/{p.name}")
    else:
        for p in ctrl_c_files:
            o = obj_dir / f"ctrl_{p.stem}.o"
            ctrl_objs.append(o)
            ninja.append(f"build {nesc(o)}: cc_rule {nesc(p)}")
            ninja.append(f"  flags = {ctrl_flags}")
            ninja.append(f"  desc = ctrl/{p.name}")

    ctrl_so = ROOT / "lib" / "controller" / "libController.so"
    ninja.append(f"build {nesc(ctrl_so)}: link_so {' '.join(nesc(o) for o in ctrl_objs)}")
    ninja.append(f"  linker = {cc}")
    ninja.append(
        f"  flags = -shared -Wl,-soname,libController.so -s -fuse-ld=lld -Wl,--gc-sections -Wl,--as-needed -Wl,--Map={bdir}/libController.map"
    )
    ninja.append("  libs = -lm -lpthread -ldl -lrt")
    ninja.append("  desc = libController.so")

    # ------------------------------------------------------------------
    # 3. libode.so
    # ------------------------------------------------------------------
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
    ode_objs: list[pathlib.Path] = []
    if args.mode == "unity":
        # Separate OPCODE (uses its own headers/macros) from core ODE
        opcode_cpp = [p for p in ode_cpp_files if "OPCODE" in p.parts]
        core_ode_cpp = [p for p in ode_cpp_files if "OPCODE" not in p.parts]
        for tag, flist, nbatch, ausing in [
            ("ode_c", ode_c_files, 2, set()),
            ("ode_op", opcode_cpp, 4, {"Opcode", "IceCore", "IceMaths"}),
            ("ode_core", core_ode_cpp, 6, set()),
        ]:
            batches, iso = pack_unity_batches(
                flist,
                nbatch,
                always_isolate={
                    "OPC_TreeBuilders.cpp",
                    "collision_trimesh_opcode.cpp",
                    "collision_trimesh_gimpact.cpp",
                },
                allow_using=ausing,
            )
            is_c = tag == "ode_c"
            rule = "cc_rule" if is_c else "cxx_rule"
            fl = ode_c_flags if is_c else ode_cpp_flags
            ext = ".c" if is_c else ".cpp"
            for bi, batch in enumerate(batches):
                ufile = gen_dir / f"{tag}_u{bi}{ext}"
                write_if_changed(ufile, "".join(f'#include "{p}"\n' for p in batch))
                o = obj_dir / f"{tag}_u{bi}.o"
                ode_objs.append(o)
                ninja.append(f"build {nesc(o)}: {rule} {nesc(ufile)}")
                ninja.append(f"  flags = {fl}")
                ninja.append(f"  desc = {tag}_u{bi} ({len(batch)} files)")
            for p in iso:
                o = obj_dir / f"{tag}_{p.stem}.o"
                ode_objs.append(o)
                ninja.append(f"build {nesc(o)}: {rule} {nesc(p)}")
                ninja.append(f"  flags = {fl}")
                ninja.append(f"  desc = {tag}/{p.name}")
    else:
        for p in ode_c_files:
            o = obj_dir / f"ode_{p.stem}.o"
            ode_objs.append(o)
            ninja.append(f"build {nesc(o)}: cc_rule {nesc(p)}")
            ninja.append(f"  flags = {ode_c_flags}")
            ninja.append(f"  desc = ode/{p.name}")
        for p in ode_cpp_files:
            o = obj_dir / f"ode_{p.stem}.o"
            ode_objs.append(o)
            ninja.append(f"build {nesc(o)}: cxx_rule {nesc(p)}")
            ninja.append(f"  flags = {ode_cpp_flags}")
            ninja.append(f"  desc = ode/{p.name}")

    ode_so = ROOT / "lib" / "webots" / "libode.so"
    ninja.append(f"build {nesc(ode_so)}: link_so {' '.join(nesc(o) for o in ode_objs)}")
    ninja.append(f"  linker = {cxx}")
    ninja.append(
        f"  flags = -shared -Wl,-soname,libode.so -s -fuse-ld=lld -Wl,--gc-sections -Wl,--as-needed -Wl,-z,pack-relative-relocs -Wl,--Map={bdir}/libode.map"
    )
    ninja.append("  libs = -lpthread -lm")
    ninja.append("  desc = libode.so")

    # ------------------------------------------------------------------
    # 4. libwren.a
    # ------------------------------------------------------------------
    wren_cpp_files = sorted(list(SRC_WREN.glob("*.cpp")) + list((SRC_WREN / "mesh").glob("*.cpp")))
    wren_flags = (
        f"-std=c++17 -fPIC -fvisibility=hidden -fvisibility-inlines-hidden -DGLM_ENABLE_EXPERIMENTAL {common_opt} {no_exc} {warn_sup} "
        f"-I{ROOT}/include -I{ROOT}/include/glad -I{ROOT}/src/glm "
        f"-I{SRC_WEBOTS}/external/siphash -I/usr/include/freetype2 "
        f"-I{ROOT}/include/libassimp/include -I{SRC_WREN}"
    )
    wren_objs: list[pathlib.Path] = []
    if args.mode == "unity":
        w_batches, w_iso = pack_unity_batches(wren_cpp_files, 6)
        for bi, batch in enumerate(w_batches):
            ufile = gen_dir / f"wren_u{bi}.cpp"
            write_if_changed(ufile, "".join(f'#include "{p}"\n' for p in batch))
            o = obj_dir / f"wren_u{bi}.o"
            wren_objs.append(o)
            ninja.append(f"build {nesc(o)}: cxx_rule {nesc(ufile)}")
            ninja.append(f"  flags = {wren_flags}")
            ninja.append(f"  desc = wren_u{bi} ({len(batch)} files)")
        for p in w_iso:
            o = obj_dir / f"wren_{p.stem}.o"
            wren_objs.append(o)
            ninja.append(f"build {nesc(o)}: cxx_rule {nesc(p)}")
            ninja.append(f"  flags = {wren_flags}")
            ninja.append(f"  desc = wren/{p.name}")
    else:
        for p in wren_cpp_files:
            o = obj_dir / f"wren_{p.stem}.o"
            wren_objs.append(o)
            ninja.append(f"build {nesc(o)}: cxx_rule {nesc(p)}")
            ninja.append(f"  flags = {wren_flags}")
            ninja.append(f"  desc = wren/{p.name}")

    wren_a = SRC_WREN / "libwren.a"
    ninja.append(f"build {nesc(wren_a)}: ar_rule {' '.join(nesc(o) for o in wren_objs)}")
    ninja.append("  desc = libwren.a")

    # ------------------------------------------------------------------
    # 5. webots-bin (PCH + parallel moc + unity batches)
    # ------------------------------------------------------------------
    wb_base_flags = (
        f"-std=c++17 -fPIC -fvisibility=hidden -fvisibility-inlines-hidden -DQT_NO_DEBUG {warn_sup} {wb_inc}"
    )
    wb_hot_flags = f"{wb_base_flags} {common_opt} {no_exc}"
    wb_cold_flags = f"{wb_base_flags} {cold_opt} {no_exc}"
    wb_exc_flags = f"{wb_base_flags} {common_opt}"

    # Build PCHs (hot & exc PCHs skip QtWidgets -> ~2x smaller & faster!)
    pch_hot_out = bdir / ("webots_pch_hot.hpp.pch" if is_clang else "webots_pch_hot.hpp.gch")
    pch_cold_out = bdir / ("webots_pch_cold.hpp.pch" if is_clang else "webots_pch_cold.hpp.gch")
    pch_exc_out = bdir / ("webots_pch_exc.hpp.pch" if is_clang else "webots_pch_exc.hpp.gch")
    pch_hot_hpp = gen_dir / "webots_pch_hot.hpp"
    pch_cold_hpp = gen_dir / "webots_pch_cold.hpp"
    pch_exc_hpp = gen_dir / "webots_pch_exc.hpp"
    generate_pch(pch_hot_hpp, include_widgets=False)
    generate_pch(pch_exc_hpp, include_widgets=False)
    ninja.append(f"build {nesc(pch_hot_out)}: pch_rule {nesc(pch_hot_hpp)}")
    ninja.append(f"  flags = {wb_hot_flags}")
    ninja.append("  desc = webots_pch_hot")
    ninja.append(f"build {nesc(pch_exc_out)}: pch_rule {nesc(pch_exc_hpp)}")
    ninja.append(f"  flags = {wb_exc_flags}")
    ninja.append("  desc = webots_pch_exc")

    if args.cold_o1:
        generate_pch(pch_cold_hpp, include_widgets=True)
        ninja.append(f"build {nesc(pch_cold_out)}: pch_rule {nesc(pch_cold_hpp)}")
        ninja.append(f"  flags = {wb_cold_flags}")
        ninja.append("  desc = webots_pch_cold")
        use_pch_cold = f"-include-pch {pch_cold_out}" if is_clang else f"-include {pch_cold_hpp}"
        dep_pch_cold = pch_cold_out
    else:
        use_pch_cold = f"-include-pch {pch_hot_out}" if is_clang else f"-include {pch_hot_hpp}"
        dep_pch_cold = pch_hot_out
    use_pch_hot = f"-include-pch {pch_hot_out}" if is_clang else f"-include {pch_hot_hpp}"
    use_pch_exc = f"-include-pch {pch_exc_out}" if is_clang else f"-include {pch_exc_hpp}"

    # Generate all .moc.cpp files in parallel
    moc_files: list[pathlib.Path] = []
    for hpp in qt_headers:
        mf = moc_dir / (hpp.stem + ".moc.cpp")
        moc_files.append(mf)
        ninja.append(f"build {nesc(mf)}: moc_rule {nesc(hpp)}")
        ninja.append(f"  flags = {moc_inc}")
        ninja.append(f"  desc = {hpp.name}")

    wb_objs: list[pathlib.Path] = []

    # Always unity-batch moc files into 4 TUs (they are pure Qt staticMetaObject tables!)
    n_moc_batches = 4
    moc_groups: list[list[pathlib.Path]] = [[] for _ in range(n_moc_batches)]
    for i, mf in enumerate(moc_files):
        moc_groups[i % n_moc_batches].append(mf)
    for bi, grp in enumerate(moc_groups):
        ufile = gen_dir / f"moc_u{bi}.cpp"
        write_if_changed(ufile, "".join(f'#include "{p}"\n' for p in grp))
        o = obj_dir / f"moc_u{bi}.o"
        wb_objs.append(o)
        deps = " ".join(nesc(p) for p in grp)
        ninja.append(f"build {nesc(o)}: cxx_rule {nesc(ufile)} | {nesc(dep_pch_cold)} {deps}")
        ninja.append(f"  flags = {wb_cold_flags} {use_pch_cold}")
        ninja.append(f"  desc = moc_u{bi} ({len(grp)} mocs)")

    # Split webots .cpp files into hot (-O3 -fno-exceptions), cold (-Os -fno-exceptions), and VRML/parser exception files
    hot_cpp: list[pathlib.Path] = []
    cold_cpp: list[pathlib.Path] = []
    exc_cpp: list[pathlib.Path] = []
    for p in all_wb_cpp:
        if p.parent.name == "vrml" or p.name in EXCEPTION_FILES:
            exc_cpp.append(p)
            continue
        rel = str(p.relative_to(SRC_WEBOTS))
        if rel in HOT_WEBOTS_FILES:
            hot_cpp.append(p)
        else:
            cold_cpp.append(p)

    # Unity-batch the exception-using parser/node files (with dedicated exceptions-enabled PCH)
    if args.mode == "unity":
        exc_batches, exc_iso = pack_unity_batches(exc_cpp, 4)
        for bi, batch in enumerate(exc_batches):
            ufile = gen_dir / f"wb_exc_u{bi}.cpp"
            write_if_changed(ufile, "".join(f'#include "{p}"\n' for p in batch))
            o = obj_dir / f"wb_exc_u{bi}.o"
            wb_objs.append(o)
            ninja.append(f"build {nesc(o)}: cxx_rule {nesc(ufile)} | {nesc(pch_exc_out)}")
            ninja.append(f"  flags = {wb_exc_flags} {use_pch_exc}")
            ninja.append(f"  desc = wb_exc_u{bi} ({len(batch)} files)")
        for p in exc_iso:
            o = obj_dir / f"wb_exc_{p.stem}.o"
            wb_objs.append(o)
            ninja.append(f"build {nesc(o)}: cxx_rule {nesc(p)} | {nesc(pch_exc_out)}")
            ninja.append(f"  flags = {wb_exc_flags} {use_pch_exc}")
            ninja.append(f"  desc = exc/{p.name}")
    else:
        for p in exc_cpp:
            o = obj_dir / f"wb_exc_{p.stem}.o"
            wb_objs.append(o)
            ninja.append(f"build {nesc(o)}: cxx_rule {nesc(p)} | {nesc(pch_exc_out)}")
            ninja.append(f"  flags = {wb_exc_flags} {use_pch_exc}")
            ninja.append(f"  desc = exc/{p.name}")

    # Note: arch_specific.cpp from siphash is not in QT/OTHER, check if Makefile uses it (no, header-only)
    if args.mode == "unity":
        for pool_name, flist, nbatch, fl, use_pch, dep_pch in [
            ("wb_hot", hot_cpp, args.hot_batches, wb_hot_flags, use_pch_hot, pch_hot_out),
            ("wb_cold", cold_cpp, args.cold_batches, wb_cold_flags, use_pch_cold, dep_pch_cold),
        ]:
            batches, iso = pack_unity_batches(flist, nbatch)
            for bi, batch in enumerate(batches):
                ufile = gen_dir / f"{pool_name}_u{bi}.cpp"
                write_if_changed(ufile, "".join(f'#include "{p}"\n' for p in batch))
                o = obj_dir / f"{pool_name}_u{bi}.o"
                wb_objs.append(o)
                ninja.append(f"build {nesc(o)}: cxx_rule {nesc(ufile)} | {nesc(dep_pch)}")
                ninja.append(f"  flags = {fl} {use_pch}")
                ninja.append(f"  desc = {pool_name}_u{bi} ({len(batch)} files)")
            for p in iso:
                o = obj_dir / f"{pool_name}_{p.stem}.o"
                wb_objs.append(o)
                ninja.append(f"build {nesc(o)}: cxx_rule {nesc(p)} | {nesc(dep_pch)}")
                ninja.append(f"  flags = {fl} {use_pch}")
                ninja.append(f"  desc = {p.name}")
    else:
        for flist, fl, use_pch, dep_pch in [
            (hot_cpp, wb_hot_flags, use_pch_hot, pch_hot_out),
            (cold_cpp, wb_cold_flags, use_pch_cold, dep_pch_cold),
        ]:
            for p in flist:
                o = obj_dir / f"wb_{p.stem}.o"
                wb_objs.append(o)
                ninja.append(f"build {nesc(o)}: cxx_rule {nesc(p)} | {nesc(dep_pch)}")
                ninja.append(f"  flags = {fl} {use_pch}")
                ninja.append(f"  desc = {p.name}")

    webots_bin = ROOT / "bin" / "webots-bin"
    wb_libs = (
        f"{wren_a} {glad_a} -Wl,-rpath,'$$ORIGIN/../lib/webots' -L{ROOT}/lib/webots "
        "-lQt6Core -lQt6Network -lQt6Gui -lQt6OpenGL -lQt6OpenGLWidgets "
        "-lQt6Widgets -lQt6Qml "
        "-lGL -ldl -lfreetype -lpng16 -ljpeg -lz -lassimp -lrt -lode -lpthread"
    )
    ninja.append(
        f"build {nesc(webots_bin)}: link_bin {' '.join(nesc(o) for o in wb_objs)} | {nesc(wren_a)} {nesc(glad_a)} {nesc(ode_so)}"
    )
    ninja.append(
        f"  flags = -s -fuse-ld=lld -Wl,--gc-sections -Wl,--as-needed -Wl,--icf=safe -Wl,-z,pack-relative-relocs -Wl,--Map={bdir}/webots-bin.map -L{ROOT}/dependencies"
    )
    ninja.append(f"  libs = {wb_libs}")
    ninja.append("  desc = webots-bin")
    # ------------------------------------------------------------------
    # 6. C++20 Zero-Regression Gate (bin/webots-gate) & In-Process ABI v2 Probe
    # ------------------------------------------------------------------
    default_targets = [webots_bin, ctrl_so]
    gate_src = ROOT / "tools" / "gate.cpp"
    if gate_src.exists():
        gate_o = obj_dir / "webots_gate.o"
        gate_bin = ROOT / "bin" / "webots-gate"
        ninja.append(f"build {nesc(gate_o)}: cxx_rule {nesc(gate_src)}")
        ninja.append(
            f"  flags = -std=c++20 {common_opt} -fvisibility=hidden -fvisibility-inlines-hidden -Wall -Wextra -Werror -Wno-unknown-warning-option -Wno-invalid-feature-combination -pthread"
        )
        ninja.append("  desc = tools/gate.cpp")
        ninja.append(f"build {nesc(gate_bin)}: link_so {nesc(gate_o)}")
        ninja.append(f"  linker = {cxx}")
        ninja.append(
            "  flags = -s -fuse-ld=lld -Wl,--gc-sections -Wl,--as-needed -Wl,--icf=safe -Wl,-z,pack-relative-relocs"
        )
        ninja.append("  libs = -pthread -lm -ldl")
        ninja.append("  desc = bin/webots-gate")
        default_targets.append(gate_bin)

    probe_src = ROOT / "tests" / "inproc_probe" / "controllers" / "probe_ctrl" / "probe_ctrl.cpp"
    if probe_src.exists():
        probe_o = obj_dir / "probe_ctrl.o"
        probe_so = probe_src.with_name("probe_ctrl.wbplugin.so")
        ninja.append(f"build {nesc(probe_o)}: cxx_rule {nesc(probe_src)}")
        ninja.append(
            f"  flags = -std=c++20 -fPIC {common_opt} {no_exc} -fvisibility=hidden -fvisibility-inlines-hidden -Wall -Wextra -Werror -Wno-unknown-warning-option -Wno-invalid-feature-combination -I{ROOT}/include/controller/c"
        )
        ninja.append("  desc = probe_ctrl.cpp")
        ninja.append(f"build {nesc(probe_so)}: link_so {nesc(probe_o)}")
        ninja.append(f"  linker = {cxx}")
        ninja.append(
            f"  flags = -shared -s -fuse-ld=lld -Wl,--gc-sections -Wl,--as-needed -Wl,-z,pack-relative-relocs -Wl,--Map={bdir}/probe_ctrl.map"
        )
        ninja.append("  libs = -lm")
        ninja.append("  desc = probe_ctrl.wbplugin.so")
        default_targets.append(probe_so)

    ninja.append("default " + " ".join(nesc(t) for t in default_targets))

    ninja_path = bdir / "build.ninja"
    write_if_changed(ninja_path, "\n".join(ninja) + "\n")

    gen_s = time.monotonic() - t0
    print(
        f"[build.py] generated {ninja_path} in {gen_s:.2f}s (compiler={args.compiler}, mode={args.mode}, cold_o1={args.cold_o1}, cache={not args.no_cache})"
    )

    t_ninja = time.monotonic()
    cmd = ["ninja", "-f", str(ninja_path), f"-j{args.jobs}"]
    if args.targets:
        cmd.extend(str(ROOT / t) if not os.path.isabs(t) else t for t in args.targets)
    env = os.environ.copy()
    if args.no_cache:
        env["CCACHE_DISABLE"] = "1"
    res = subprocess.run(cmd, env=env)
    elapsed = time.monotonic() - t0
    ninja_s = time.monotonic() - t_ninja
    if res.returncode != 0:
        sys.exit(res.returncode)
    print(f"[build.py] SUCCESS in {elapsed:.2f}s total (ninja={ninja_s:.2f}s)")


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
        import hashlib, tarfile, urllib.request

        url = "https://cyberbotics.com/files/repository/dependencies/linux64/release/libassimp-5.2.3.tar.bz2"
        expected_md5 = "25f08ba04d580e8d81a387856d304f4c"
        archive = ROOT / "dependencies/libassimp-5.2.3.tar.bz2"
        if not archive.exists() or hashlib.md5(archive.read_bytes()).hexdigest() != expected_md5:
            print("[build.py] downloading libassimp-5.2.3...")
            if shutil.which("curl"):
                subprocess.run(
                    [
                        "curl",
                        "-4",
                        "-fsSL",
                        "--retry",
                        "4",
                        "--retry-delay",
                        "2",
                        "--connect-timeout",
                        "15",
                        "-o",
                        str(archive),
                        url,
                    ],
                    check=True,
                )
            else:
                urllib.request.urlretrieve(url, archive)
            actual_md5 = hashlib.md5(archive.read_bytes()).hexdigest()
            if actual_md5 != expected_md5:
                archive.unlink(missing_ok=True)
                raise RuntimeError(f"MD5 mismatch for {archive.name}: {actual_md5} != {expected_md5}")
        print("[build.py] extracting libassimp-5.2.3...")
        with tarfile.open(archive, "r:bz2") as tf:
            tf.extractall(ROOT)


def main() -> None:
    ap = argparse.ArgumentParser(description="Fast Ninja+PCH+Unity builder for Ironlark Webots")
    ap.add_argument("--compiler", choices=["clang", "gcc"], default="clang")
    ap.add_argument("--mode", choices=["unity", "dev"], default="unity")
    ap.add_argument("--clean", action="store_true", help="Wipe build dir before building")
    ap.add_argument("--no-cache", action="store_true", help="Disable ccache (true cold build)")
    ap.add_argument("--no-cold-o1", dest="cold_o1", action="store_false", default=True)
    ap.add_argument("--hot-batches", type=int, default=4)
    ap.add_argument("--cold-batches", type=int, default=12)
    ap.add_argument("-j", "--jobs", type=int, default=os.cpu_count() or 4)
    ap.add_argument("targets", nargs="*")
    args = ap.parse_args()
    ensure_prebuilt_deps(args.targets)
    build(args)


if __name__ == "__main__":
    main()
