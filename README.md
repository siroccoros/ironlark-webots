# ironlark-webots

Minimal, high-throughput Linux x86-64 fork of Webots R2025a (Apache-2.0, originally developed by Cyberbotics Ltd.), built for [Ironlark](https://github.com/siroccoros/Ironlark).

Every change targets real startup, simulation, rendering, memory, and compile-time bottlenecks without sacrificing visual or physical fidelity.

## What changed vs. upstream Webots R2025a

- **Zero-fork in-process controller ABI v2 (`include/controller/c/webots/inproc.h`)**: robot and supervisor controllers compiled as `.wbplugin.so` load directly via `dlopen` and step inside `WbControlledWorld` with zero child processes, zero sockets/pipes, direct memory pointers for camera/LiDAR buffers, and live tracked mouse state. Standard external controllers still work.
- **Rendering and GPU pipeline (`src/wren/`, `src/webots/gui/`, `src/webots/nodes/`)**:
  - Replaced CPU stencil shadow volumes with GPU shadow maps (`ShadowMap`), eliminating per-mesh silhouette extraction and the 65k-vertex shadow cap.
  - Immutable `glTexStorage2D` + `glTexSubImage2D` texture allocation (eliminates NVIDIA's VRAM reallocation/copy inside `glGenerateMipmap`, ~3.5x faster uploads).
  - Direct `libjpeg-turbo` (`JCS_EXT_BGRA` / `JCS_GRAYSCALE`) and `libpng` multi-threaded preload pool overlapped with world parsing; single-channel `GL_R8` storage (with `{R,R,R,1}` swizzle) for `roughnessMap`, `metalnessMap`, and `occlusionMap`; zero retained CPU `QImage` copies after GPU upload.
  - Start-of-frame nanosecond deadline pacing in `WbView3D` with `swapInterval(0)` (eliminates VSync slips and Wayland/XWayland unfocused swap throttling); tracks pointer coordinates directly from Qt mouse events for reliable camera orbit under Wayland/XWayland.
  - `IRONLARK_NO_WINDOW=1` offscreen GPU surface mode for headless rendering without mapping a window or requiring Xvfb.
  - Disabled synchronous `glGetError()` checks in release builds (`NDEBUG`).
- **World loading & VRML/PROTO engine (`src/webots/vrml/`, `src/webots/core/`)**:
  - Fixed O(N^2) re-parsing of nested `webots://` / relative PROTOs in `WbProtoManager::findModel` plus O(1) lookup caches in `WbProtoManager` and `WbNetwork`.
  - Replaced repeated per-token/per-URL `QRegularExpression` compilation with direct string scans in `WbUrl` and `WbProtoModel`.
  - Preloaded the 6 builtin Webots JS template modules into a persistent `QJSEngine` (zero cold engine construction or `/tmp` file writes per PROTO instance).
  - Read-only `WbMFInt::normalizeIndices` fast path (avoids detaching shared cloned index buffers) and cached per-mesh Ritter bounding spheres on `WbTriangleMesh`.
- **Excised bloat**: removed QScintilla text editor, QtWebEngine/QtWebSockets/QtPrintSupport/QtXml, OpenAL/audio, OIS joystick, Pico TTS, video/HTML5/X3D animation exporters, streaming servers, guided tours, telemetry, and modal loading dialogs.
- **Fast Ninja + PCH + Unity build (`tools/build.py`)**: builds `glad`, `libode.so`, `libwren.a`, `libController.so`, `webots-bin`, `webots-gate`, and the ABI v2 probe plugin with `clang++` + `lld` in ~40 s cold (4 cores) and ~4-15 s incremental.

## Build and verify

Requirements (Linux x86-64): `clang`, `lld`, `ninja-build`, `python3`, `python3-venv`, `libfreetype-dev`, `libpng-dev`, `libjpeg-dev`, `zlib1g-dev`, `libgl1-mesa-dev`, `libegl1`, `libx11-dev`, `libxcb1`, `libxkbcommon-x11-0`.

```sh
python3 tools/build.py          # fetches Webots Qt6 + Assimp SDK on first run, then builds everything
./bin/webots-gate               # C++20 zero-regression gate: ELF64 budgets, static scan, ABI v2 headless runtime probe (~1 s)
```

Flags: `python3 tools/build.py --no-cache` for a true cold build without `ccache`; `python3 tools/build.py lib/controller/libController.so` to build only the controller library.

## Measured baselines (`budgets.json`)

Enforced on every `./bin/webots-gate` and CI run (4-core Intel i5-4670, GTX 1060 3 GB):

- **`bin/webots-bin`**: 4,029,576 bytes stripped ELF, 18 `DT_NEEDED` libraries, 15 exported dynamic symbols
- **`lib/webots/libode.so`**: 1,099,632 bytes, 3 `DT_NEEDED`
- **`lib/controller/libController.so`**: 405,208 bytes, 2 `DT_NEEDED`
- **Headless ABI v2 probe**: ~268 ms load-to-first-step, ~13 us/step mean, ~82 MB peak PSS, 0 controller child processes
- **Full Ironlark mission world** (117 textures, 504 solids, 162 3D trees): ~1.9 s cold load to first frame, locked 60.0 Hz main viewport + 50.0 Hz onboard RGB + 10.0 Hz LiDAR at 1.00x realtime (~409 MB RSS)

## License

Apache License 2.0 (see `LICENSE`). Based on Cyberbotics Webots R2025a.
