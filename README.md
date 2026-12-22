# ironlark-webots

A stripped-down Linux x86-64 fork of Webots R2025a (Apache-2.0, originally by Cyberbotics) built to run [Ironlark](https://github.com/siroccoros/Ironlark) fast and lean.

Upstream Webots carries an IDE, web streaming servers, audio, language bindings, and multi-process controller IPC that Ironlark doesn't need. This fork strips those out and fixes the hot paths that matter for simulation: controllers load in-process as `.wbplugin.so` libraries over ABI v2 (zero child processes or IPC pipes), shadows use GPU cascaded shadow maps instead of CPU stencil volumes, textures decode in parallel with `libjpeg-turbo` and `libpng` into immutable `glTexStorage2D` storage, and headless runs can render offscreen on the GPU without a window (`IRONLARK_NO_WINDOW=1`). Standard external controllers still work.

## Build and verify

Needs Linux x86-64 with `clang`, `lld`, `ninja-build`, `python3`, `libfreetype-dev`, `libpng-dev`, `libjpeg-dev`, `zlib1g-dev`, `libgl1-mesa-dev`, `libegl1`, `libx11-dev`, `libxcb1`, and `libxkbcommon-x11-0`.

```sh
python3 tools/build.py            # fetches Qt6 + Assimp SDK on first run, builds everything
./bin/webots-gate                 # checks binary budgets, static boundaries, and headless probe
./bin/webots-gate --render-probe  # verifies offscreen WREN camera, shadows, and determinism
```

Pass `--no-cache` to `tools/build.py` for a cold build without `ccache`, or pass a target path (such as `lib/controller/libController.so`) to build one artifact.

## Numbers

Measured on a 4-core i5-4670 with a GTX 1060 3 GB and enforced in `budgets.json`:

- `bin/webots-bin`: 3.99 MB stripped ELF, 18 shared libraries, 14 exported symbols
- `lib/webots/libode.so`: 1.06 MB, 3 shared libraries
- `lib/controller/libController.so`: 405 KB, 2 shared libraries
- Headless ABI v2 probe: ~300 ms load to first step, ~12.7 us/step, ~85 MB peak PSS, 0 child processes

## License

Apache License 2.0 (see `LICENSE`). Based on Cyberbotics Webots R2025a.
