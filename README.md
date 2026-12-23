# ironlark-webots

A stripped-down Linux x86-64 fork of Webots R2025a (Apache-2.0, originally by Cyberbotics) built to run [Ironlark](https://github.com/siroccoros/Ironlark) fast and lean.

Upstream Webots carries an IDE, web streaming servers, audio, language bindings, and multi-process controller IPC that Ironlark doesn't need. This fork strips those out and replaces the slow paths: controllers load in-process as `.wbplugin.so` libraries over ABI v2 (zero child processes or IPC pipes), LiDAR raycasts on the CPU with an AVX2 8-ray flat SAH BVH and skips GPU/PBR shader setup in headless runs, shadows use GPU cascaded shadow maps instead of CPU stencil volumes, textures decode in parallel with `libjpeg-turbo` and `libpng` into `glTexStorage2D`, and headless camera runs render offscreen (`IRONLARK_NO_WINDOW=1`). Standard external controllers still work.

## Build and verify

Needs Linux x86-64 with `clang`, `lld`, `ninja-build`, `python3`, `libfreetype-dev`, `libpng-dev`, `libjpeg-dev`, `zlib1g-dev`, `libgl1-mesa-dev`, `libegl1`, `libx11-dev`, `libxcb1`, and `libxkbcommon-x11-0`.

```sh
python3 tools/build.py            # fetches Qt6 + Assimp SDK on first run, builds everything
./bin/webots-gate --ci            # checks binary budgets, static boundaries, and headless probe
./bin/webots-gate --render-probe  # verifies offscreen WREN camera, shadows, and determinism
```

Pass `--no-cache` to `tools/build.py` for a cold build without `ccache`, or pass a target path (such as `lib/controller/libController.so`) to build one artifact.

## Numbers

Measured on a 4-core i5-4670 with a GTX 1060 3 GB and enforced in `budgets.json`:

- `bin/webots-bin`: 4.02 MB stripped ELF, 18 shared libraries, 12 exported symbols
- `lib/webots/libode.so`: 1.06 MB, 3 shared libraries
- `lib/controller/libController.so`: 405 KB, 2 shared libraries
- Headless ABI v2 probe: ~260 ms load to first step, ~12.4 us/step, ~99 MB peak PSS, 0 child processes

## License

Apache License 2.0 (see `LICENSE`). Based on Cyberbotics Webots R2025a.
