#!/bin/bash
set -e
webots_home="$(dirname "$(readlink -f "$0")")"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/tmp/runtime-runner}"
export TMPDIR="${TMPDIR:-/tmp}"
export WEBOTS_TMPDIR="${WEBOTS_TMPDIR:-$TMPDIR}"
export WEBOTS_ORIGINAL_LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}"
export LD_LIBRARY_PATH="$webots_home/lib/webots${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
# Webots requires GLX/X11 (XWayland on Wayland) because Qt 6.5.3 wayland-egl fails EGL context creation on NVIDIA.
export QT_QPA_PLATFORM="xcb"
export QT_ENABLE_HIGHDPI_SCALING="${QT_ENABLE_HIGHDPI_SCALING:-1}"
exec "$webots_home/bin/webots-bin" "$@"
