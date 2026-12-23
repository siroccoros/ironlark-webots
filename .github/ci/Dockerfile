# Static OS build toolchain + Qt 6.5.3 SDK for ironlark-webots CI.
# Contains zero ironlark-webots source or build cache; every CI run builds cold (--no-cache).
FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive \
    QT_INSTALL_ROOT=/opt/qt

RUN apt-get update && apt-get install -y --no-install-recommends \
      bash ca-certificates curl git zstd \
      clang lld ninja-build python3 python3-venv python3-pip \
      libassimp-dev libfreetype-dev libpng-dev libjpeg-dev zlib1g-dev libfontconfig1 \
      libgl1-mesa-dev libgl1-mesa-dri libegl1 libx11-dev libxcb1 libxkbcommon-x11-0 \
      libxcb-cursor0 libxcb-icccm4 libxcb-image0 libxcb-keysyms1 libxcb-randr0 \
      libxcb-render0 libxcb-render-util0 libxcb-shape0 libxcb-shm0 libxcb-sync1 \
      libxcb-xfixes0 libxcb-xinerama0 libxcb-xkb1 xvfb mesa-utils \
    && python3 -m venv /tmp/aqt \
    && /tmp/aqt/bin/pip install --no-cache-dir aqtinstall \
    && /tmp/aqt/bin/aqt install-qt --outputdir "${QT_INSTALL_ROOT}" linux desktop 6.5.3 gcc_64 \
    && rm -rf /tmp/aqt /var/lib/apt/lists/* \
    && git config --system --add safe.directory '*'
