# Static OS build/runtime toolchain + minimal Qt 6.5.3 SDK for ironlark-webots CI.
# Contains zero ironlark-webots source or build cache; every CI run builds cold (--no-cache).
FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive \
    QT_INSTALL_ROOT=/opt/qt

RUN apt-get update && apt-get install -y --no-install-recommends \
      bash ca-certificates curl git zstd \
      clang libclang-rt-18-dev lld ninja-build python3 python3-venv python3-pip \
      libassimp-dev libfreetype-dev libpng-dev libjpeg-dev zlib1g-dev libfontconfig1 \
      libglib2.0-0 libdbus-1-3 libgssapi-krb5-2 libsm6 libice6 libx11-xcb1 \
      libwayland-client0 libwayland-cursor0 libwayland-egl1 \
      libgl1-mesa-dev libgl1-mesa-dri libegl1 libx11-dev libxcb1 libxkbcommon0 libxkbcommon-x11-0 \
      libxcb-cursor0 libxcb-icccm4 libxcb-image0 libxcb-keysyms1 libxcb-randr0 \
      libxcb-render0 libxcb-render-util0 libxcb-shape0 libxcb-shm0 libxcb-sync1 \
      libxcb-xfixes0 libxcb-xinerama0 libxcb-xinput0 libxcb-xkb1 xvfb mesa-utils \
    && python3 -m venv /tmp/aqt \
    && /tmp/aqt/bin/pip install --no-cache-dir aqtinstall \
    && /tmp/aqt/bin/aqt install-qt --outputdir /tmp/qt-full linux desktop 6.5.3 gcc_64 \
    && SRC=/tmp/qt-full/6.5.3/gcc_64 && DST="${QT_INSTALL_ROOT}/6.5.3/gcc_64" \
    && mkdir -p "$DST/bin" "$DST/libexec" "$DST/include" "$DST/lib" "$DST/plugins" \
    && cp "$SRC/bin/lrelease" "$DST/bin/" \
    && cp "$SRC/libexec/moc" "$DST/libexec/" \
    && for mod in QtConcurrent QtCore QtGui QtNetwork QtOpenGL QtOpenGLWidgets QtQml QtWidgets; do \
         cp -a "$SRC/include/$mod" "$DST/include/"; \
       done \
    && rm -rf "$DST"/include/Qt*/6.5.3 \
    && for lib in \
         libQt6Concurrent libQt6Core libQt6DBus libQt6Gui libQt6Network \
         libQt6OpenGL libQt6OpenGLWidgets libQt6Qml libQt6WaylandClient \
         libQt6WaylandEglClientHwIntegration libQt6Widgets libQt6XcbQpa \
         libicudata libicui18n libicuuc; do \
         cp -a "$SRC/lib/${lib}.so"* "$DST/lib/"; \
       done \
    && for pdir in platforms platformthemes platforminputcontexts tls xcbglintegrations \
                   wayland-graphics-integration-client wayland-shell-integration \
                   wayland-decoration-client imageformats; do \
         cp -a "$SRC/plugins/$pdir" "$DST/plugins/"; \
       done \
    && rm -rf /tmp/aqt /tmp/qt-full /var/lib/apt/lists/* \
    && git config --system --add safe.directory '*'
