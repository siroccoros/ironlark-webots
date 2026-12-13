#!/bin/bash
set -euo pipefail

QT_VERSION=6.5.3
QT_INSTALL_ROOT="${QT_INSTALL_ROOT:-$HOME/Qt}"
QT_INSTALLATION_PATH="${QT_INSTALL_ROOT}/${QT_VERSION}/gcc_64"

if [ ! -f "${QT_INSTALLATION_PATH}/lib/libQt6Core.so.${QT_VERSION}" ]; then
  if command -v aqt >/dev/null 2>&1; then
    AQT=(aqt)
  elif python3 -c "import aqt" >/dev/null 2>&1; then
    AQT=(python3 -m aqt)
  elif command -v uvx >/dev/null 2>&1; then
    AQT=(uvx --from aqtinstall aqt)
  else
    AQT_VENV="${TMPDIR:-/tmp}/ironlark-aqt-venv"
    if [ ! -x "${AQT_VENV}/bin/aqt" ]; then
      python3 -m venv "${AQT_VENV}"
      "${AQT_VENV}/bin/pip" install --quiet --no-input aqtinstall
    fi
    AQT=("${AQT_VENV}/bin/aqt")
  fi
  "${AQT[@]}" install-qt --outputdir "${QT_INSTALL_ROOT}" linux desktop "${QT_VERSION}" gcc_64
fi

QT_INSTALLATION_BIN_PATH="${QT_INSTALLATION_PATH}/bin"
QT_INSTALLATION_LIBEXEC_PATH="${QT_INSTALLATION_PATH}/libexec"
QT_INSTALLATION_LIB_PATH="${QT_INSTALLATION_PATH}/lib"
QT_INSTALLATION_INCLUDE_PATH="${QT_INSTALLATION_PATH}/include"
QT_INSTALLATION_PLUGINS_PATH="${QT_INSTALLATION_PATH}/plugins"

WEBOTS_HOME="$(cd "$(dirname "${BASH_SOURCE[0]}")"/../.. && pwd)"
echo "Installing Qt ${QT_VERSION} into ${WEBOTS_HOME}"

cd "${WEBOTS_HOME}"
rm -f bin/qt/lrelease bin/qt/moc
rm -rf include/qt lib/webots/qt lib/webots/libQt6* lib/webots/libicu*

mkdir -p \
  bin/qt \
  include/qt/{QtConcurrent,QtCore,QtGui,QtNetwork,QtOpenGL,QtOpenGLWidgets,QtQml,QtWidgets} \
  lib/webots/qt/libexec \
  lib/webots/qt/plugins/{imageformats,platforms,platformthemes,platforminputcontexts,tls,xcbglintegrations,wayland-graphics-integration-client,wayland-shell-integration,wayland-decoration-client}

cp "${QT_INSTALLATION_BIN_PATH}/lrelease" bin/qt/
cp "${QT_INSTALLATION_LIBEXEC_PATH}/moc" bin/qt/

for mod in QtConcurrent QtCore QtGui QtNetwork QtOpenGL QtOpenGLWidgets QtQml QtWidgets; do
  cp -r "${QT_INSTALLATION_INCLUDE_PATH}/${mod}" "include/qt/${mod}/"
done
rm -rf include/qt/Qt*/*/"${QT_VERSION}"

for lib in \
  libQt6Concurrent libQt6Core libQt6DBus libQt6Gui libQt6Network \
  libQt6OpenGL libQt6OpenGLWidgets libQt6Qml libQt6WaylandClient \
  libQt6WaylandEglClientHwIntegration libQt6Widgets libQt6XcbQpa \
  libicudata libicui18n libicuuc; do
  cp -a "${QT_INSTALLATION_LIB_PATH}/${lib}.so"* lib/webots/
done

printf '[Paths]\nPrefix = ..\n' > lib/webots/qt/libexec/qt.conf
cp -a "${QT_INSTALLATION_PLUGINS_PATH}/platforms/libqxcb.so" lib/webots/qt/plugins/platforms/
cp -a "${QT_INSTALLATION_PLUGINS_PATH}/platforms/libqwayland-egl.so" lib/webots/qt/plugins/platforms/
cp -a "${QT_INSTALLATION_PLUGINS_PATH}/platforms/libqwayland-generic.so" lib/webots/qt/plugins/platforms/
cp -a "${QT_INSTALLATION_PLUGINS_PATH}/platformthemes/"* lib/webots/qt/plugins/platformthemes/
cp -a "${QT_INSTALLATION_PLUGINS_PATH}/platforminputcontexts/libcomposeplatforminputcontextplugin.so" lib/webots/qt/plugins/platforminputcontexts/
cp -a "${QT_INSTALLATION_PLUGINS_PATH}/platforminputcontexts/libibusplatforminputcontextplugin.so" lib/webots/qt/plugins/platforminputcontexts/
cp -a "${QT_INSTALLATION_PLUGINS_PATH}/tls/"*.so lib/webots/qt/plugins/tls/
cp -a "${QT_INSTALLATION_PLUGINS_PATH}/xcbglintegrations/libqxcb-glx-integration.so" lib/webots/qt/plugins/xcbglintegrations/
cp -a "${QT_INSTALLATION_PLUGINS_PATH}/wayland-graphics-integration-client/"* lib/webots/qt/plugins/wayland-graphics-integration-client/
cp -a "${QT_INSTALLATION_PLUGINS_PATH}/wayland-shell-integration/"* lib/webots/qt/plugins/wayland-shell-integration/
cp -a "${QT_INSTALLATION_PLUGINS_PATH}/wayland-decoration-client/"* lib/webots/qt/plugins/wayland-decoration-client/
cp -a "${QT_INSTALLATION_PLUGINS_PATH}/imageformats/libqjpeg.so" lib/webots/qt/plugins/imageformats/

echo "Done."
