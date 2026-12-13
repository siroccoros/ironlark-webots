// Copyright 1996-2024 Cyberbotics Ltd.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     https://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "WbApplication.hpp"
#include "WbIronlarkProf.hpp"

#include "WbAnimationRecorder.hpp"
#include "WbApplicationInfo.hpp"
#include "WbBoundingSphere.hpp"
#include "WbControlledWorld.hpp"
#include "WbDownloadManager.hpp"
#include "WbLog.hpp"
#include "WbNodeOperations.hpp"
#include "WbParser.hpp"
#include "WbPreferences.hpp"
#include "WbProject.hpp"
#include "WbProtoManager.hpp"
#include "WbSimulationState.hpp"
#include "WbSolid.hpp"
#include "WbStandardPaths.hpp"
#include "WbSysInfo.hpp"
#include "WbTokenizer.hpp"
#include "WbVersion.hpp"
#include "WbWorld.hpp"

#include <QtCore/QDateTime>
#include <QtCore/QDir>
#include <QtCore/QDirIterator>
#include <QtCore/QElapsedTimer>

#include <cassert>
#ifdef __linux__
#include <malloc.h>
#endif

WbApplication *WbApplication::cInstance = NULL;
volatile sig_atomic_t WbApplication::cQuitRequested = 0;
static QString gProjectLibsInPath;
static QElapsedTimer gWorldLoadTimer;

bool updateParsingProgress(int progress) {
  WbApplication::instance()->setWorldLoadingProgress(progress);
  return !WbApplication::instance()->wasWorldLoadingCanceled();
}

void updateDownloadingProgress(int progress) {
  if (WbDownloadManager::instance()->isCompleted())
    emit WbApplication::instance()->deleteWorldLoadingProgressDialog();
  else {
    WbApplication::instance()->setWorldLoadingStatus(WbApplication::instance()->tr("Downloading assets"));
    WbApplication::instance()->setWorldLoadingProgress(progress);
  }
}

WbApplication::WbApplication() {
  assert(cInstance == NULL);
  cInstance = this;

  mWorld = NULL;
  mWorldLoadingCanceled = false;
  mWorldLoadingProgressDialogCreated = false;
  gWorldLoadTimer.restart();
  WbDownloadManager::instance()->setProgressUpdateCallback(&updateDownloadingProgress);

  WbPreferences::createInstance("Cyberbotics", "Webots", WbApplicationInfo::version());

  mStartupPath = QDir::currentPath();

  // compute WEBOTS_HOME without trailing "/"
  QString WEBOTS_HOME(QDir::toNativeSeparators(WbStandardPaths::webotsHomePath()));
  WEBOTS_HOME.chop(1);

  // Webots must execute in its home directory
  QDir::setCurrent(WEBOTS_HOME);

  // needed for Webots controllers
  qputenv("WEBOTS_HOME", WEBOTS_HOME.toUtf8());

#ifdef _WIN32
  // On Windows, if Webots is started from a DOS console or from the
  // Windows desktop, we need to remove the path to msys\1.0\bin (if any)
  // to prevent the Makefile to use the mkdir.exe and rmdir.exe provided
  // by MSYS which conflict with the corresponding DOS commands (same
  // name but different syntax) and cause the Makefile to fail.
  // If Webots is started from MSYS, we shouldn't remove this path.
  QString MSYSTEM(qgetenv("MSYSTEM"));
  QString TERM(qgetenv("TERM"));
  if (MSYSTEM != "MINGW32" && TERM != "cygwin") {  // we are in the DOS or Windows Desktop case, not MSYS
    QString path(qgetenv("Path"));
    QString newPath(path);
    while (1) {
      const int i = newPath.indexOf("\\msys\\1.0\\bin", 0, Qt::CaseInsensitive);
      if (i == -1)
        break;
      int j = 0;
      for (j = i; j > 0; j--) {
        if (newPath[j] == ':')
          break;  // Volume separator
      }
      j--;  // points to volume name (e.g., "C")
      newPath = newPath.mid(0, j) + newPath.mid(i + 14);
    }
    qputenv("Path", QByteArray(newPath.toUtf8()));
  }
#endif
}

WbApplication::~WbApplication() {
  delete mWorld;
  WbPreferences::cleanup();
  WbNodeOperations::cleanup();
  cInstance = NULL;

  // remove temporary folder
  QDir tmpDir(WbStandardPaths::webotsTmpPath());
  tmpDir.removeRecursively();
}

void WbApplication::setup() {
  WbNodeOperations *nodeOperations = WbNodeOperations::instance();

  // Animation recorder excised for minimal footprint in Ironlark Webots.
  connect(this, &WbApplication::deleteWorldLoadingProgressDialog, this,
          &WbApplication::setWorldLoadingProgressDialogCreatedtoFalse);
}

void WbApplication::setWorldLoadingProgress(const int progress) {
  (void)progress;
}

void WbApplication::setWorldLoadingStatus(const QString &status) {
  (void)status;
}

void WbApplication::setWorldLoadingCanceled() {
  mWorldLoadingCanceled = true;
  WbDownloadManager::instance()->abort();
  emit worldLoadingWasCanceled();
}

void WbApplication::setWorldLoadingProgressDialogCreatedtoFalse() {
  mWorldLoadingProgressDialogCreated = false;
}

bool WbApplication::wasWorldLoadingCanceled() const {
  return mWorldLoadingCanceled;
}

void WbApplication::cancelWorldLoading(bool loadEmpty, bool deleteWorld) {
  emit deleteWorldLoadingProgressDialog();

  if (deleteWorld) {
    delete mWorld;
    mWorld = NULL;
  }

  WbLog::setConsoleLogsPostponed(false);
  WbLog::showPendingConsoleMessages();

  if (loadEmpty)
    loadWorld(WbProject::newWorldPath(), false);
}

bool WbApplication::isValidWorldFileName(const QString &worldName) {
  QFileInfo worldNameInfo(worldName);
  if (!worldNameInfo.exists() || !worldNameInfo.isFile() || !worldNameInfo.isReadable()) {
    WbLog::error(tr("Could not open file: '%1'.").arg(worldName));
    return false;
  }
  if (QString::compare(worldNameInfo.suffix(), "wbt", Qt::CaseInsensitive) != 0) {
    WbLog::error(tr("Could not open file: '%1'. The world file extension must be '.wbt'.").arg(worldName));
    return false;
  }
  return true;
}

void WbApplication::loadWorld(QString worldName, bool reloading, bool isLoadingAfterDownload) {
  disconnect(WbProtoManager::instance(), &WbProtoManager::worldLoadCompleted, this, &WbApplication::loadWorld);
  bool isValidProject = true;
  const QString newProjectPath = WbProject::projectPathFromWorldFile(worldName, isValidProject);
  WbProject::setCurrent(new WbProject(newProjectPath));

  // decisive load signal should come from WbProtoManager (to ensure all assets are available)
  if (!isLoadingAfterDownload) {
    connect(WbProtoManager::instance(), &WbProtoManager::worldLoadCompleted, this, &WbApplication::loadWorld);
    WbProtoManager::instance()->retrieveExternProto(worldName, reloading);
    return;
  }

  mWorldLoadingCanceled = false;
  mWorldLoadingProgressDialogCreated = false;
  gWorldLoadTimer.restart();

  WbNodeOperations::instance()->enableSolidNameClashCheckOnNodeRegeneration(false);

  worldName = QDir::cleanPath(worldName);

  setWorldLoadingStatus(tr("Reading world file "));
  if (wasWorldLoadingCanceled()) {
    cancelWorldLoading(true);
    return;
  }

  WbIronlarkProf &prof = WbIronlarkProf::instance();
  const uint64_t tTok = prof.enabled ? WbIronlarkProf::now_ns() : 0;
  WbTokenizer tokenizer;
  const int errors = tokenizer.tokenize(worldName);
  prof.phase("tokenizer.tokenize", tTok);
  if (errors > 0) {
    WbLog::error(tr("'%1': Failed to load due to invalid token(s).").arg(worldName));
    cancelWorldLoading(false);
    return;
  }

  setWorldLoadingStatus(tr("Parsing world"));
  if (wasWorldLoadingCanceled()) {
    cancelWorldLoading(true);
    return;
  }

  const uint64_t tParse = prof.enabled ? WbIronlarkProf::now_ns() : 0;
  WbParser parser(&tokenizer);
  if (!parser.parseWorld(worldName, &updateParsingProgress)) {
    WbLog::error(tr("'%1': Failed to load due to syntax error(s).").arg(worldName));
    cancelWorldLoading(true);
    return;
  }
  prof.phase("parser.parseWorld", tParse);

  emit preWorldLoaded(reloading);
  // create a file in tmp path for ipc extern controllers
  QFile loading_file(WbStandardPaths::webotsTmpPath() + "loading");
  loading_file.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::Truncate);

  bool isFirstLoad = (mWorld == NULL);
  delete mWorld;

  if (wasWorldLoadingCanceled()) {
    cancelWorldLoading(true, true);
    return;
  }

  WbBoundingSphere::enableUpdates(false);

  const uint64_t tCW = prof.enabled ? WbIronlarkProf::now_ns() : 0;
  mWorld = new WbControlledWorld(&tokenizer);
  WbProtoManager::instance()->releaseTransientParseData();
  prof.phase("new WbControlledWorld", tCW);
  if (mWorld->wasWorldLoadingCanceled()) {
    cancelWorldLoading(true, true);
    return;
  }

  WbSimulationState::instance()->setEnabled(true);

  const uint64_t tDict = prof.enabled ? WbIronlarkProf::now_ns() : 0;
  WbNodeOperations::instance()->updateDictionary(true, mWorld->root());
  prof.phase("updateDictionary", tDict);

  const uint64_t tPost = prof.enabled ? WbIronlarkProf::now_ns() : 0;
  emit postWorldLoaded(reloading, isFirstLoad);
#ifdef __linux__
  malloc_trim(0);
#endif
  prof.phase("postWorldLoaded", tPost);
  if (prof.enabled) {
    fprintf(stderr, "[ironlark-boot] breakdown: tex=%lu(%.1fms, gl=%.1fms, pool=%lu, %.1fMiB_cpu) assimp=%lu(%.1fms) wrenMesh=%lu(%.1fms) bg=%.1fms\n",
            (unsigned long)prof.load_tex_count, prof.load_tex_ns * 1e-6, prof.load_tex_gl_ns * 1e-6,
            (unsigned long)prof.load_tex_pool_hits, prof.load_tex_bytes / (1024.0 * 1024.0),
            (unsigned long)prof.load_mesh_count, prof.load_mesh_ns * 1e-6,
            (unsigned long)prof.load_wren_mesh_count, prof.load_wren_mesh_ns * 1e-6,
            prof.load_bg_ns * 1e-6);
    fflush(stderr);
  }
  loading_file.remove();

  emit deleteWorldLoadingProgressDialog();

  WbNodeOperations::instance()->enableSolidNameClashCheckOnNodeRegeneration(true);
  WbBoundingSphere::enableUpdates(WbSimulationState::instance()->isRayTracingEnabled(), mWorld->root()->boundingSphere());

  emit worldLoadCompleted();
}

void WbApplication::takeScreenshot(const QString &fileName, int quality) {
  emit requestScreenshot(fileName, quality);
}

void WbApplication::simulationQuit(int exitStatus) {
  cQuitRequested = 1;
  emit simulationQuitRequested(exitStatus);
}

void WbApplication::worldReload() {
  emit worldReloadRequested();
}

void WbApplication::simulationReset(bool restartControllers) {
  WbWorld::instance()->reset(restartControllers);
  emit simulationResetRequested(restartControllers);
}

void WbApplication::startVideoCapture(const QString &fileName, int type, int width, int height, int quality, int acceleration,
                                      bool showCaption) {
  emit videoCaptureStarted(fileName, type, width, height, quality, acceleration, showCaption);
}

void WbApplication::stopVideoCapture() {
  emit videoCaptureStopped(false);
}

void WbApplication::startAnimationCapture(const QString &fileName) {
  emit animationCaptureStarted(fileName);
}

void WbApplication::stopAnimationCapture() {
  emit animationCaptureStopped();
}

void WbApplication::resetPhysics() {
  foreach (WbSolid *solid, WbWorld::instance()->topSolids())
    solid->resetPhysics();
}
