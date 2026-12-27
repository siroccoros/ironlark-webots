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

#include "WbSimulationWorld.hpp"
#include "WbWrenOpenGlContext.hpp"

#include "WbBoundingSphere.hpp"
#include "WbDownloadManager.hpp"
#include "WbLog.hpp"
#include "WbMassChecker.hpp"
#include "WbNodeOperations.hpp"
#include "WbNodeUtilities.hpp"
#include "WbOdeContact.hpp"
#include "WbOdeContext.hpp"
#include "WbOdeDebugger.hpp"
#include "WbOdeGeomData.hpp"
#include "WbPaintTexture.hpp"
#include "WbPerformanceLog.hpp"
#include "WbPhysicsPlugin.hpp"
#include "WbPreferences.hpp"
#include "WbRadio.hpp"
#include "WbRandom.hpp"
#include "WbRobot.hpp"
#include "WbSimulationCluster.hpp"
#include "WbSimulationState.hpp"
#include "WbSoundEngine.hpp"
#include "WbTemplateManager.hpp"
#include "WbTokenizer.hpp"
#include "WbViewpoint.hpp"
#include "WbWrenRenderingContext.hpp"
#include "WbFastImageDecoder.hpp"
#include "WbIronlarkProf.hpp"

#include <QtCore/QCoreApplication>
#include <QtCore/QTimer>
#include <QtCore/QtGlobal>

#include <cassert>
#include <cmath>

WbSimulationWorld *WbSimulationWorld::instance() {
  return static_cast<WbSimulationWorld *>(WbWorld::instance());
}

WbSimulationWorld::WbSimulationWorld(WbTokenizer *tokenizer) :
  WbWorld(tokenizer),
  mCluster(NULL),
  mOdeContext(new WbOdeContext()),  // create ODE worlds and spaces
  mPhysicsPlugin(NULL),
  mTimer(new QTimer(this)),
  mRealTimeDeadlineActive(false),
  mSimulationHasRunAfterSave(false) {
  mTimer->setTimerType(Qt::PreciseTimer);
  if (mWorldLoadingCanceled)
    return;

  emit worldLoadingStatusHasChanged(tr("Downloading assets"));
  emit worldLoadingHasProgressed(0);
  WbDownloadManager::instance()->reset();
  root()->downloadAssets();
  int progress = WbDownloadManager::instance()->progress();
  while (progress < 100) {
    QCoreApplication::processEvents(QEventLoop::WaitForMoreEvents);
    int newProgress = WbDownloadManager::instance()->progress();
    if (newProgress != progress) {
      progress = newProgress;
      emit worldLoadingHasProgressed(progress);
    }
  }

  mSleepRealTime = basicTimeStep();

  WbPerformanceLog *log = WbPerformanceLog::instance();
  if (log)
    log->setTimeStep(basicTimeStep());

  WbSimulationState::instance()->resetTime();
  // Reset random seed to ensure reproducible simulations.
  updateRandomSeed();
  updateNumberOfThreads();
  connect(WbPreferences::instance(), &WbPreferences::changedByUser, this, &WbSimulationWorld::updateNumberOfThreads);

  // create clusters and start threads
  mCluster = new WbSimulationCluster(mOdeContext);

  emit worldLoadingStatusHasChanged(tr("Loading plugins (if any)"));
  // see if physics plugin is required
  const QString &physics = worldInfo()->physics();
  if (!physics.isEmpty()) {
    // try to load physics plugin and resolve functions
    mPhysicsPlugin = new WbPhysicsPlugin(physics);
    if (!mPhysicsPlugin->load()) {
      // load has failed: destroy the plugin
      delete mPhysicsPlugin;
      mPhysicsPlugin = NULL;
    }
  }

  setIsLoading(true);
  const double rssBeforeFinalize = WbIronlarkProf::instance().enabled ? WbIronlarkProf::rss_mib() : 0.0;
  const uint64_t tFin0 = WbIronlarkProf::instance().enabled ? WbIronlarkProf::now_ns() : 0;
  // Concurrently decode & BC1/BC3-compress world textures across worker cores while main thread finalizes.
  // Keep WREN OpenGL context current across finalize() to eliminate ~1500 redundant glXMakeCurrent driver calls.
  const bool preloadTextures = WbSimulationState::instance()->isRendering();
  if (preloadTextures)
    WbFastImageDecoder::PreloadPool::instance().start(root());
  WbWrenOpenGlContext::makeWrenCurrent();
  root()->finalize();
  WbWrenOpenGlContext::doneWren();
  if (preloadTextures)
    WbFastImageDecoder::PreloadPool::instance().finish();
  finalize();
  if (WbIronlarkProf::instance().enabled) {
    fprintf(stderr, "[ironlark-prof] world finalize=%.1fms RSS=%.1fMiB (before=%.1fMiB, topSolids=%d)\n",
            (WbIronlarkProf::now_ns() - tFin0) * 1e-6, WbIronlarkProf::rss_mib(), rssBeforeFinalize, (int)topSolids().size());
    fflush(stderr);
  }
  setIsLoading(false);

  if (mWorldLoadingCanceled)
    return;

  WbMassChecker::instance()->checkMasses();

  emit worldLoadingStatusHasChanged(tr("Initializing plugins (if any)"));

  if (mPhysicsPlugin) {
    mPhysicsPlugin->connectReceiver(worldInfo()->physicsReceiver());
    mPhysicsPlugin->init();
  }

  mCluster->handleInitialCollisions();

  WbPaintTexture::init();
  WbRadio::createAndSetupPluginObjects();

  WbSoundEngine::setWorld(this);

  if (log)
    log->stopMeasure(WbPerformanceLog::LOADING);

  connect(mTimer, &QTimer::timeout, this, &WbSimulationWorld::triggerStepFromTimer);
  const WbSimulationState *const s = WbSimulationState::instance();
  connect(s, &WbSimulationState::rayTracingEnabled, this, &WbSimulationWorld::rayTracingEnabled);
  connect(s, &WbSimulationState::modeChanged, this, &WbSimulationWorld::modeChanged);
  modeChanged();
  connect(this, &WbSimulationWorld::physicsStepStarted, s, &WbSimulationState::physicsStepStarted);
  connect(this, &WbSimulationWorld::physicsStepEnded, s, &WbSimulationState::physicsStepEnded);
  connect(this, &WbSimulationWorld::cameraRenderingStarted, s, &WbSimulationState::cameraRenderingStarted);
  connect(worldInfo(), &WbWorldInfo::optimalThreadCountChanged, this, &WbSimulationWorld::updateNumberOfThreads);
  connect(worldInfo(), &WbWorldInfo::randomSeedChanged, this, &WbSimulationWorld::updateRandomSeed);

  if (WbTokenizer::worldFileVersion() < WbVersion(2021, 1, 1))
    WbLog::info(tr("You are using a world from an old version of Webots. The backwards compability algorithm will try to "
                   "convert it. Refer to the wiki for more information: "
                   "https://cyberbotics.com/doc/guide/upgrading-webots"));

  WbNodeUtilities::fixBackwardCompatibility(WbWorld::instance()->root());
}

WbSimulationWorld::~WbSimulationWorld() {
  setIsCleaning(true);

  WbPerformanceLog *log = WbPerformanceLog::instance();
  if (log)
    log->worldClosed(fileName(), logWorldMetrics());

  delete mTimer;

  WbPaintTexture::cleanup();
  WbSoundEngine::setWorld(NULL);

  // this must be done before deleting mCluster, because ODE
  // objects must be still existing during webots_physics_cleanup()
  delete mPhysicsPlugin;

  // this will destroy all the geoms and bodies
  // this must be done before deleting the space and world (right below)
  root()->deleteAllChildren();

  // this must be called after the nodes have been destroyed
  delete mCluster;

  // delete (spaces, worlds) etc.
  delete mOdeContext;

  mAddedNode.clear();

  setIsCleaning(false);
}

void WbSimulationWorld::step() {
  WbPerformanceLog *log = WbPerformanceLog::instance();
  if (log)
    log->stepChanged();

  const double timeStep = basicTimeStep();

  const bool isRealTime = WbSimulationState::instance()->isRealTime();
  if (isRealTime) {
    const auto now = std::chrono::steady_clock::now();
    const auto stepDur = std::chrono::nanoseconds(static_cast<int64_t>(std::llround(timeStep * 1e6)));
    if (!mRealTimeDeadlineActive) {
      mNextStepDeadline = now;
      mRealTimeDeadlineActive = true;
    }
    mNextStepDeadline += stepDur;
    const auto maxLag = std::chrono::milliseconds(50);
    if (now - mNextStepDeadline > maxLag)
      mNextStepDeadline = now;
  }

  emit physicsStepStarted();

  WbIronlarkProf &prof = WbIronlarkProf::instance();
  const uint64_t tPre0 = prof.enabled ? WbIronlarkProf::now_ns() : 0;
  if (log)
    log->startMeasure(WbPerformanceLog::PRE_PHYSICS_STEP);
  mOdeContacts.clear();
  const int size = mImmersionGeoms.size();
  for (int i = 0; i < size; ++i)
    dImmersionOutlineDestroy(mImmersionGeoms.at(i).outline);
  mImmersionGeoms.clear();

  const QList<WbRobot *> &robotListPre = robots();
  for (int i = 0; i < robotListPre.size(); ++i) {
    WbRobot *const robot = robotListPre[i];
    robot->processImmediateMessages();
    if (i >= robots().size())
      break;
  }

  // Only step active top solids (dynamic, robots, moving kinematics, or jerked)
  const QList<WbSolid *> &l = activeTopSolids();
  for (int i = 0; i < l.size(); ++i)
    l[i]->prePhysicsStep(timeStep);

  WbPaintTexture::prePhysicsStep(timeStep);

  if (mPhysicsPlugin)
    mPhysicsPlugin->step();

  WbRadio::runPlugin(timeStep);
  const uint64_t tOde0 = prof.enabled ? WbIronlarkProf::now_ns() : 0;
  if (prof.enabled)
    prof.pre_ns += (tOde0 - tPre0);
  if (log) {
    log->stopMeasure(WbPerformanceLog::PRE_PHYSICS_STEP);
    log->startMeasure(WbPerformanceLog::PHYSICS_STEP);
  }
  mCluster->step();
  const uint64_t tPost0 = prof.enabled ? WbIronlarkProf::now_ns() : 0;
  if (prof.enabled)
    prof.ode_ns += (tPost0 - tOde0);
  if (log) {
    log->stopMeasure(WbPerformanceLog::PHYSICS_STEP);
    log->startMeasure(WbPerformanceLog::POST_PHYSICS_STEP);
  }

  WbSoundEngine::updateAfterPhysicsStep();

  WbOdeDebugger::instance()->step();

  // give a chance to read the dJointFeedback structs
  if (mPhysicsPlugin)
    mPhysicsPlugin->stepEnd();

  // call postPhysicsStep on active Solids to assign new coordinates
  for (int i = 0; i < l.size(); ++i)
    l[i]->postPhysicsStep();

  emit physicsStepEnded();

  if (mResetRequested) {
    WbWorld::instance()->reset(false);
    emit resetRequested(false);
  }

  WbSimulationState::instance()->increaseTime(timeStep);
  viewpoint()->updateFollowUp();

  const uint64_t tCam0 = prof.enabled ? WbIronlarkProf::now_ns() : 0;
  if (prof.enabled)
    prof.post_ns += (tCam0 - tPost0);
  if (log)
    log->stopMeasure(WbPerformanceLog::POST_PHYSICS_STEP);

  // update camera textures before main rendering
  const QList<WbRobot *> robotList = robots();
  for (int i = 0; i < robotList.size(); ++i) {
    WbRobot *robot = robotList[i];
    if (robot->isControllerStarted())
      robot->renderCameras();
  }
  if (prof.enabled) {
    prof.cam_step_ns += (WbIronlarkProf::now_ns() - tCam0);
    prof.maybe_report();
  }

  if (WbSimulationState::instance()->isRealTime()) {
    const auto after = std::chrono::steady_clock::now();
    const auto remaining = mNextStepDeadline - after;
    const int delayMs =
      (remaining > std::chrono::nanoseconds(0)) ?
        static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(remaining).count()) :
        0;
    mTimer->start(delayMs);
  }

  if (!mSimulationHasRunAfterSave) {
    mSimulationHasRunAfterSave = true;
    emit simulationStartedAfterSave(true);
  }
}

void WbSimulationWorld::pauseStepTimer() {
  mTimer->stop();
  mRealTimeDeadlineActive = false;
}

void WbSimulationWorld::restartStepTimer() {
  const WbSimulationState::Mode mode = WbSimulationState::instance()->mode();
  if (!mTimer->isActive() && (mode == WbSimulationState::REALTIME || mode == WbSimulationState::FAST)) {
    if (mode == WbSimulationState::REALTIME) {
      mNextStepDeadline = std::chrono::steady_clock::now();
      mRealTimeDeadlineActive = true;
      mTimer->start(1);
    } else
      mTimer->start(0);
  }
}

void WbSimulationWorld::modeChanged() {
  WbPerformanceLog *log = WbPerformanceLog::instance();

  const WbSimulationState::Mode mode = WbSimulationState::instance()->mode();
  switch (mode) {
    case WbSimulationState::PAUSE:
      mTimer->stop();
      mRealTimeDeadlineActive = false;
      WbSoundEngine::setPause(true);
      WbSoundEngine::setMute(WbPreferences::instance()->value("Sound/mute").toBool());
      if (log)
        log->stopMeasure(WbPerformanceLog::SPEED_FACTOR);
      break;
    case WbSimulationState::STEP:
      WbSoundEngine::setMute(WbPreferences::instance()->value("Sound/mute").toBool());
      break;
    case WbSimulationState::REALTIME:
      mNextStepDeadline = std::chrono::steady_clock::now();
      mRealTimeDeadlineActive = true;
      WbSoundEngine::setPause(false);
      WbSoundEngine::setMute(WbPreferences::instance()->value("Sound/mute").toBool());
      mTimer->start(1);
      break;
    case WbSimulationState::FAST:
      mRealTimeDeadlineActive = false;
      WbSoundEngine::setPause(false);
      WbSoundEngine::setMute(true);
      mTimer->start(0);  // the 0 argument here is important, don't remove it
      break;
    case WbSimulationState::NONE:
      assert(false);
      break;
  }
}

void WbSimulationWorld::propagateBoundingObjectMaterialUpdate(bool onMenuAction) {
  const QList<WbSolid *> &l = topSolids();
  foreach (WbSolid *const solid, l)
    solid->propagateBoundingObjectMaterialUpdate(onMenuAction);
}

void WbSimulationWorld::checkNeedForBoundingMaterialUpdate() {
  const WbWrenRenderingContext *const context = WbWrenRenderingContext::instance();
  const int showAllBoundingObjects = context->isOptionalRenderingEnabled(WbWrenRenderingContext::VF_ALL_BOUNDING_OBJECTS);

  if (!showAllBoundingObjects && !WbSimulationState::instance()->isRendering())
    return;

  if (showAllBoundingObjects && WbSimulationState::instance()->isRendering()) {
    connect(this, &WbSimulationWorld::physicsStepEnded, this, &WbSimulationWorld::propagateBoundingObjectUpdate,
            Qt::UniqueConnection);
    propagateBoundingObjectMaterialUpdate(true);
  } else
    disconnect(this, &WbSimulationWorld::physicsStepEnded, this, &WbSimulationWorld::propagateBoundingObjectUpdate);
}

void WbSimulationWorld::rayTracingEnabled() {
  WbBoundingSphere::enableUpdates(true, root()->boundingSphere());
}

void WbSimulationWorld::updateNumberOfThreads() {
  int numberOfthreads =
    qMin(WbPreferences::instance()->value("General/numberOfThreads", 1).toInt(), WbWorld::instance()->optimalThreadCount());
  mOdeContext->setNumberOfThreads(numberOfthreads);
}

void WbSimulationWorld::updateRandomSeed() {
  assert(worldInfo());
  int seed = worldInfo()->randomSeed();
  if (seed < 0)
    seed = QDateTime::currentMSecsSinceEpoch() + QCoreApplication::applicationPid();
  WbRandom::setSeed(seed);  // Webots random seed
  dRandSetSeed(seed);       // ODE random seed
}

void WbSimulationWorld::storeLastSaveTime() {
  mSimulationHasRunAfterSave = false;
}

bool WbSimulationWorld::simulationHasRunAfterSave() {
  return mSimulationHasRunAfterSave;
}

void WbSimulationWorld::reset(bool restartControllers) {
  WbWorld::reset(restartControllers);
  WbSimulationState::instance()->pauseSimulation();
  WbSimulationState::instance()->resetTime();
  WbTemplateManager::instance()->blockRegeneration(true);
  if (mPhysicsPlugin && mPhysicsPlugin->isLoaded())
    mPhysicsPlugin->cleanup();
  foreach (WbNode *node, mAddedNode) {
    if (mAddedNode.contains(node))  // the node may already have been remove if it is a children of another previously removed
      WbNodeOperations::instance()->deleteNode(node, true);
  }
  mAddedNode.clear();
  root()->reset("__init__");
  WbTemplateManager::instance()->blockRegeneration(false);
  mImmersionGeoms.clear();
  mCluster->handleInitialCollisions();
  dImmersionLinkGroupEmpty(mCluster->immersionLinkGroup());
  WbSoundEngine::stopAllSources();
  if (restartControllers) {
    foreach (WbRobot *const robot, robots()) {
      if (robot->isControllerStarted())
        robot->restartController();
    }
  }
  updateRandomSeed();
  if (WbDownloadManager::instance()->progress() == 100)
    WbSimulationState::instance()->resumeSimulation();
  if (mPhysicsPlugin)
    mPhysicsPlugin->init();
  storeLastSaveTime();
  setModified(false);
}

void WbSimulationWorld::storeAddedNodeIfNeeded(WbNode *node) {
  mAddedNode << node;
  connect(node, &QObject::destroyed, this, &WbSimulationWorld::removeNodeFromAddedNodeList);
}

void WbSimulationWorld::removeNodeFromAddedNodeList(const QObject *node) {
  const WbNode *n = static_cast<const WbNode *>(node);
  mAddedNode.removeAll(n);
}

bool WbSimulationWorld::saveAs(const QString &fileName) {
  mAddedNode.clear();
  return WbWorld::saveAs(fileName);
}
