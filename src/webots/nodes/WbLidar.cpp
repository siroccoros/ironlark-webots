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

#include "WbLidar.hpp"

#include "WbBoundingSphere.hpp"
#include "WbDataStream.hpp"
#include "WbFieldChecker.hpp"
#include "WbPerspective.hpp"
#include "WbRandom.hpp"
#include "WbRgb.hpp"
#include "WbSensor.hpp"
#include "WbSimulationState.hpp"
#include "WbViewpoint.hpp"
#include "WbWorld.hpp"
#include "WbWrenCamera.hpp"
#include "WbWrenRenderingContext.hpp"
#include "WbWrenShaders.hpp"
#include "WbIronlarkProf.hpp"

#include "../../controller/c/messages.h"

#include <QtCore/QDataStream>

#include <wren/config.h>
#include <wren/dynamic_mesh.h>
#include <wren/material.h>
#include <wren/node.h>
#include <wren/renderable.h>
#include <wren/scene.h>
#include <wren/static_mesh.h>
#include <wren/transform.h>

#define POINT_CLOUD_RAY_REPRESENTATION_THRESHOLD 2500

void WbLidar::init() {
  mCharType = 'l';
  mIsPointCloudEnabled = false;
  mCurrentRotatingAngle = 0;
  mPreviousRotatingAngle = 0;
  mCurrentTiltAngle = 0;
  mTemporaryImage = NULL;

  mTiltAngle = findSFDouble("tiltAngle");
  mHorizontalResolution = findSFInt("horizontalResolution");
  mVerticalFieldOfView = findSFDouble("verticalFieldOfView");
  mNumberOfLayers = findSFInt("numberOfLayers");
  mMinRange = findSFDouble("minRange");
  mMaxRange = findSFDouble("maxRange");
  mResolution = findSFDouble("resolution");
  mDefaultFrequency = findSFDouble("defaultFrequency");
  mMinFrequency = findSFDouble("minFrequency");
  mMaxFrequency = findSFDouble("maxFrequency");
  mType = findSFString("type");
  mRotatingHead = findSFNode("rotatingHead");

  mFrustumMesh = NULL;
  mFrustumRenderable = NULL;
  mFrustumMaterial = NULL;

  mLidarPointsRenderable = NULL;
  mLidarPointsMesh = NULL;
  mLidarPointsMaterial = NULL;

  mLidarRaysRenderable = NULL;
  mLidarRaysMesh = NULL;
  mLidarRaysMaterial = NULL;

  mActualNumberOfLayers = mNumberOfLayers->value();
  mActualHorizontalResolution = mHorizontalResolution->value();
  mActualVerticalFieldOfView = mVerticalFieldOfView->value();
  mActualFieldOfView = mFieldOfView->value();
  mIsActuallyRotating = mType->value().startsWith('r', Qt::CaseInsensitive);

  mTcpImage = NULL;
  mTcpCloudPoints = NULL;

  mRayTableResolution = 0;
  mRayTableLayers = 0;
  mRayTableVFov = 0.0;
  mRayTableHFov = 0.0;
  mRayTableTilt = 0.0;
  mRayTableRotating = false;
  mNoiseRngSeeded = false;

  // backward compatibility
  WbSFBool *sphericalField = findSFBool("spherical");
  if (!sphericalField->value()) {  // Deprecated in Webots R2023
    parsingWarn("Deprecated 'spherical' field, please use the 'projection' field instead.");
    if (mProjection->value() == "cylindrical") mProjection->setValue("planar");
    sphericalField->setValue(true);
  }
}

WbLidar::WbLidar(WbTokenizer *tokenizer) : WbAbstractCamera("Lidar", tokenizer) {
  init();
}

WbLidar::WbLidar(const WbLidar &other) : WbAbstractCamera(other) {
  init();
}

WbLidar::WbLidar(const WbNode &other) : WbAbstractCamera(other) {
  init();
}

WbLidar::~WbLidar() {
  delete[] mTemporaryImage;
  if (mIsRemoteExternController) {
    if (mIsPointCloudEnabled) delete[] mTcpCloudPoints;
    delete[] mTcpImage;
  }
  if (areWrenObjectsInitialized()) deleteWren();
}

void WbLidar::preFinalize() {
  WbAbstractCamera::preFinalize();

  WbBaseNode *const e = dynamic_cast<WbBaseNode *>(mRotatingHead->value());
  if (e && !e->isPreFinalizedCalled()) e->preFinalize();

  updateNear();
  updateMinRange();
  updateMaxRange();
  updateResolution();
  updateType();
  updateMinFrequency();
  updateMaxFrequency();
  updateDefaultFrequency();
  updateHorizontalResolution();
  updateVerticalFieldOfView();
  updateNumberOfLayers();
}

void WbLidar::postFinalize() {
  WbAbstractCamera::postFinalize();

  WbBaseNode *const e = dynamic_cast<WbBaseNode *>(mRotatingHead->value());
  if (e && !e->isPostFinalizedCalled()) e->postFinalize();

  connect(mNear, &WbSFDouble::changed, this, &WbLidar::updateNear);
  connect(mMinRange, &WbSFDouble::changed, this, &WbLidar::updateMinRange);
  connect(mMaxRange, &WbSFDouble::changed, this, &WbLidar::updateMaxRange);
  connect(mResolution, &WbSFDouble::changed, this, &WbLidar::updateResolution);
  connect(mTiltAngle, &WbSFDouble::changed, this, &WbLidar::updateTiltAngle);
  connect(mType, &WbSFString::changed, this, &WbLidar::updateType);
  connect(mMinFrequency, &WbSFDouble::changed, this, &WbLidar::updateMinFrequency);
  connect(mMaxFrequency, &WbSFDouble::changed, this, &WbLidar::updateMaxFrequency);
  connect(mDefaultFrequency, &WbSFDouble::changed, this, &WbLidar::updateDefaultFrequency);
  connect(mHorizontalResolution, &WbSFDouble::changed, this, &WbLidar::updateHorizontalResolution);
  connect(mVerticalFieldOfView, &WbSFDouble::changed, this, &WbLidar::updateVerticalFieldOfView);
  connect(mNumberOfLayers, &WbSFInt::changed, this, &WbLidar::updateNumberOfLayers);
  connect(mRotatingHead, &WbSFNode::changed, this, &WbLidar::updateRotatingHead);
}

void WbLidar::reset(const QString &id) {
  WbAbstractCamera::reset(id);

  WbNode *const r = mRotatingHead->value();
  if (r) r->reset(id);

  if (mWrenCamera) mWrenCamera->rotateYaw(-mCurrentRotatingAngle);

  mIsPointCloudEnabled = false;
  mCurrentRotatingAngle = 0;
  mPreviousRotatingAngle = 0;
  mNoiseRngSeeded = false;
  if (mTemporaryImage) memset(mTemporaryImage, 0, actualHorizontalResolution() * height() * sizeof(float));
  hidePointCloud();
}

void WbLidar::updateOptionalRendering(int option) {
  if (areWrenObjectsInitialized()) {
    if (option == WbWrenRenderingContext::VF_LIDAR_POINT_CLOUD) {
      if (WbWrenRenderingContext::instance()->isOptionalRenderingEnabled(option) && mIsPointCloudEnabled)
        displayPointCloud();
      else
        hidePointCloud();
    } else if (option == WbWrenRenderingContext::VF_LIDAR_RAYS_PATHS)
      applyFrustumToWren();
  }
}

void WbLidar::initializeImageMemoryMappedFile() {
  WbAbstractCamera::initializeImageMemoryMappedFile();
  if (mImageMemoryMappedFile) {
    // initialize the memory mapped file with a black image
    float *im = lidarImage();
    const int s = actualHorizontalResolution() * actualNumberOfLayers();
    for (int i = 0; i < s; i++)
      im[i] = 0.0f;
  }
  delete[] mTemporaryImage;
  mTemporaryImage = NULL;
  if (!useCpuRaycaster() && (mIsActuallyRotating || height() != actualNumberOfLayers()))
    mTemporaryImage = new float[actualHorizontalResolution() * height()];
}

QString WbLidar::pixelInfo(int x, int y) const {
  if (hasBeenSetup() && !mWrenCamera && mImageMemoryMappedFile) {
    const int res = actualHorizontalResolution();
    const int layers = actualNumberOfLayers();
    if (x >= 0 && x < res && y >= 0 && y < layers)
      return QString::asprintf("depth(%d,%d)=%f", x, y, lidarImage()[y * res + x]);
  }
  WbRgb color;
  if (hasBeenSetup() && mWrenCamera) color = mWrenCamera->copyPixelColourValue(x, y);

  return QString::asprintf("depth(%d,%d)=%f", x, y, color.red());
}

void WbLidar::prePhysicsStep(double ms) {
  WbSolid::prePhysicsStep(ms);
  WbSolid *s = solidEndPoint();
  if (mIsActuallyRotating && mSensor->isEnabled()) {
    double angle = -(ms * 2 * M_PI * mDefaultFrequency->value()) / 1000;
    if (s) s->rotate(WbVector3(0.0, 0.0, angle));
    if (hasBeenSetup()) {
      mWrenCamera->rotateYaw(angle);
      mPreviousRotatingAngle = mCurrentRotatingAngle;
      mCurrentRotatingAngle += angle;
    }
  }
  if (s) s->prePhysicsStep(ms);
}

void WbLidar::postPhysicsStep() {
  WbSolid::postPhysicsStep();
  if (mIsActuallyRotating && mSensor->isEnabled()) copyAllLayersToMemoryMappedFile();
}

void WbLidar::write(WbWriter &writer) const {
  if (writer.isWebots() || writer.isUrdf())
    WbBaseNode::write(writer);
  else
    writeExport(writer);
}

void WbLidar::exportNodeSubNodes(WbWriter &writer) const {
  WbAbstractCamera::exportNodeSubNodes(writer);
  if (writer.isWebots() || writer.isUrdf()) return;

  const WbSolid *s = solidEndPoint();
  if (s) s->write(writer);
}

void WbLidar::addConfigureToStream(WbDataStream &stream, bool reconfigure) {
  WbAbstractCamera::addConfigureToStream(stream, reconfigure);
  stream << (double)mMaxRange->value();
  stream << (short)mNumberOfLayers->value();
  stream << (double)mDefaultFrequency->value();
  stream << (double)mMinFrequency->value();
  stream << (double)mMaxFrequency->value();
  stream << (double)mVerticalFieldOfView->value();
  stream << (double)actualHorizontalResolution();
}

void WbLidar::stepInproc() {
  if (mImageChanged) {
    mImageChanged = false;
    mSensor->resetPendingValue();
    if (!mIsActuallyRotating && mSensor->isEnabled()) copyAllLayersToMemoryMappedFile();
  }
  mNeedToConfigure = false;
  mSendMemoryMappedFile = false;
}

bool WbLidar::setInprocSamplingPeriod(int ms) {
  mRefreshRate =
      mIsActuallyRotating ? static_cast<short>(WbWorld::instance()->basicTimeStep()) : static_cast<short>(ms);
  mSensor->setRefreshRate(mRefreshRate);
  emit enabled(this, mSensor->isEnabled());
  if (!hasBeenSetup()) setup();
  mHasExternControllerChanged = false;
  mSendMemoryMappedFile = false;
  return true;
}

void WbLidar::writeAnswer(WbDataStream &stream) {
  if (mImageChanged) {
    mImageChanged =
        false;  // prevent AbstractCamera from copying the whole content of the camera in the memory mapped file
    WbAbstractCamera::writeAnswer(stream);
    mSensor->resetPendingValue();
    if (!mIsActuallyRotating && mSensor->isEnabled())  // in case of rotating lidar, the copy is done during the step
      copyAllLayersToMemoryMappedFile();  // for non-rotating lidar, copy the layers needed in the memory mapped file
    if (mIsRemoteExternController) {
      const int lidarDataSize = actualHorizontalResolution() * actualNumberOfLayers();
      editChunkMetadata(stream, mIsPointCloudEnabled ? size() : sizeof(float) * lidarDataSize);

      // copy image to stream
      stream << (short unsigned int)tag();
      stream << (unsigned char)C_ABSTRACT_CAMERA_SERIAL_IMAGE;
      int streamLength = stream.length();
      stream.resize(lidarDataSize * sizeof(float) + streamLength);
      memcpy(stream.data() + streamLength, mTcpImage, lidarDataSize * sizeof(float));
      if (mIsPointCloudEnabled) {
        streamLength = stream.length();
        stream.resize(lidarDataSize * sizeof(WbLidarPoint) + streamLength);
        memcpy(stream.data() + streamLength, mTcpCloudPoints, lidarDataSize * sizeof(WbLidarPoint));
      }

      // prepare next chunk
      stream.mSizePtr = stream.length();
      stream << (int)0;
      stream << (unsigned char)0;
    }
  } else
    WbAbstractCamera::writeAnswer(stream);
}

void WbLidar::handleMessage(QDataStream &stream) {
  unsigned char command;
  stream >> command;
  if (command == C_SET_SAMPLING_PERIOD) {
    stream >> mRefreshRate;
    if (mIsActuallyRotating) mRefreshRate = WbWorld::instance()->basicTimeStep();

    mSensor->setRefreshRate(mRefreshRate);

    emit enabled(this, mSensor->isEnabled());

    if (!hasBeenSetup()) {
      setup();
      mSendMemoryMappedFile = true;
    } else if (mHasExternControllerChanged) {
      mSendMemoryMappedFile = true;
      mHasExternControllerChanged = false;
    }

    return;
  } else if (command == C_LIDAR_ENABLE_POINT_CLOUD) {
    mIsPointCloudEnabled = true;
    mTcpCloudPoints =
        mIsRemoteExternController ? new WbLidarPoint[actualHorizontalResolution() * actualNumberOfLayers()] : NULL;
    return;
  } else if (command == C_LIDAR_DISABLE_POINT_CLOUD) {
    mIsPointCloudEnabled = false;
    if (mIsRemoteExternController) {
      delete[] mTcpCloudPoints;
      mTcpCloudPoints = NULL;
    }
    hidePointCloud();
    return;
  } else if (command == C_LIDAR_SET_FREQUENCY) {
    double frequency;
    stream >> frequency;
    mDefaultFrequency->setValue(frequency);
    return;
  } else if (WbAbstractCamera::handleCommand(stream, command))
    return;

  assert(0);
}

static inline uint64_t splitmix64Next(uint64_t &state) {
  uint64_t z = (state += 0x9E3779B97F4A7C15ULL);
  z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
  z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
  return z ^ (z >> 31);
}

static inline uint64_t rotl64(uint64_t x, int k) {
  return (x << k) | (x >> (64 - k));
}

void WbLidar::applyCpuRangeNoise(float *data, int count) {
  const float sigma = static_cast<float>(mNoise->value());
  if (sigma <= 0.0f) return;

  if (!mNoiseRngSeeded) {
    uint64_t seed = (static_cast<uint64_t>(WbRandom::nextUInt()) << 32) | static_cast<uint64_t>(WbRandom::nextUInt());
    if (seed == 0) seed = 0xD1B54A32D192ED03ULL;
    for (int i = 0; i < 4; ++i)
      mNoiseRngState[i] = splitmix64Next(seed);
    mNoiseRngSeeded = true;
  }

  uint64_t s0 = mNoiseRngState[0];
  uint64_t s1 = mNoiseRngState[1];
  uint64_t s2 = mNoiseRngState[2];
  uint64_t s3 = mNoiseRngState[3];
  const float minR = static_cast<float>(minRange());
  const float maxR = static_cast<float>(maxRange());
  const float res = static_cast<float>(mResolution->value());
  const bool quantize = (res > 0.0f);
  const float invRes = quantize ? (1.0f / res) : 0.0f;

  auto next24 = [&]() -> uint32_t {
    const uint64_t r = s0 + s3;
    const uint64_t t = s1 << 17;
    s2 ^= s0;
    s3 ^= s1;
    s1 ^= s2;
    s0 ^= s3;
    s2 ^= t;
    s3 = rotl64(s3, 45);
    return static_cast<uint32_t>(r >> 40);
  };

  bool hasSpare = false;
  float spare = 0.0f;

  for (int i = 0; i < count; ++i) {
    const float d = data[i];
    if (!(d >= minR && d < maxR)) continue;
    float g;
    if (hasSpare) {
      g = spare;
      hasSpare = false;
    } else {
      float u1, u2, s;
      do {
        u1 = static_cast<float>(next24()) * (2.0f / 16777216.0f) - 1.0f;
        u2 = static_cast<float>(next24()) * (2.0f / 16777216.0f) - 1.0f;
        s = u1 * u1 + u2 * u2;
      } while (s >= 1.0f || s <= 1e-30f);
      const float fac = sigma * std::sqrt(-2.0f * std::log(s) / s);
      g = u1 * fac;
      spare = u2 * fac;
      hasSpare = true;
    }
    float nd = d + g;
    if (nd < minR || nd >= maxR) {
      data[i] = INFINITY;
      continue;
    }
    if (quantize) {
      nd = std::floor(nd * invRes + 0.5f) * res;
      if (nd < minR || nd >= maxR) nd = INFINITY;
    }
    data[i] = nd;
  }

  mNoiseRngState[0] = s0;
  mNoiseRngState[1] = s1;
  mNoiseRngState[2] = s2;
  mNoiseRngState[3] = s3;
}

void WbLidar::ensureRayTable() {
  const int resolution = actualHorizontalResolution();
  const int numberOfLayers = actualNumberOfLayers();
  const double vFov = verticalFieldOfView();
  const double hFov = actualFieldOfView();
  if (mRayTableResolution == resolution && mRayTableLayers == numberOfLayers && mRayTableVFov == vFov &&
      mRayTableHFov == hFov && mRayTableTilt == mCurrentTiltAngle && mRayTableRotating == mIsActuallyRotating &&
      static_cast<int>(mRayDirX.size()) == resolution * numberOfLayers)
    return;

  mRayTableResolution = resolution;
  mRayTableLayers = numberOfLayers;
  mRayTableVFov = vFov;
  mRayTableHFov = hFov;
  mRayTableTilt = mCurrentTiltAngle;
  mRayTableRotating = mIsActuallyRotating;

  const size_t total = static_cast<size_t>(resolution) * static_cast<size_t>(numberOfLayers);
  mRayDirX.resize(total);
  mRayDirY.resize(total);
  mRayDirZ.resize(total);

  const double dphi = (numberOfLayers > 1) ? (-vFov / (numberOfLayers - 1)) : 0.0;
  const double phi0 = (numberOfLayers > 1) ? (vFov * 0.5) : 0.0;
  const double w = width();
  const double dtheta = mIsActuallyRotating ? (-2.0 * M_PI / static_cast<double>(resolution)) : (-hFov / w);
  const double thetaBase = mIsActuallyRotating ? (-M_PI) : (hFov * 0.5 + dtheta * 0.5);

  std::vector<double> cosTheta(resolution);
  std::vector<double> sinTheta(resolution);
  for (int x = 0; x < resolution; ++x) {
    const double theta = thetaBase + x * dtheta;
    cosTheta[x] = std::cos(theta);
    sinTheta[x] = std::sin(theta);
  }

  const bool hasTilt = (mCurrentTiltAngle != 0.0);
  const double cosTilt = hasTilt ? std::cos(mCurrentTiltAngle) : 1.0;
  const double sinTilt = hasTilt ? std::sin(mCurrentTiltAngle) : 0.0;

  for (int i = 0; i < numberOfLayers; ++i) {
    const double phi = phi0 + i * dphi;
    const double cosPhi = std::cos(phi);
    const double sinPhi = std::sin(phi);
    const size_t row = static_cast<size_t>(i) * static_cast<size_t>(resolution);
    if (!hasTilt) {
      const float sz = static_cast<float>(sinPhi);
      for (int x = 0; x < resolution; ++x) {
        mRayDirX[row + x] = static_cast<float>(cosTheta[x] * cosPhi);
        mRayDirY[row + x] = static_cast<float>(sinTheta[x] * cosPhi);
        mRayDirZ[row + x] = sz;
      }
    } else {
      // Match GPU cubemap Y-axis pitch rotation: R_y(tilt) * (rx, ry, rz).
      for (int x = 0; x < resolution; ++x) {
        const double rx = cosTheta[x] * cosPhi;
        const double ry = sinTheta[x] * cosPhi;
        const double rz = sinPhi;
        mRayDirX[row + x] = static_cast<float>(rx * cosTilt + rz * sinTilt);
        mRayDirY[row + x] = static_cast<float>(ry);
        mRayDirZ[row + x] = static_cast<float>(-rx * sinTilt + rz * cosTilt);
      }
    }
  }
}

void WbLidar::computeValue() {
  if (!useCpuRaycaster()) {
    WbAbstractCamera::computeValue();
    return;
  }
  if (!hasBeenSetup() || !mImageMemoryMappedFile) return;
  if (!WbAbstractCamera::needToRender()) return;

  WbIronlarkProf &prof = WbIronlarkProf::instance();
  const uint64_t t0 = prof.enabled ? WbIronlarkProf::now_ns() : 0;

  WbViewpoint *viewpoint = WbWorld::instance()->viewpoint();
  viewpoint->enableNodeVisibility(true);

  const int invisibleNodesCount = mInvisibleNodes.size();
  for (int i = 0; i < invisibleNodesCount; ++i)
    wr_node_set_visible(WR_NODE(mInvisibleNodes.at(i)->wrenNode()), false);

  if (mIsRemoteExternController) {
    if (!mTcpImage) mTcpImage = new float[actualHorizontalResolution() * actualNumberOfLayers()];
  } else if (mTcpImage) {
    delete[] mTcpImage;
    mTcpImage = NULL;
  }

  ensureRayTable();
  float *data = mIsRemoteExternController ? mTcpImage : lidarImage();
  const int count = actualHorizontalResolution() * actualNumberOfLayers();
  // When noise > 0, defer quantization until after applyCpuRangeNoise() (matching GPU order).
  const float rayRes = (mNoise->value() > 0.0) ? -1.0f : static_cast<float>(mResolution->value());
  wr_scene_raycast_depth(wr_scene_get_instance(), wrenNode(), WbWrenRenderingContext::VM_WEBOTS_RANGE_CAMERA,
                         mRayDirX.data(), mRayDirY.data(), mRayDirZ.data(), count, static_cast<float>(nearValue()),
                         static_cast<float>(minRange()), static_cast<float>(maxRange()), rayRes, data);
  if (mNoise->value() > 0.0) applyCpuRangeNoise(data, count);

  for (int i = 0; i < invisibleNodesCount; ++i)
    wr_node_set_visible(WR_NODE(mInvisibleNodes.at(i)->wrenNode()), true);

  if (prof.enabled) {
    prof.lidar_render_ns += (WbIronlarkProf::now_ns() - t0);
    prof.lidar_renders++;
  }
}

void WbLidar::copyAllLayersToMemoryMappedFile() {
  if (!hasBeenSetup() || !mImageMemoryMappedFile) return;

  if (mIsRemoteExternController) {
    if (!mTcpImage) mTcpImage = new float[actualHorizontalResolution() * actualNumberOfLayers()];
  } else if (mTcpImage) {
    delete[] mTcpImage;
    mTcpImage = NULL;
  }

  float *data = mIsRemoteExternController ? mTcpImage : lidarImage();
  const int resolution = actualHorizontalResolution();
  const int layers = actualNumberOfLayers();
  const int w = width();
  int minWidth = 0;
  int maxWidth = w;
  int widthOffset = 0;

  WbIronlarkProf &prof = WbIronlarkProf::instance();
  const bool needGpuCopy = !useCpuRaycaster() && mWrenCamera;
  if (needGpuCopy) {
    const uint64_t tCopy0 = prof.enabled ? WbIronlarkProf::now_ns() : 0;
    mWrenCamera->enableCopying(true);

    if (!mIsActuallyRotating && height() == layers && w == resolution) {
      // Fast zero-copy path: GPU output matches exact (resolution x layers) layout.
      mWrenCamera->copyContentsToMemory(data);
      if (!isPlanarProjection() && mNoise->value() > 0.0) applyCpuRangeNoise(data, resolution * layers);
      if (prof.enabled) prof.lidar_copy_ns += (WbIronlarkProf::now_ns() - tCopy0);
    } else {
      if (!mTemporaryImage) mTemporaryImage = new float[resolution * height()];
      mWrenCamera->copyContentsToMemory(mTemporaryImage);
      if (!isPlanarProjection() && mNoise->value() > 0.0) applyCpuRangeNoise(mTemporaryImage, w * height());
      if (prof.enabled) prof.lidar_copy_ns += (WbIronlarkProf::now_ns() - tCopy0);

      const double skip = (height() != layers && layers != 1) ? ((double)(height() - 1) / (double)(layers - 1)) : 1.0;

      // if rotating compute which part of the image should be updated
      if (mIsActuallyRotating) {
        const double ratio = std::min(1.0, fabs(mCurrentRotatingAngle - mPreviousRotatingAngle) / actualFieldOfView());
        minWidth = ((double)w / 2.0) * (1.0 - ratio);
        maxWidth = ((double)w / 2.0) * (1.0 + ratio);

        double tmpAngle = (fabs((mPreviousRotatingAngle - M_PI) / (2.0 * M_PI)) -
                           floor(fabs((mPreviousRotatingAngle - M_PI) / (2.0 * M_PI)))) *
                          (2.0 * M_PI);
        if (tmpAngle < 0) tmpAngle += 2.0 * M_PI;
        widthOffset = resolution * (tmpAngle / (2.0 * M_PI)) - w / 2;
      }

      for (int i = 0; i < layers; ++i) {
        const float *src = mTemporaryImage + w * (int)(i * skip);
        if ((maxWidth + widthOffset) <= resolution && (minWidth + widthOffset) >= 0) {
          memcpy(data + i * resolution + minWidth + widthOffset, src + minWidth, sizeof(float) * (maxWidth - minWidth));
        } else if ((maxWidth + widthOffset) > resolution) {
          memcpy(data + i * resolution + minWidth + widthOffset, src + minWidth,
                 sizeof(float) * (resolution - minWidth - widthOffset));
          memcpy(data + i * resolution, src + resolution - widthOffset,
                 sizeof(float) * (maxWidth + widthOffset - resolution));
        } else {
          memcpy(data + (i + 1) * resolution + minWidth + widthOffset, src + minWidth,
                 sizeof(float) * abs(minWidth + widthOffset));
          memcpy(data + i * resolution, src - widthOffset, sizeof(float) * abs(maxWidth + widthOffset));
        }
      }
    }
  }

  if (!mIsPointCloudEnabled) return;
  if (WbWorld::instance()->perspective()->isGlobalOptionalRenderingEnabled("LidarPointClouds")) displayPointCloud();
  const uint64_t tPc0 = prof.enabled ? WbIronlarkProf::now_ns() : 0;
  if ((maxWidth + widthOffset) <= resolution && (minWidth + widthOffset) >= 0) {
    updatePointCloud(minWidth + widthOffset, widthOffset + maxWidth);
  } else if ((maxWidth + widthOffset) > resolution) {
    updatePointCloud(minWidth + widthOffset, resolution);
    updatePointCloud(0, maxWidth + widthOffset - resolution);
  } else {
    updatePointCloud(resolution + minWidth + widthOffset, resolution);
    updatePointCloud(0, maxWidth + widthOffset);
  }
  if (prof.enabled) prof.lidar_pc_ns += (WbIronlarkProf::now_ns() - tPc0);
}

void WbLidar::updatePointCloud(int minWidth, int maxWidth) {
  ensureRayTable();
  WbLidarPoint *lidarPoints = pointArray();
  const float *image = mIsRemoteExternController ? mTcpImage : lidarImage();
  const int resolution = actualHorizontalResolution();
  const int numberOfLayers = actualNumberOfLayers();
  const double w = width();

  const double dt = -((double)mRefreshRate / 1000.0) / w;
  const double t0 = WbSimulationState::instance()->time() / 1000.0 + minWidth * dt;

  const float *const rxAll = mRayDirX.data();
  const float *const ryAll = mRayDirY.data();
  const float *const rzAll = mRayDirZ.data();
  const float t0F = static_cast<float>(t0);
  const float dtF = static_cast<float>(dt);

  for (int i = 0; i < numberOfLayers; ++i) {
    const int rowBase = resolution * i;
    const float *const rx = rxAll + rowBase;
    const float *const ry = ryAll + rowBase;
    const float *const rz = rzAll + rowBase;
    const float *const rng = image + rowBase;
    WbLidarPoint *const pts = lidarPoints + rowBase;
    for (int x = minWidth; x < maxWidth; ++x) {
      const float r = rng[x];
      pts[x].x = r * rx[x];
      pts[x].y = r * ry[x];
      pts[x].z = r * rz[x];
      pts[x].layer_id = i;
      pts[x].time = t0F + static_cast<float>(x - minWidth) * dtF;
    }
  }
}

float *WbLidar::lidarImage() const {
  return reinterpret_cast<float *>(image());
}

void WbLidar::createWrenCamera() {
  mActualNumberOfLayers = mNumberOfLayers->value();
  mActualHorizontalResolution = mHorizontalResolution->value();
  mActualVerticalFieldOfView = mVerticalFieldOfView->value();
  mActualFieldOfView = mFieldOfView->value();
  mIsActuallyRotating = mType->value().startsWith('r', Qt::CaseInsensitive);

  if (useCpuRaycaster()) {
    if (mWrenCamera) {
      disconnect(mWrenCamera, &WbWrenCamera::cameraInitialized, this, &WbLidar::applyCameraSettingsToWren);
      disconnect(mWrenCamera, &WbWrenCamera::cameraInitialized, this, &WbLidar::updateOrientation);
      delete mWrenCamera;
      mWrenCamera = NULL;
    }
    mCurrentTiltAngle = mTiltAngle->value();
    return;
  }

  WbAbstractCamera::createWrenCamera();
  applyCameraSettings();
  applyMaxRangeToWren();
  applyResolutionToWren();
  applyTiltAngleToWren();
  updateOrientation();
  connect(mWrenCamera, &WbWrenCamera::cameraInitialized, this, &WbLidar::updateOrientation);
}

void WbLidar::updateOrientation() {
  if (hasBeenSetup() && mWrenCamera) {
    // FLU axis orientation
    mWrenCamera->rotateRoll(M_PI_2);
    mWrenCamera->rotateYaw(-M_PI_2);
  }
}

void WbLidar::deleteWren() {
  if (areWrenObjectsInitialized()) {
    wr_node_delete(WR_NODE(mFrustumRenderable));
    wr_material_delete(mFrustumMaterial);
    wr_static_mesh_delete(mFrustumMesh);

    mFrustumRenderable = NULL;
    mFrustumMaterial = NULL;
    mFrustumMesh = NULL;

    wr_node_delete(WR_NODE(mLidarRaysRenderable));
    wr_node_delete(WR_NODE(mLidarPointsRenderable));
    wr_material_delete(mLidarRaysMaterial);
    wr_material_delete(mLidarPointsMaterial);
    wr_dynamic_mesh_delete(mLidarPointsMesh);
    wr_dynamic_mesh_delete(mLidarRaysMesh);

    mLidarPointsRenderable = NULL;
    mLidarPointsMesh = NULL;
    mLidarPointsMaterial = NULL;

    mLidarRaysRenderable = NULL;
    mLidarRaysMesh = NULL;
    mLidarRaysMaterial = NULL;
  }
}

void WbLidar::displayPointCloud() {
  if (hasBeenSetup() && mImageMemoryMappedFile) {
    const float layersNumber = actualNumberOfLayers();
    const int resolution = actualHorizontalResolution();
    const bool showRays = layersNumber * resolution < POINT_CLOUD_RAY_REPRESENTATION_THRESHOLD;

    wr_node_set_visible(WR_NODE(mLidarPointsRenderable), true);
    wr_node_set_visible(WR_NODE(mLidarRaysRenderable), showRays);

    wr_dynamic_mesh_clear(mLidarRaysMesh);
    wr_dynamic_mesh_clear(mLidarPointsMesh);

    const float origin[3] = {0.0f, 0.0f, 0.0f};
    float color[3] = {0.0f, 0.0f, 1.0f};
    unsigned int pointsIndex = 0;
    unsigned int raysIndex = 0;
    for (int k = 0; k < layersNumber; ++k) {
      if (layersNumber > 1) {  // to avoid division by zero
        color[0] = k / (layersNumber - 1.0f);
        color[2] = 1.0f - color[0];
      }
      for (int l = 0; l < resolution; ++l) {
        const float *vertex_x = &pointArray()[k * resolution + l].x;
        const float *vertex_y = &pointArray()[k * resolution + l].y;
        const float *vertex_z = &pointArray()[k * resolution + l].z;

        if (isinf(*vertex_x) || isinf(*vertex_y) || isinf(*vertex_z)) continue;

        wr_dynamic_mesh_add_vertex(mLidarPointsMesh, vertex_x);
        wr_dynamic_mesh_add_color(mLidarPointsMesh, color);
        wr_dynamic_mesh_add_index(mLidarPointsMesh, pointsIndex++);
        // Ray
        if (showRays) {
          wr_dynamic_mesh_add_vertex(mLidarRaysMesh, origin);
          wr_dynamic_mesh_add_color(mLidarRaysMesh, color);
          wr_dynamic_mesh_add_index(mLidarRaysMesh, raysIndex++);

          wr_dynamic_mesh_add_vertex(mLidarRaysMesh, vertex_x);
          wr_dynamic_mesh_add_color(mLidarRaysMesh, color);
          wr_dynamic_mesh_add_index(mLidarRaysMesh, raysIndex++);
        }
      }
    }
  }
}

void WbLidar::hidePointCloud() {
  if (hasBeenSetup()) {
    wr_node_set_visible(WR_NODE(mLidarPointsRenderable), false);
    wr_node_set_visible(WR_NODE(mLidarRaysRenderable), false);
  }
}

static void pushVertex(float *vertices, unsigned int index, double x, double y, double z) {
  vertices[3 * index] = static_cast<float>(x);
  vertices[3 * index + 1] = static_cast<float>(y);
  vertices[3 * index + 2] = static_cast<float>(z);
}

// (Re)creates the cyan or gray (lidar disabled) ray if needed
void WbLidar::applyFrustumToWren() {
  wr_node_set_visible(WR_NODE(mFrustumRenderable), false);
  wr_static_mesh_delete(mFrustumMesh);
  mFrustumMesh = NULL;

  if (!WbWrenRenderingContext::instance()->isOptionalRenderingEnabled(WbWrenRenderingContext::VF_LIDAR_RAYS_PATHS))
    return;

  WbRgb frustumColorRgb;
  if (mSensor->isEnabled() && mSensor->isFirstValueReady())
    frustumColorRgb = enabledCameraFrustrumColor();
  else
    frustumColorRgb = disabledCameraFrustrumColor();

  const float frustumColor[3] = {static_cast<float>(frustumColorRgb.red()), static_cast<float>(frustumColorRgb.green()),
                                 static_cast<float>(frustumColorRgb.blue())};
  wr_phong_material_set_color(mFrustumMaterial, frustumColor);

  int i = 0;
  const double n = minRange();
  const double f = maxRange();
  const double fovV = verticalFieldOfView();
  double fovH = fieldOfView();
  if (mIsActuallyRotating) fovH = 2 * M_PI;

  const int intermediatePointsNumber = floor(fovH / 0.2);
  const int vertexCount = 4 * actualNumberOfLayers() * (intermediatePointsNumber + 3);
  float vertices[3 * vertexCount];

  for (int layer = 0; layer < actualNumberOfLayers(); ++layer) {
    double vAngle = 0;
    if (actualNumberOfLayers() > 1)
      vAngle = fovV / 2.0 - ((int)layer / ((int)actualNumberOfLayers() - 1.0)) * fovV + mTiltAngle->value();
    const double cosV = cos(vAngle);
    const double sinV = sin(vAngle);
    pushVertex(vertices, i++, 0, 0, 0);
    // min range
    for (int j = 0; j < intermediatePointsNumber + 2; ++j) {
      const double tmpHAngle = fovH / 2.0 - fovH * j / (intermediatePointsNumber + 1);
      const double x = n * cos(tmpHAngle) * cosV;
      const double y = n * sin(tmpHAngle) * cosV;
      const double z = n * sinV;
      pushVertex(vertices, i++, x, y, z);
      pushVertex(vertices, i++, x, y, z);
    }

    pushVertex(vertices, i++, 0, 0, 0);
    pushVertex(vertices, i++, 0, 0, 0);

    // max range
    for (int j = 0; j < intermediatePointsNumber + 2; ++j) {
      const double tmpHAngle = fovH / 2.0 - fovH * j / (intermediatePointsNumber + 1);
      const double x = f * cos(tmpHAngle) * cosV;
      const double y = f * sin(tmpHAngle) * cosV;
      const double z = f * sinV;
      pushVertex(vertices, i++, x, y, z);
      pushVertex(vertices, i++, x, y, z);
    }
    pushVertex(vertices, i++, 0, 0, 0);
  }

  mFrustumMesh = wr_static_mesh_line_set_new(vertexCount, vertices, NULL);
  wr_renderable_set_mesh(mFrustumRenderable, WR_MESH(mFrustumMesh));
  wr_node_set_visible(WR_NODE(mFrustumRenderable), true);
}

int WbLidar::height() const {
  if (actualNumberOfLayers() == 1) return 1;
  if (!isPlanarProjection()) return actualNumberOfLayers();
  // Planar projection derives vertical FOV from width/height aspect ratio.
  return ceil((actualVerticalFieldOfView() + actualFieldOfView() / width()) * (width() / actualFieldOfView()));
}

int WbLidar::width() const {
  if (mIsActuallyRotating) return ceil(actualHorizontalResolution() * (actualFieldOfView() / (2.0 * M_PI)));
  return actualHorizontalResolution();
}

WbSolid *WbLidar::solidEndPoint() const {
  WbSolid *solid = dynamic_cast<WbSolid *>(mRotatingHead->value());
  if (solid) return solid;
  return NULL;
}

int WbLidar::actualNumberOfLayers() const {
  if (hasBeenSetup()) return mActualNumberOfLayers;
  return mNumberOfLayers->value();
}

int WbLidar::actualHorizontalResolution() const {
  if (hasBeenSetup()) return mActualHorizontalResolution;
  return mHorizontalResolution->value();
}

double WbLidar::actualVerticalFieldOfView() const {
  if (hasBeenSetup()) return mActualVerticalFieldOfView;
  return mVerticalFieldOfView->value();
}

double WbLidar::actualFieldOfView() const {
  if (hasBeenSetup()) return mActualFieldOfView;
  return mFieldOfView->value();
}

/////////////////////
//  Update methods //
/////////////////////

void WbLidar::updateNear() {
  if (WbFieldChecker::resetDoubleIfNonPositive(this, mNear, 0.01)) return;

  if (mNear->value() > mMinRange->value()) {
    parsingWarn(tr("'near' is greater than to 'minRange'. Setting 'near' to %1.").arg(mMinRange->value()));
    mNear->setValue(mMinRange->value());
    return;
  }

  if (hasBeenSetup()) applyNearToWren();
}

void WbLidar::updateMinRange() {
  if (WbFieldChecker::resetDoubleIfNonPositive(this, mMinRange, 0.01)) return;

  if (mMinRange->value() < mNear->value()) {
    parsingWarn(tr("'minRange' is less than 'near'. Setting 'minRange' to %1.").arg(mNear->value()));
    mMinRange->setValue(mNear->value());
    return;
  }

  if (mMinRange->value() >= mMaxRange->value()) {
    parsingWarn(
        tr("'minRange' is greater or equal to 'maxRange'. Setting 'maxRange' to %1.").arg(mMinRange->value() + 1.0));
    mMaxRange->setValue(mMinRange->value() + 1.0);
    return;
  }

  mNeedToConfigure = true;

  if (areWrenObjectsInitialized()) applyFrustumToWren();
}

void WbLidar::updateMaxRange() {
  if (mMaxRange->value() <= mMinRange->value()) {
    double newMaxRange = mMinRange->value() + 1.0;
    parsingWarn(tr("'maxRange' is less or equal to 'minRange'. Setting 'maxRange' to %1.").arg(newMaxRange));
    mMaxRange->setValue(newMaxRange);
    return;
  }

  mNeedToConfigure = true;

  if (hasBeenSetup()) applyMaxRangeToWren();

  if (areWrenObjectsInitialized()) applyFrustumToWren();
}

void WbLidar::updateFieldOfView() {
  WbAbstractCamera::updateFieldOfView();

  // warn in case of width modification after the setup
  if (hasBeenSetup())
    warn(
        tr("'fieldOfView' has been modified. This modification will be taken into account after saving and reloading "
           "the world."));
}

void WbLidar::updateResolution() {
  if (WbFieldChecker::resetDoubleIfNonPositiveAndNotDisabled(this, mResolution, -1.0, -1.0)) return;

  if (hasBeenSetup()) applyResolutionToWren();
}

void WbLidar::updateTiltAngle() {
  if (hasBeenSetup()) applyTiltAngleToWren();

  if (areWrenObjectsInitialized()) applyFrustumToWren();
}

void WbLidar::updateType() {
  if (mType->value().compare("fixed", Qt::CaseInsensitive) != 0 &&
      mType->value().compare("rotating", Qt::CaseInsensitive) != 0) {
    parsingWarn(tr("'type' should either be 'fixed' or 'rotating', reset to 'fixed'"));
    mType->setValue("fixed");
  }
  if (hasBeenSetup())
    warn(
        tr("'type' has been modified. This modification will be taken into account after saving and reloading the "
           "world."));
  else if (areWrenObjectsInitialized())
    applyFrustumToWren();
}

void WbLidar::updateMinFrequency() {
  WbFieldChecker::resetDoubleIfNonPositive(this, mMinFrequency, 0.01);
  if (mMinFrequency->value() > mMaxFrequency->value()) {
    parsingWarn(tr("'minFrequency' should be smaller or equal to 'maxFrequency'."));
    mMinFrequency->setValue(mMaxFrequency->value());
  }
  if (hasBeenSetup()) mNeedToConfigure = true;
}

void WbLidar::updateMaxFrequency() {
  WbFieldChecker::resetDoubleIfNonPositive(this, mMaxFrequency, mMinFrequency->value());
  if (mMaxFrequency->value() < mMinFrequency->value()) {
    parsingWarn(tr("'maxFrequency' should be bigger or equal to 'minFrequency'."));
    mMaxFrequency->setValue(mMinFrequency->value());
  }
  if (hasBeenSetup()) mNeedToConfigure = true;
}

void WbLidar::updateDefaultFrequency() {
  WbFieldChecker::resetDoubleIfNonPositive(this, mDefaultFrequency, mMinFrequency->value());
  if (mDefaultFrequency->value() < mMinFrequency->value()) {
    parsingWarn(tr("'defaultFrequency' should be bigger or equal to 'minFrequency'."));
    mDefaultFrequency->setValue(mMinFrequency->value());
  } else if (mDefaultFrequency->value() > mMaxFrequency->value()) {
    parsingWarn(tr("'defaultFrequency' should be bigger or equal to 'maxFrequency'."));
    mDefaultFrequency->setValue(mMaxFrequency->value());
  }
  if (hasBeenSetup()) mNeedToConfigure = true;
}

void WbLidar::updateHorizontalResolution() {
  WbFieldChecker::resetIntIfNonPositive(this, mHorizontalResolution, 1);

  // make sure we have at least 1 pixel height per layer
  if (height() < actualNumberOfLayers()) {
    int requiredResolution = ceil((actualNumberOfLayers() * actualFieldOfView()) / verticalFieldOfView());
    if (mIsActuallyRotating) {
      requiredResolution *= 2.0 * M_PI / actualFieldOfView();
      parsingWarn(
          tr("Impossible to have a so small 'horizontalResolution' using this 'numberOfLayers' and "
             "'verticalFieldOfView'. "
             "'horizontalResolution' should be bigger or equal to 2.0 * M_PI * numberOfLayers  / verticalFieldOfView. "
             "'horizontalResolution' set to %1.")
              .arg(requiredResolution));
    } else
      parsingWarn(
          tr("Impossible to have a so small 'horizontalResolution' using this 'fieldOfView', 'numberOfLayers' and "
             "'verticalFieldOfView'. 'horizontalResolution' should be bigger or equal to numberOfLayers * fieldOfView "
             "/ "
             "verticalFieldOfView. 'horizontalResolution' set to %1.")
              .arg(requiredResolution));
    mHorizontalResolution->setValue(requiredResolution);
  }

  // warn in case of width modification after the setup
  if (hasBeenSetup())
    warn(
        tr("'horizontalResolution' has been modified. This modification will be taken into account after saving and "
           "reloading "
           "the world."));
}

void WbLidar::updateVerticalFieldOfView() {
  WbFieldChecker::resetDoubleIfNonPositive(this, mVerticalFieldOfView, 0.1);
  WbFieldChecker::resetDoubleIfGreater(this, mVerticalFieldOfView, M_PI, M_PI);

  // make sure we have at least 1 pixel height per layer
  if (height() < actualNumberOfLayers()) {
    double requiredVerticalFieldOfView = (actualNumberOfLayers() * actualFieldOfView()) / width();
    if (mIsActuallyRotating)
      parsingWarn(
          tr("Impossible to have a so small 'verticalFieldOfView' using this 'numberOfLayers' and "
             "'horizontalResolution'. "
             "'verticalFieldOfView' should be bigger or equal to 2.0 * M_PI * numberOfLayers / horizontalResolution. "
             "'verticalFieldOfView' set to %1.")
              .arg(requiredVerticalFieldOfView));
    else
      parsingWarn(
          tr("Impossible to have a so small 'verticalFieldOfView' using this 'fieldOfView', 'numberOfLayers' and "
             "'horizontalResolution'. 'verticalFieldOfView' should be bigger or equal to numberOfLayers * fieldOfView "
             "/ "
             "horizontalResolution. 'verticalFieldOfView' set to %1.")
              .arg(requiredVerticalFieldOfView));
    mVerticalFieldOfView->setValue(requiredVerticalFieldOfView);
  }

  // warn in case of width modification after the setup
  if (hasBeenSetup())
    warn(
        tr("'verticalFieldOfView' has been modified. This modification will be taken into account after saving and "
           "reloading "
           "the world."));
  if (areWrenObjectsInitialized()) applyFrustumToWren();
}

void WbLidar::updateNumberOfLayers() {
  WbFieldChecker::resetIntIfNonPositive(this, mNumberOfLayers, 1);

  // make sure we have at least 1 pixel height per layer
  if (height() < actualNumberOfLayers()) {
    int requiredNumberOfLayers = height();
    if (mIsActuallyRotating)
      parsingWarn(tr("Impossible to have a so big 'numberOfLayers' using this 'verticalFieldOfView' and "
                     "'horizontalResolution'. "
                     "'numberOfLayers' should be smaller or equal to verticalFieldOfView * "
                     "actualHorizontalResolution() / (2.0 * "
                     "M_PI). 'numberOfLayers' set to %1.")
                      .arg(requiredNumberOfLayers));
    else
      parsingWarn(tr("Impossible to have a so big 'numberOfLayers' using this 'fieldOfView', 'verticalFieldOfView' and "
                     "'horizontalResolution'. 'numberOfLayers' should be smaller or equal to verticalFieldOfView * "
                     "horizontalResolution / fieldOfView. 'numberOfLayers' set to %1.")
                      .arg(requiredNumberOfLayers));
    mNumberOfLayers->setValue(requiredNumberOfLayers);
  }

  // warn in case of width modification after the setup
  if (hasBeenSetup())
    warn(
        tr("'numberOfLayers' has been modified. This modification will be taken into account after saving and "
           "reloading the "
           "world."));
  if (areWrenObjectsInitialized()) applyFrustumToWren();
}

void WbLidar::updateRotatingHead() {
  const WbSolid *head = solidEndPoint();
  if (head && isPostFinalizedCalled()) {
    if (head->isPostFinalizedCalled())
      mBoundingSphere->addSubBoundingSphere(head->boundingSphere());
    else
      connect(head, &WbBaseNode::finalizationCompleted, this, &WbLidar::updateBoundingSphere);
  }
}

void WbLidar::updateBoundingSphere(WbBaseNode *subNode) {
  disconnect(subNode, &WbBaseNode::finalizationCompleted, this, &WbLidar::updateBoundingSphere);
  mBoundingSphere->addSubBoundingSphere(subNode->boundingSphere());
}

/////////////////////
//  Apply methods  //
/////////////////////

void WbLidar::applyResolutionToWren() {
  if (mWrenCamera) mWrenCamera->setRangeResolution(mResolution->value());
}

void WbLidar::applyMaxRangeToWren() {
  if (mWrenCamera) mWrenCamera->setMaxRange(mMaxRange->value());
}

void WbLidar::applyCameraSettingsToWren() {
  WbAbstractCamera::applyCameraSettingsToWren();
  applyResolutionToWren();
  applyMaxRangeToWren();
}

int WbLidar::textureGLId() const {
  if (mWrenCamera) return mWrenCamera->textureGLId();
  return WbRenderingDevice::textureGLId();
}

void WbLidar::applyTiltAngleToWren() {
  if (mWrenCamera) mWrenCamera->rotatePitch(mTiltAngle->value() - mCurrentTiltAngle);
  mCurrentTiltAngle = mTiltAngle->value();
}

void WbLidar::createOdeObjects() {
  WbAbstractCamera::createOdeObjects();
  WbSolid *s = solidEndPoint();
  if (s) s->createOdeObjects();
}

void WbLidar::propagateSelection(bool selected) {
  WbAbstractCamera::propagateSelection(selected);
  WbSolid *solid = solidEndPoint();
  if (solid) solid->propagateSelection(selected);
}

void WbLidar::setMatrixNeedUpdate() {
  WbAbstractCamera::setMatrixNeedUpdate();
  WbSolid *s = solidEndPoint();
  if (s) s->setMatrixNeedUpdate();
}

//////////
// WREN //
//////////

void WbLidar::updateCollisionMaterial(bool triggerChange, bool onSelection) {
  WbAbstractCamera::updateCollisionMaterial(triggerChange, onSelection);
  WbSolid *s = solidEndPoint();
  if (s) s->updateCollisionMaterial(triggerChange, onSelection);
}

void WbLidar::setSleepMaterial() {
  WbAbstractCamera::setSleepMaterial();
  WbSolid *s = solidEndPoint();
  if (s) s->setSleepMaterial();
}

void WbLidar::setScaleNeedUpdate() {
  WbAbstractCamera::setScaleNeedUpdate();
  WbSolid *s = solidEndPoint();
  if (s) s->setScaleNeedUpdate();
}

void WbLidar::attachResizeManipulator() {
  WbAbstractCamera::attachResizeManipulator();
  WbSolid *s = solidEndPoint();
  if (s) s->attachResizeManipulator();
}

void WbLidar::detachResizeManipulator() const {
  WbAbstractCamera::detachResizeManipulator();
  const WbSolid *s = solidEndPoint();
  if (s) s->detachResizeManipulator();
}

void WbLidar::createWrenObjects() {
  // Required to draw lidar points
  wr_config_enable_point_size(true);

  // Lidar frustum
  mFrustumMaterial = wr_phong_material_new();
  wr_material_set_default_program(mFrustumMaterial, WbWrenShaders::lineSetShader());

  mFrustumRenderable = wr_renderable_new();
  wr_renderable_set_cast_shadows(mFrustumRenderable, false);
  wr_renderable_set_receive_shadows(mFrustumRenderable, false);
  wr_renderable_set_visibility_flags(mFrustumRenderable, WbWrenRenderingContext::VF_LIDAR_RAYS_PATHS);
  wr_renderable_set_material(mFrustumRenderable, mFrustumMaterial, NULL);
  wr_renderable_set_drawing_mode(mFrustumRenderable, WR_RENDERABLE_DRAWING_MODE_LINES);
  wr_node_set_visible(WR_NODE(mFrustumRenderable), false);

  // Lidar point cloud
  mLidarPointsMaterial = wr_phong_material_new();
  wr_phong_material_set_color_per_vertex(mLidarPointsMaterial, true);
  wr_material_set_default_program(mLidarPointsMaterial, WbWrenShaders::pointSetShader());
  wr_phong_material_set_transparency(mLidarPointsMaterial, 0.3f);

  mLidarRaysMaterial = wr_phong_material_new();
  wr_phong_material_set_color_per_vertex(mLidarRaysMaterial, true);
  wr_material_set_default_program(mLidarRaysMaterial, WbWrenShaders::lineSetShader());
  wr_phong_material_set_transparency(mLidarRaysMaterial, 0.7f);

  mLidarPointsMesh = wr_dynamic_mesh_new(false, false, true);
  mLidarRaysMesh = wr_dynamic_mesh_new(false, false, true);

  mLidarPointsRenderable = wr_renderable_new();
  wr_renderable_set_cast_shadows(mLidarPointsRenderable, false);
  wr_renderable_set_receive_shadows(mLidarPointsRenderable, false);
  wr_renderable_set_visibility_flags(mLidarPointsRenderable, WbWrenRenderingContext::VF_LIDAR_POINT_CLOUD);
  wr_renderable_set_material(mLidarPointsRenderable, mLidarPointsMaterial, NULL);
  wr_renderable_set_drawing_mode(mLidarPointsRenderable, WR_RENDERABLE_DRAWING_MODE_POINTS);
  wr_renderable_set_mesh(mLidarPointsRenderable, WR_MESH(mLidarPointsMesh));
  wr_renderable_set_drawing_order(mLidarPointsRenderable, WR_RENDERABLE_DRAWING_ORDER_AFTER_1);
  wr_renderable_set_point_size(mLidarPointsRenderable, 3.0f);

  mLidarRaysRenderable = wr_renderable_new();
  wr_renderable_set_cast_shadows(mLidarRaysRenderable, false);
  wr_renderable_set_receive_shadows(mLidarRaysRenderable, false);
  wr_renderable_set_visibility_flags(mLidarRaysRenderable, WbWrenRenderingContext::VF_LIDAR_POINT_CLOUD);
  wr_renderable_set_material(mLidarRaysRenderable, mLidarRaysMaterial, NULL);
  wr_renderable_set_drawing_mode(mLidarRaysRenderable, WR_RENDERABLE_DRAWING_MODE_LINES);
  wr_renderable_set_mesh(mLidarRaysRenderable, WR_MESH(mLidarRaysMesh));
  wr_renderable_set_drawing_order(mLidarRaysRenderable, WR_RENDERABLE_DRAWING_ORDER_AFTER_0);

  WbAbstractCamera::createWrenObjects();

  wr_transform_attach_child(wrenNode(), WR_NODE(mFrustumRenderable));
  wr_transform_attach_child(wrenNode(), WR_NODE(mLidarRaysRenderable));
  wr_transform_attach_child(wrenNode(), WR_NODE(mLidarPointsRenderable));

  WbSolid *const s = solidEndPoint();
  if (s) s->createWrenObjects();
}
