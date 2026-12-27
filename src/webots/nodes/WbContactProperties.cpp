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

#include "WbContactProperties.hpp"

#include "WbFieldChecker.hpp"
#include "WbWorld.hpp"

void WbContactProperties::init() {
  mMaterial1 = findSFString("material1");
  mMaterial2 = findSFString("material2");
  mCoulombFriction = findMFDouble("coulombFriction");
  mFrictionRotation = findSFVector2("frictionRotation");
  mRollingFriction = findSFVector3("rollingFriction");
  mBounce = findSFDouble("bounce");
  mBounceVelocity = findSFDouble("bounceVelocity");
  mForceDependentSlip = findMFDouble("forceDependentSlip");
  mSoftErp = findSFDouble("softERP");
  mSoftCfm = findSFDouble("softCFM");
  mBumpSound = findSFString("bumpSound");
  mRollSound = findSFString("rollSound");
  mSlideSound = findSFString("slideSound");
  mMaxContactJoints = findSFInt("maxContactJoints");
}

WbContactProperties::WbContactProperties(WbTokenizer *tokenizer) : WbBaseNode("ContactProperties", tokenizer) {
  init();
}

WbContactProperties::WbContactProperties(const WbContactProperties &other) : WbBaseNode(other) {
  init();
}

WbContactProperties::WbContactProperties(const WbNode &other) : WbBaseNode(other) {
  init();
}

WbContactProperties::~WbContactProperties() {
}

void WbContactProperties::downloadAssets() {
}

void WbContactProperties::preFinalize() {
  WbBaseNode::preFinalize();

  updateCoulombFriction();
  updateBounce();
  updateBounceVelocity();
  updateSoftCfm();
  updateSoftErp();
  updateBumpSound();
  updateRollSound();
  updateSlideSound();
  updateMaxContactJoints();
}

void WbContactProperties::postFinalize() {
  WbBaseNode::postFinalize();

  connect(mMaterial1, &WbSFString::changed, this, &WbContactProperties::valuesChanged);
  connect(mMaterial2, &WbSFString::changed, this, &WbContactProperties::valuesChanged);
  connect(mCoulombFriction, &WbSFDouble::changed, this, &WbContactProperties::updateCoulombFriction);
  connect(mFrictionRotation, &WbSFVector2::changed, this, &WbContactProperties::updateFrictionRotation);
  connect(mRollingFriction, &WbSFVector3::changed, this, &WbContactProperties::updateRollingFriction);
  connect(mBounce, &WbSFDouble::changed, this, &WbContactProperties::updateBounce);
  connect(mBounceVelocity, &WbSFDouble::changed, this, &WbContactProperties::updateBounceVelocity);
  connect(mForceDependentSlip, &WbSFDouble::changed, this, &WbContactProperties::updateForceDependentSlip);
  connect(mSoftErp, &WbSFDouble::changed, this, &WbContactProperties::updateSoftErp);
  connect(mSoftCfm, &WbSFDouble::changed, this, &WbContactProperties::updateSoftCfm);
  connect(mBumpSound, &WbSFString::changed, this, &WbContactProperties::updateBumpSound);
  connect(mRollSound, &WbSFString::changed, this, &WbContactProperties::updateRollSound);
  connect(mSlideSound, &WbSFString::changed, this, &WbContactProperties::updateSlideSound);
  connect(this, &WbContactProperties::needToEnableBodies, this, &WbContactProperties::enableBodies);
  connect(mMaxContactJoints, &WbSFInt::changed, this, &WbContactProperties::updateMaxContactJoints);
}

void WbContactProperties::updateCoulombFriction() {
  const int nbElements = mCoulombFriction->size();
  if (nbElements < 1 || nbElements > 4) {
    parsingWarn(tr("'coulombFriction' must have between one and four elements"));
    return;
  }

  for (int c = 0; c < nbElements; ++c) {
    const double cf = mCoulombFriction->item(c);
    if (cf != -1.0 && cf < 0.0) {
      parsingWarn(tr("If not set to -1 (infinity), 'coulombFriction' must be non-negative. Field value reset to 1"));
      mCoulombFriction->setItem(c, 1.0);
      return;
    }
  }

  if (areOdeObjectsCreated())
    emit valuesChanged();

  emit needToEnableBodies();
}

void WbContactProperties::updateFrictionRotation() {
  if (areOdeObjectsCreated())
    emit valuesChanged();

  emit needToEnableBodies();
}

void WbContactProperties::updateRollingFriction() {
  const WbVector3 &rf = mRollingFriction->value();
  if ((rf[0] != -1.0 && rf[0] < 0.0) || (rf[1] != -1.0 && rf[1] < 0.0) || (rf[2] != -1.0 && rf[2] < 0.0)) {
    parsingWarn(tr("'rollingFriction' values must be positive or -1.0. Field value reset to 0 0 0."));
    mRollingFriction->setValue(0, 0, 0);
    return;
  }

  if (areOdeObjectsCreated())
    emit valuesChanged();

  emit needToEnableBodies();
}

void WbContactProperties::updateBounce() {
  if (WbFieldChecker::resetDoubleIfNotInRangeWithIncludedBounds(this, mBounce, 0.0, 1.0, 0.5))
    return;

  if (areOdeObjectsCreated())
    emit valuesChanged();

  emit needToEnableBodies();
}

void WbContactProperties::updateBounceVelocity() {
  if (WbFieldChecker::resetDoubleIfNegative(this, mBounceVelocity, 0.01))
    return;

  if (areOdeObjectsCreated())
    emit valuesChanged();

  emit needToEnableBodies();
}

void WbContactProperties::updateForceDependentSlip() {
  const int nbElements = mForceDependentSlip->size();
  if (nbElements < 1 || nbElements > 4) {
    parsingWarn(tr("'forceDependentSlip' must have between one and four elements"));
    return;
  }

  if (areOdeObjectsCreated())
    emit valuesChanged();

  emit needToEnableBodies();
}

void WbContactProperties::updateSoftCfm() {
  if (WbFieldChecker::resetDoubleIfNonPositive(this, mSoftCfm, 0.001))
    return;
  if (areOdeObjectsCreated())
    emit valuesChanged();

  emit needToEnableBodies();
}

void WbContactProperties::updateSoftErp() {
  if (WbFieldChecker::resetDoubleIfNotInRangeWithIncludedBounds(this, mSoftErp, 0.0, 1.0, 0.2))
    return;

  if (areOdeObjectsCreated())
    emit valuesChanged();

  emit needToEnableBodies();
}

void WbContactProperties::updateMaxContactJoints() {
  WbFieldChecker::resetIntIfNonPositive(this, mMaxContactJoints, 10);
}

void WbContactProperties::updateBumpSound() {
}

void WbContactProperties::updateRollSound() {
}

void WbContactProperties::updateSlideSound() {
}

void WbContactProperties::enableBodies() {
  // when a value is changed, we need to re-enable the bodies,
  // otherwise the new value is not applied in WbSimulationCluster::fillSurfaceParameters
  WbWorld::instance()->awake();
}
