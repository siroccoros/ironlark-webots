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

#include "WbController.hpp"

#include "WbAccelerometer.hpp"
#include "WbApplication.hpp"
#include "WbApplicationInfo.hpp"
#include "WbBinaryIncubator.hpp"
#include "WbCamera.hpp"
#include "WbControlledWorld.hpp"
#include "WbDataStream.hpp"
#include "WbDictionary.hpp"
#include "WbField.hpp"
#include "WbFileUtil.hpp"
#include "WbGps.hpp"
#include "WbGroup.hpp"
#include "WbGyro.hpp"
#include "WbInertialUnit.hpp"
#include "WbIniParser.hpp"
#include "WbLanguage.hpp"
#include "WbLanguageTools.hpp"
#include "WbLidar.hpp"
#include "WbLog.hpp"
#include "WbMFDouble.hpp"
#include "WbMFNode.hpp"
#include "WbMotor.hpp"
#include "WbMouse.hpp"
#include "WbMultipleValue.hpp"
#include "WbNode.hpp"
#include "WbPerformanceLog.hpp"
#include "WbPose.hpp"
#include "WbPreferences.hpp"
#include "WbProject.hpp"
#include "WbProtoManager.hpp"
#include "WbProtoModel.hpp"
#include "WbRobot.hpp"
#include "WbSFDouble.hpp"
#include "WbSFInt.hpp"
#include "WbSFNode.hpp"
#include "WbSFRotation.hpp"
#include "WbSFString.hpp"
#include "WbSFVector3.hpp"
#include "WbSimulationState.hpp"
#include "WbSolid.hpp"
#include "WbStandardPaths.hpp"
#include "WbSupervisorUtilities.hpp"
#include "WbSysInfo.hpp"
#include "WbTemplateManager.hpp"
#include "WbVersion.hpp"
#include "WbWorld.hpp"
#include "WbWorldInfo.hpp"

#include <QtCore/QByteArray>
#include <QtCore/QCoreApplication>
#include <QtCore/QDataStream>
#include <QtCore/QDir>
#include <QtCore/QFileInfo>
#include <QtCore/QMetaObject>
#include <QtCore/QProcess>
#include <QtCore/QProcessEnvironment>
#include <QtCore/QUrl>
#include <QtNetwork/QLocalServer>
#include <QtNetwork/QLocalSocket>
#include <QtNetwork/QTcpSocket>

#include <cassert>
#include <cmath>
#include <iostream>
#include "../../controller/c/messages.h"

#ifdef _WIN32
#include <windows.h>
#else
#include <dlfcn.h>
#endif

/*
#include <iomanip>
#include <iostream>

static const int maxNumberOfByteDisplayed = 100;

static void printArray(const QByteArray &buffer, const QString &prefix, int id, bool hex, bool ascii) {
  int bufferSize = buffer.size();
  std::cout << prefix.toUtf8().constData() << " at time " << WbSimulationState::instance()->time();
  std::cout << " (id = " << id << ", size = " << bufferSize << ")" << std::endl;
  int numberOfByteDisplayed = bufferSize < maxNumberOfByteDisplayed ? bufferSize : maxNumberOfByteDisplayed;
  if (hex) {
    std::cout << " (Hex) : \"";
    for (int i = 0; i < numberOfByteDisplayed; i++) {
      std::cout << std::uppercase << std::setfill('0') << std::setw(2) << std::hex;
      std::cout << (int)(buffer[i] & 0xFF);
      std::cout << std::nouppercase << std::setfill(' ') << std::setw(0) << std::dec;
      std::cout << ';';
    }
    if (bufferSize > numberOfByteDisplayed)
      std::cout << "...";
    std::cout << "\"" << std::endl;
  }
  if (ascii) {
    std::cout << " (ASCII) : \"";
    for (int i = 0; i < numberOfByteDisplayed; i++) {
      char c = (int)(buffer[i] & 0xFF);
      if (c >= ' ' && c <= '~')
        std::cout << c;
      else
        std::cout << '?';
    }
    if (bufferSize > numberOfByteDisplayed)
      std::cout << "...";
    std::cout << "\"" << std::endl;
  }
}
*/

namespace {

double inprocGetBasicTimeStep(void *) {
  return WbWorld::instance()->basicTimeStep();
}

double inprocGetTime(void *) {
  return 0.001 * WbSimulationState::instance()->time();
}

const char *inprocGetProjectPath(void *) {
  static thread_local QByteArray cachedPath;
  QString projectPath = WbProject::current()->path();
  if (projectPath.endsWith('/'))
    projectPath.remove(-1, 1);
  cachedPath = projectPath.toUtf8();
  return cachedPath.constData();
}

int inprocShouldStop(void *) {
  return (WbApplication::isQuitRequested() || QCoreApplication::closingDown()) ? 1 : 0;
}

WbDeviceTag inprocGetDevice(void *robotPtr, const char *name) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  if (!robot || !name)
    return 0;
  const QString target = QString::fromUtf8(name);
  const int n = robot->deviceCount();
  for (int i = 0; i < n; ++i) {
    WbDevice *d = robot->device(i);
    if (d && d->deviceName() == target)
      return d->tag();
  }
  return 0;
}

void inprocDeviceEnable(void *robotPtr, WbDeviceTag tag, int samplingPeriodMs) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  if (!robot)
    return;
  WbDevice *d = robot->findDevice(tag);
  if (!d || d->setInprocSamplingPeriod(samplingPeriodMs))
    return;
  QByteArray buf;
  {
    QDataStream out(&buf, QIODevice::WriteOnly);
    out.setByteOrder(QDataStream::LittleEndian);
    out << static_cast<unsigned char>(C_SET_SAMPLING_PERIOD) << static_cast<short>(samplingPeriodMs);
  }
  QDataStream in(buf);
  in.setByteOrder(QDataStream::LittleEndian);
  d->handleMessage(in);
}

const double *inprocAccelGetValues(void *robotPtr, WbDeviceTag tag) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  WbAccelerometer *dev = robot ? dynamic_cast<WbAccelerometer *>(robot->findDevice(tag)) : NULL;
  return dev ? dev->getAcceleration() : NULL;
}

const double *inprocGyroGetValues(void *robotPtr, WbDeviceTag tag) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  WbGyro *dev = robot ? dynamic_cast<WbGyro *>(robot->findDevice(tag)) : NULL;
  return dev ? dev->getAngularVelocity() : NULL;
}

const double *inprocImuGetQuaternion(void *robotPtr, WbDeviceTag tag, double outXyzw[4]) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  WbInertialUnit *dev = robot ? dynamic_cast<WbInertialUnit *>(robot->findDevice(tag)) : NULL;
  if (!dev || !outXyzw)
    return NULL;
  const WbQuaternion &q = dev->quaternion();
  outXyzw[0] = q.x();
  outXyzw[1] = q.y();
  outXyzw[2] = q.z();
  outXyzw[3] = q.w();
  return outXyzw;
}

const double *inprocImuGetRpy(void *robotPtr, WbDeviceTag tag, double outRpy[3]) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  WbInertialUnit *dev = robot ? dynamic_cast<WbInertialUnit *>(robot->findDevice(tag)) : NULL;
  if (!dev || !outRpy)
    return NULL;
  const WbQuaternion &q = dev->quaternion();
  const double qx = q.x(), qy = q.y(), qz = q.z(), qw = q.w();
  if (WbWorld::instance()->worldInfo()->coordinateSystem() == "NUE") {
    outRpy[2] = std::atan2(2.0 * qy * qw - 2.0 * qx * qz, 1.0 - 2.0 * qy * qy - 2.0 * qz * qz);
    outRpy[0] = std::atan2(2.0 * qx * qw - 2.0 * qy * qz, 1.0 - 2.0 * qx * qx - 2.0 * qz * qz);
    double s = 2.0 * qx * qy + 2.0 * qz * qw;
    if (s > 1.0) s = 1.0;
    if (s < -1.0) s = -1.0;
    outRpy[1] = std::asin(s);
  } else {
    const double t0 = 2.0 * (qw * qx + qy * qz);
    const double t1 = 1.0 - 2.0 * (qx * qx + qy * qy);
    const double roll = std::atan2(t0, t1);
    double t2 = 2.0 * (qw * qy - qz * qx);
    if (t2 > 1.0) t2 = 1.0;
    if (t2 < -1.0) t2 = -1.0;
    const double pitch = std::asin(t2);
    const double t3 = 2.0 * (qw * qz + qx * qy);
    const double t4 = 1.0 - 2.0 * (qy * qy + qz * qz);
    const double yaw = std::atan2(t3, t4);
    outRpy[0] = roll;
    outRpy[1] = pitch;
    outRpy[2] = yaw;
  }
  return outRpy;
}

const double *inprocGpsGetValues(void *robotPtr, WbDeviceTag tag) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  WbGps *dev = robot ? dynamic_cast<WbGps *>(robot->findDevice(tag)) : NULL;
  return dev ? dev->measuredPosition().ptr() : NULL;
}

const double *inprocGpsGetSpeedVector(void *robotPtr, WbDeviceTag tag) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  WbGps *dev = robot ? dynamic_cast<WbGps *>(robot->findDevice(tag)) : NULL;
  return dev ? dev->speedVector().ptr() : NULL;
}

void inprocLidarEnablePointCloud(void *robotPtr, WbDeviceTag tag) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  WbLidar *dev = robot ? dynamic_cast<WbLidar *>(robot->findDevice(tag)) : NULL;
  if (dev)
    dev->enableInprocPointCloud();
}

int inprocLidarGetHorizontalResolution(void *robotPtr, WbDeviceTag tag) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  WbLidar *dev = robot ? dynamic_cast<WbLidar *>(robot->findDevice(tag)) : NULL;
  return dev ? dev->actualHorizontalResolution() : 0;
}

int inprocLidarGetNumberOfPoints(void *robotPtr, WbDeviceTag tag) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  WbLidar *dev = robot ? dynamic_cast<WbLidar *>(robot->findDevice(tag)) : NULL;
  return dev ? (dev->actualHorizontalResolution() * dev->actualNumberOfLayers()) : 0;
}

const WbLidarPoint *inprocLidarGetPointCloud(void *robotPtr, WbDeviceTag tag) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  WbLidar *dev = robot ? dynamic_cast<WbLidar *>(robot->findDevice(tag)) : NULL;
  return dev ? dev->inprocPointCloud() : NULL;
}

int inprocCameraGetWidth(void *robotPtr, WbDeviceTag tag) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  WbCamera *dev = robot ? dynamic_cast<WbCamera *>(robot->findDevice(tag)) : NULL;
  return dev ? dev->width() : 0;
}

int inprocCameraGetHeight(void *robotPtr, WbDeviceTag tag) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  WbCamera *dev = robot ? dynamic_cast<WbCamera *>(robot->findDevice(tag)) : NULL;
  return dev ? dev->height() : 0;
}

const unsigned char *inprocCameraGetImage(void *robotPtr, WbDeviceTag tag) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  WbCamera *dev = robot ? dynamic_cast<WbCamera *>(robot->findDevice(tag)) : NULL;
  return dev ? dev->constImage() : NULL;
}

void inprocMotorSetPosition(void *robotPtr, WbDeviceTag tag, double position) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  WbMotor *dev = robot ? dynamic_cast<WbMotor *>(robot->findDevice(tag)) : NULL;
  if (dev)
    dev->setInprocPosition(position);
}

void inprocMotorSetVelocity(void *robotPtr, WbDeviceTag tag, double velocity) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  WbMotor *dev = robot ? dynamic_cast<WbMotor *>(robot->findDevice(tag)) : NULL;
  if (dev)
    dev->setInprocVelocity(velocity);
}

double inprocMotorGetMaxVelocity(void *robotPtr, WbDeviceTag tag) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  WbMotor *dev = robot ? dynamic_cast<WbMotor *>(robot->findDevice(tag)) : NULL;
  return dev ? dev->maxVelocity() : 0.0;
}

const char *inprocCopyStr(const QString &s) {
  static thread_local std::string ring[8];
  static thread_local unsigned idx = 0;
  std::string &slot = ring[idx++ & 7u];
  const QByteArray utf8 = s.toUtf8();
  slot.assign(utf8.constData(), static_cast<size_t>(utf8.size()));
  return slot.c_str();
}

void inprocKeyboardEnable(void *robotPtr, int periodMs) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  if (robot)
    robot->inprocEnableKeyboard(periodMs);
}

int inprocKeyboardGetKey(void *robotPtr) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  return robot ? robot->inprocPopKeyboardKey() : -1;
}

void inprocMouseEnable(void *robotPtr, int periodMs) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  if (robot)
    robot->inprocEnableMouse(periodMs);
}

void inprocMouseGetState(void *robotPtr, int *left, int *middle, int *right,
                         double *u, double *v, double *x, double *y, double *z) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  WbMouse *m = robot ? robot->inprocMouse() : NULL;
  if (left) *left = m ? (m->left() ? 1 : 0) : 0;
  if (middle) *middle = m ? (m->middle() ? 1 : 0) : 0;
  if (right) *right = m ? (m->right() ? 1 : 0) : 0;
  if (u) *u = m ? m->u() : NAN;
  if (v) *v = m ? m->v() : NAN;
  if (x) *x = m ? m->x() : NAN;
  if (y) *y = m ? m->y() : NAN;
  if (z) *z = m ? m->z() : NAN;
}

void *inprocSupGetRoot(void *) {
  WbWorld *w = WbWorld::instance();
  return w ? static_cast<WbNode *>(w->root()) : NULL;
}

void *inprocSupGetFromDef(void *, const char *defName) {
  if (!defName || !*defName)
    return NULL;
  return WbDictionary::instance()->getNodeFromDEF(QString::fromUtf8(defName));
}

const char *inprocSupNodeGetDef(void *nodePtr) {
  WbNode *n = static_cast<WbNode *>(nodePtr);
  return n ? inprocCopyStr(n->defName()) : "";
}

const char *inprocSupNodeGetTypeName(void *nodePtr) {
  WbNode *n = static_cast<WbNode *>(nodePtr);
  return n ? inprocCopyStr(n->modelName()) : "";
}

const char *inprocSupNodeGetBaseTypeName(void *nodePtr) {
  WbNode *n = static_cast<WbNode *>(nodePtr);
  return n ? inprocCopyStr(n->nodeModelName()) : "";
}

int inprocSupNodeIsProto(void *nodePtr) {
  WbNode *n = static_cast<WbNode *>(nodePtr);
  return (n && n->isProtoInstance()) ? 1 : 0;
}

void *inprocSupNodeGetField(void *nodePtr, const char *name) {
  WbNode *n = static_cast<WbNode *>(nodePtr);
  return (n && name) ? n->findField(QString::fromUtf8(name), false) : NULL;
}

void *inprocSupNodeGetBaseNodeField(void *nodePtr, const char *name) {
  WbNode *n = static_cast<WbNode *>(nodePtr);
  return (n && name) ? n->findField(QString::fromUtf8(name), true) : NULL;
}

int inprocSupFieldGetCount(void *fieldPtr) {
  WbField *f = static_cast<WbField *>(fieldPtr);
  WbMultipleValue *mv = f ? dynamic_cast<WbMultipleValue *>(f->value()) : NULL;
  return mv ? mv->size() : 0;
}

int inprocSupFieldGetSfInt32(void *fieldPtr) {
  WbField *f = static_cast<WbField *>(fieldPtr);
  WbSFInt *v = f ? dynamic_cast<WbSFInt *>(f->value()) : NULL;
  return v ? v->value() : 0;
}

double inprocSupFieldGetSfFloat(void *fieldPtr) {
  WbField *f = static_cast<WbField *>(fieldPtr);
  WbSFDouble *v = f ? dynamic_cast<WbSFDouble *>(f->value()) : NULL;
  return v ? v->value() : 0.0;
}

const char *inprocSupFieldGetSfString(void *fieldPtr) {
  WbField *f = static_cast<WbField *>(fieldPtr);
  WbSFString *v = f ? dynamic_cast<WbSFString *>(f->value()) : NULL;
  return v ? inprocCopyStr(v->value()) : "";
}

const double *inprocSupFieldGetSfVec3f(void *fieldPtr, double out[3]) {
  WbField *f = static_cast<WbField *>(fieldPtr);
  WbSFVector3 *v = f ? dynamic_cast<WbSFVector3 *>(f->value()) : NULL;
  if (!v || !out)
    return NULL;
  const WbVector3 &vec = v->value();
  out[0] = vec.x();
  out[1] = vec.y();
  out[2] = vec.z();
  return out;
}

const double *inprocSupFieldGetSfRotation(void *fieldPtr, double out[4]) {
  WbField *f = static_cast<WbField *>(fieldPtr);
  WbSFRotation *v = f ? dynamic_cast<WbSFRotation *>(f->value()) : NULL;
  if (!v || !out)
    return NULL;
  const WbRotation &rot = v->value();
  out[0] = rot.x();
  out[1] = rot.y();
  out[2] = rot.z();
  out[3] = rot.angle();
  return out;
}

void *inprocSupFieldGetSfNode(void *fieldPtr) {
  WbField *f = static_cast<WbField *>(fieldPtr);
  WbSFNode *v = f ? dynamic_cast<WbSFNode *>(f->value()) : NULL;
  return v ? v->value() : NULL;
}

double inprocSupFieldGetMfFloat(void *fieldPtr, int index) {
  WbField *f = static_cast<WbField *>(fieldPtr);
  WbMFDouble *v = f ? dynamic_cast<WbMFDouble *>(f->value()) : NULL;
  return (v && index >= 0 && index < v->size()) ? v->item(index) : 0.0;
}

void *inprocSupFieldGetMfNode(void *fieldPtr, int index) {
  WbField *f = static_cast<WbField *>(fieldPtr);
  WbMFNode *v = f ? dynamic_cast<WbMFNode *>(f->value()) : NULL;
  return (v && index >= 0 && index < v->size()) ? v->item(index) : NULL;
}

void inprocSupFieldSetSfFloat(void *fieldPtr, double value) {
  WbField *f = static_cast<WbField *>(fieldPtr);
  WbSFDouble *v = f ? dynamic_cast<WbSFDouble *>(f->value()) : NULL;
  if (v)
    v->setValue(value);
}

void inprocSupFieldSetSfVec3f(void *fieldPtr, const double value[3]) {
  WbField *f = static_cast<WbField *>(fieldPtr);
  WbSFVector3 *v = f ? dynamic_cast<WbSFVector3 *>(f->value()) : NULL;
  if (v && value)
    v->setValue(value[0], value[1], value[2]);
}

void inprocSupFieldSetSfRotation(void *fieldPtr, const double value[4]) {
  WbField *f = static_cast<WbField *>(fieldPtr);
  WbSFRotation *v = f ? dynamic_cast<WbSFRotation *>(f->value()) : NULL;
  if (v && value)
    v->setValue(value[0], value[1], value[2], value[3]);
}

const double *inprocSupNodeGetPosition(void *nodePtr, double out[3]) {
  WbNode *n = static_cast<WbNode *>(nodePtr);
  WbPose *pose = n ? dynamic_cast<WbPose *>(n) : NULL;
  if (!pose || !out)
    return NULL;
  const WbVector3 p = pose->matrix().translation();
  out[0] = p.x();
  out[1] = p.y();
  out[2] = p.z();
  return out;
}

const double *inprocSupNodeGetOrientation(void *nodePtr, double out[9]) {
  WbNode *n = static_cast<WbNode *>(nodePtr);
  WbPose *pose = n ? dynamic_cast<WbPose *>(n) : NULL;
  if (!pose || !out)
    return NULL;
  WbMatrix3 m = pose->matrix().extracted3x3Matrix();
  const WbVector3 s = pose->matrix().scale();
  if (s.x() != 0.0 && s.y() != 0.0 && s.z() != 0.0) {
    for (int r = 0; r < 3; ++r) {
      out[r * 3 + 0] = m(r, 0) / s.x();
      out[r * 3 + 1] = m(r, 1) / s.y();
      out[r * 3 + 2] = m(r, 2) / s.z();
    }
  } else {
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c)
        out[r * 3 + c] = m(r, c);
  }
  return out;
}

const double *inprocSupNodeGetPose(void *nodePtr, double out[16]) {
  WbNode *n = static_cast<WbNode *>(nodePtr);
  WbPose *pose = n ? dynamic_cast<WbPose *>(n) : NULL;
  if (!pose || !out)
    return NULL;
  WbMatrix4 m(pose->matrix());
  const WbVector3 s = m.scale();
  if (s.x() != 0.0 && s.y() != 0.0 && s.z() != 0.0)
    m.scale(1.0 / s.x(), 1.0 / s.y(), 1.0 / s.z());
  for (int r = 0; r < 4; ++r)
    for (int c = 0; c < 4; ++c)
      out[r * 4 + c] = m(r, c);
  return out;
}

const double *inprocSupNodeGetVelocity(void *nodePtr, double out[6]) {
  WbNode *n = static_cast<WbNode *>(nodePtr);
  WbSolid *solid = n ? dynamic_cast<WbSolid *>(n) : NULL;
  if (!solid || !out)
    return NULL;
  const WbVector3 lv = solid->relativeLinearVelocity();
  const WbVector3 av = solid->relativeAngularVelocity();
  out[0] = lv.x();
  out[1] = lv.y();
  out[2] = lv.z();
  out[3] = av.x();
  out[4] = av.y();
  out[5] = av.z();
  return out;
}

int inprocSupNodeGetContactPoints(void *nodePtr, int includeDescendants, double *outXyz, int maxPoints) {
  WbNode *n = static_cast<WbNode *>(nodePtr);
  WbSolid *solid = n ? dynamic_cast<WbSolid *>(n) : NULL;
  if (!solid)
    return 0;
  const QVector<WbVector3> &pts = solid->computedContactPoints(includeDescendants != 0);
  const int total = pts.size();
  const int copyN = (outXyz && maxPoints > 0) ? (total < maxPoints ? total : maxPoints) : 0;
  for (int i = 0; i < copyN; ++i) {
    outXyz[i * 3 + 0] = pts[i].x();
    outXyz[i * 3 + 1] = pts[i].y();
    outXyz[i * 3 + 2] = pts[i].z();
  }
  return total;
}

void inprocSupSetSimMode(void *, int mode) {
  WbSimulationState::Mode m = WbSimulationState::PAUSE;
  if (mode == 1)
    m = WbSimulationState::REALTIME;
  else if (mode == 2)
    m = WbSimulationState::FAST;
  WbSimulationState::instance()->setMode(m);
}

void inprocSupSetLabel(void *robotPtr, int id, const char *text, double x, double y,
                       double size, int color, double transparency, const char *font) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  WbSupervisorUtilities *sup = robot ? robot->supervisorUtilities() : NULL;
  if (!sup)
    return;
  const unsigned int alpha = static_cast<unsigned int>((1.0 - std::max(0.0, std::min(1.0, transparency))) * 255.0);
  const unsigned int argb = (alpha << 24) | (static_cast<unsigned int>(color) & 0x00FFFFFFu);
  sup->setInprocLabel(id, QString::fromUtf8(text ? text : ""), x, y, size, argb, QString::fromUtf8(font ? font : "Arial"));
}

void inprocSupMovieStart(void *, const char *filename, int width, int height,
                         int codec, int quality, int acceleration, int caption) {
  WbApplication::instance()->startVideoCapture(QString::fromUtf8(filename ? filename : ""),
                                               codec, width, height, quality, acceleration, caption != 0);
}

void inprocSupMovieStop(void *) {
  WbApplication::instance()->stopVideoCapture();
}

int inprocSupMovieGetStatus(void *robotPtr) {
  WbRobot *robot = static_cast<WbRobot *>(robotPtr);
  WbSupervisorUtilities *sup = robot ? robot->supervisorUtilities() : NULL;
  return sup ? sup->inprocMovieStatus() : 0;
}

const WbInprocApi gInprocApi = {
  WB_INPROC_ABI_VERSION,
  inprocGetBasicTimeStep,
  inprocGetTime,
  inprocGetProjectPath,
  inprocShouldStop,
  inprocGetDevice,
  inprocDeviceEnable,
  inprocAccelGetValues,
  inprocGyroGetValues,
  inprocImuGetQuaternion,
  inprocImuGetRpy,
  inprocGpsGetValues,
  inprocGpsGetSpeedVector,
  inprocLidarEnablePointCloud,
  inprocLidarGetHorizontalResolution,
  inprocLidarGetNumberOfPoints,
  inprocLidarGetPointCloud,
  inprocCameraGetWidth,
  inprocCameraGetHeight,
  inprocCameraGetImage,
  inprocMotorSetPosition,
  inprocMotorSetVelocity,
  inprocMotorGetMaxVelocity,
  inprocKeyboardEnable,
  inprocKeyboardGetKey,
  inprocMouseEnable,
  inprocMouseGetState,
  inprocSupGetRoot,
  inprocSupGetFromDef,
  inprocSupNodeGetDef,
  inprocSupNodeGetTypeName,
  inprocSupNodeGetBaseTypeName,
  inprocSupNodeIsProto,
  inprocSupNodeGetField,
  inprocSupNodeGetBaseNodeField,
  inprocSupFieldGetCount,
  inprocSupFieldGetSfInt32,
  inprocSupFieldGetSfFloat,
  inprocSupFieldGetSfString,
  inprocSupFieldGetSfVec3f,
  inprocSupFieldGetSfRotation,
  inprocSupFieldGetSfNode,
  inprocSupFieldGetMfFloat,
  inprocSupFieldGetMfNode,
  inprocSupFieldSetSfFloat,
  inprocSupFieldSetSfVec3f,
  inprocSupFieldSetSfRotation,
  inprocSupNodeGetPosition,
  inprocSupNodeGetOrientation,
  inprocSupNodeGetPose,
  inprocSupNodeGetVelocity,
  inprocSupNodeGetContactPoints,
  inprocSupSetSimMode,
  inprocSupSetLabel,
  inprocSupMovieStart,
  inprocSupMovieStop,
  inprocSupMovieGetStatus,
};

}  // namespace

WbController::WbController(WbRobot *robot) {
  mRobot = robot;
  mControllerPath = mRobot->controllerDir();
  updateName(mRobot->controllerName());

  mType = WbFileUtil::UNKNOWN;
  mExtern = mRobot->controllerName() == "<extern>";
  mServer = NULL;
  mSocket = NULL;
  mTcpSocket = NULL;
  mProcess = NULL;
  mRequestTime = 0.0;
  mDeltaTimeRequested = 0;
  mDeltaTimeMeasured = 0.0;
  mHasBeenTerminatedByItself = false;
  mIncompleteRequest = false;
  mRequestPending = false;
  mProcessingRequest = false;
  mHasPendingImmediateAnswer = false;
  mStdoutNeedsFlush = false;
  mStderrNeedsFlush = false;
  mInprocHandle = NULL;
  mInprocCtx = NULL;
  mInprocCreate = NULL;
  mInprocStep = NULL;
  mInprocDestroy = NULL;

  connect(mRobot, &WbRobot::controllerExited, this, &WbController::handleControllerExit);
  connect(mRobot, &WbRobot::immediateMessageAdded, this, &WbController::writeImmediateAnswer);
  connect(mRobot, &WbRobot::userInputEventNeedUpdate, this, &WbController::writeUserInputEventAnswer);
  connect(mRobot, &WbRobot::appendMessageToConsole, this, &WbController::appendMessageToConsole);
  connect(mRobot, &WbRobot::destroyed, this, &WbController::robotDestroyed);
}

WbController::~WbController() {
  cleanupInproc();

  // disconnect everything in order to make sure
  // that this function is the last one to be called
  // exception: don't disconnect readyReadStandard*()
  // signals in order to see the latest log messages
  if (mRobot)
    disconnect(mRobot);
  if (mProcess)
    mProcess->disconnect(this);

  QByteArray buffer;
  QDataStream stream(&buffer, QIODevice::WriteOnly);
  stream.setByteOrder(QDataStream::LittleEndian);
  if (mSocket) {
    const int size = 2 * sizeof(int) + sizeof(WbDeviceTag) + sizeof(unsigned char);
    stream << size;               // size, to be overwritten afterwards
    stream << (int)0;             // time stamp, ignored
    stream << (unsigned short)0;  // tag of the root device
    stream << (unsigned char)C_ROBOT_QUIT;
    assert(size == buffer.size());
    sendTerminationPacket(mSocket, buffer, size);

  } else if (mTcpSocket) {
    const int dataSize = sizeof(int) + sizeof(WbDeviceTag) + sizeof(unsigned char);
    const int size = sizeof(unsigned short) + 2 * sizeof(int) + sizeof(char) + dataSize;
    stream << (unsigned short)1;    // number of chunks
    stream << dataSize;             // dataSize, overall
    stream << dataSize;             // dataSize, this chunk
    stream << (char)TCP_DATA_TYPE;  // chunk type
    stream << (int)0;               // time stamp, ignored
    stream << (unsigned short)0;    // tag of the root device
    stream << (unsigned char)C_ROBOT_QUIT;
    assert(size == buffer.size());
    if (mRobot)
      mRobot->removeRemoteExternController();
    if (!mHasBeenTerminatedByItself)
      sendTerminationPacket(mTcpSocket, buffer, size);
  } else if (mProcess && mProcess->state() != QProcess::NotRunning) {
    mProcess->terminate();
    mProcess->deleteLater();
    mProcess = NULL;
  }

  if (mExtern && mRobot) {
    info(tr("disconnected."));
    WbControlledWorld::instance()->externConnection(this, false);
  }

  delete mProcess;
  delete mSocket;
  if (!mHasBeenTerminatedByItself)
    delete mTcpSocket;
  delete mServer;
  if (!mIpcPath.isEmpty())
    QDir(mIpcPath).removeRecursively();
}

template<class T> void WbController::sendTerminationPacket(const T &socket, const QByteArray &buffer, const int size) {
  socket->disconnect();
  // eat the latest messages from the controller
  if (!mRequestPending && socket->isValid()) {
    socket->waitForReadyRead(1000);
    socket->readAll();
  }

  // send the termination packet
  if (socket->isValid()) {
    socket->write(buffer.constData(), size);
    socket->flush();  // otherwise the temination packet is not sent
  }
  // kill the process
  if (mProcess && mProcess->state() != QProcess::NotRunning && !mProcess->waitForFinished(1000)) {
    WbLog::warning(tr("%1: Forced termination (because process didn't terminate itself after 1 second).").arg(name()));
#ifdef _WIN32
    // on Windows, we need to kill the process as it may not handle the WM_CLOSE message sent by terminate()
    mProcess->kill();
#else
    mProcess->terminate();  // on Linux and macOS, we assume the controller will quit on receiving the SIGTERM signal
#endif
  }
}

void WbController::updateName(const QString &name) {
  mName = name;
}

bool WbController::setTcpSocket(QTcpSocket *socket) {
  if (mSocket || mTcpSocket) {  // already connected, refusing
    info(tr("refusing connection attempt from another extern controller."));
    return false;
  }
  const QHostAddress hostAddress(socket->peerAddress().toIPv4Address());
  const int nAllowedIPs = WbPreferences::instance()->value("Network/nAllowedIPs").toInt();
  if (!nAllowedIPs) {  // Empty list
    mTcpSocket = socket;
    return true;
  }
  for (int i = 0; i < nAllowedIPs; i++) {
    const QString ipKey = "Network/allowedIP" + QString::number(i);
    const QString ipString = WbPreferences::instance()->value(ipKey).toString();
    const QStringList ipParts = ipString.split('/');
    const QHostAddress subnet(ipParts[0]);
    const int netmask = ipParts.length() == 2 ? ipParts[1].toInt() : 32;
    if (hostAddress.isInSubnet(subnet, netmask)) {
      mTcpSocket = socket;
      return true;
    }
  }
  return false;
}

void WbController::resetRequestTime() {
  mRequestTime = WbSimulationState::instance()->time();
}

bool WbController::isRunning() const {
  return mRobot->isControllerStarted() && !mHasBeenTerminatedByItself;
}

void WbController::cleanupInproc() {
  if (mInprocCtx && mInprocDestroy)
    mInprocDestroy(mInprocCtx);
  mInprocCtx = NULL;
  mInprocCreate = NULL;
  mInprocStep = NULL;
  mInprocDestroy = NULL;
#ifndef _WIN32
  if (mInprocHandle) {
    dlclose(mInprocHandle);
    mInprocHandle = NULL;
  }
#endif
}

void WbRobot::prepareInprocStart() {
  assignDeviceTags(true);
  mBatterySensor->connectToRobotSignal(this);
  mNewlyAddedDevices.clear();
  mShowWindowMessage = false;
  mUpdateWindowMessage = false;
  mShowWindowCalled = true;
  mConfigureRequest = false;
}

bool WbController::startInprocPlugin(const QString &pluginPath) {
#ifdef _WIN32
  Q_UNUSED(pluginPath);
  return false;
#else
  void *handle = dlopen(pluginPath.toLocal8Bit().constData(), RTLD_NOW | RTLD_LOCAL);
  if (!handle) {
    warn(tr("Failed to dlopen in-process controller plugin '%1': %2").arg(pluginPath, QString::fromLocal8Bit(dlerror())));
    return false;
  }
  WbInprocCreateFn createFn = reinterpret_cast<WbInprocCreateFn>(dlsym(handle, "wb_inproc_create"));
  WbInprocStepFn stepFn = reinterpret_cast<WbInprocStepFn>(dlsym(handle, "wb_inproc_step"));
  WbInprocDestroyFn destroyFn = reinterpret_cast<WbInprocDestroyFn>(dlsym(handle, "wb_inproc_destroy"));
  if (!createFn || !stepFn || !destroyFn) {
    warn(tr("In-process controller plugin '%1' missing required wb_inproc_* symbols.").arg(pluginPath));
    dlclose(handle);
    return false;
  }

  mIpcPath = WbStandardPaths::webotsTmpPath() + "ipc/" + mRobot->encodedName();
  QDir().mkpath(mIpcPath);

  // Assign device tags and connect every WbSensor to WbRobot's step signal synchronously (zero dummy serialization).
  mRobot->prepareInprocStart();
  for (int i = 0, n = mRobot->deviceCount(); i < n; ++i) {
    if (WbDevice *d = mRobot->device(i))
      d->configureInproc();
  }

  mInprocHandle = handle;
  mInprocCreate = createFn;
  mInprocStep = stepFn;
  mInprocDestroy = destroyFn;
  mInprocCtx = mInprocCreate(&gInprocApi, mRobot);
  if (!mInprocCtx) {
    warn(tr("In-process controller plugin '%1' failed to initialize.").arg(pluginPath));
    cleanupInproc();
    return false;
  }

  info(tr("Loaded in-process controller plugin: %1").arg(pluginPath));
  mRequestTime = WbSimulationState::instance()->time();
  mDeltaTimeRequested = static_cast<unsigned int>(WbWorld::instance()->basicTimeStep());
  mRequestPending = true;
  return true;
#endif
}

// the start() method  never fails: if the controller name is invalid, then the <generic> controller starts instead.
void WbController::start() {
  mRobot->setControllerStarted(true);
  if (!mExtern && !mControllerPath.isEmpty()) {
    const QString pluginPath = mControllerPath + name() + ".wbplugin.so";
    if (QFileInfo::exists(pluginPath) && startInprocPlugin(pluginPath))
      return;
  }
  if (mExtern) {
    QString message;
    if (mRobot->encodedName() == mRobot->name())
      message = tr("Waiting for local or remote connection on port %1 targeting robot named '%2'.")
                  .arg(QString::number(WbStandardPaths::webotsTmpPathId()))
                  .arg(mRobot->name());
    else
      message = tr("Waiting for local or remote connection on port %1 targeting robot named '%2' (%3).")
                  .arg(QString::number(WbStandardPaths::webotsTmpPathId()))
                  .arg(mRobot->name())
                  .arg(mRobot->encodedName());

    info(message);
    WbControlledWorld::instance()->externConnection(this, false);
    if (WbWorld::printExternUrls()) {
      const QString localUrl = "ipc://" + QString::number(WbStandardPaths::webotsTmpPathId()) + '/' + mRobot->encodedName();
      const QString remoteUrl =
        "tcp://<ip_address>:" + QString::number(WbStandardPaths::webotsTmpPathId()) + '/' + mRobot->encodedName();
      std::cout << localUrl.toUtf8().constData() << std::endl;
      std::cout << remoteUrl.toUtf8().constData() << std::endl;
    }
  } else {
    mProcess = new QProcess();
    connect(mProcess, &QProcess::readyReadStandardOutput, this, &WbController::readStdout);
    connect(mProcess, &QProcess::readyReadStandardError, this, &WbController::readStderr);
    connect(mProcess, &QProcess::finished, this, &WbController::processFinished);
    connect(mProcess, &QProcess::errorOccurred, this, &WbController::processErrorOccurred);
    if (mControllerPath.isEmpty()) {
      warn(tr("Could not find the controller directory.\nStarting the <generic> controller instead."));
      startGenericExecutable();
    }
    mType = findType(mControllerPath);
    setProcessEnvironment();
    switch (mType) {
      case WbFileUtil::EXECUTABLE:
        (name() == "<generic>") ? startGenericExecutable() : startExecutable();
        break;
      case WbFileUtil::CLASS:
        startJava();
        break;
      case WbFileUtil::JAR:
        startJava(true);
        break;
      case WbFileUtil::PYTHON:
        startPython();
        break;
      case WbFileUtil::MATLAB:
        startMatlab();
        break;
      case WbFileUtil::BOTSTUDIO:
        startBotstudio();
        break;
      case WbFileUtil::DOCKER:
        startDocker();
        break;
      default:
        reportControllerNotFound();
        startGenericExecutable();
        mType = WbFileUtil::EXECUTABLE;
    }
  }

  mIpcPath = WbStandardPaths::webotsTmpPath() + "ipc/" + mRobot->encodedName();
  QDir().mkpath(mIpcPath);
  const QString fileName = mIpcPath + '/' + (mExtern ? "extern" : "intern");
#ifndef _WIN32
  const QString &serverName = fileName;
#else
  const QString serverName = "webots-" + QString::number(WbStandardPaths::webotsTmpPathId()) + "-" + mRobot->encodedName();
  // create an empty file, so that the controllers can see an extern controller is available here
  QFile file(fileName);
  if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
    WbLog::error(tr("Cannot create empty extern file in '%1'.").arg(fileName));
    return;
  }
  file.write("");
  file.close();
#endif
  // recover from a crash, when the previous server instance has not been cleaned up
  bool success = QLocalServer::removeServer(serverName);
  if (!success) {
    WbLog::error(tr("Cannot cleanup the local server (server name = '%1').").arg(serverName));
    return;
  }
  // create a new socket server to get connected with the controller process
  mServer = new QLocalServer();
  connect(mServer, &QLocalServer::newConnection, this, &WbController::addLocalControllerConnection);
  success = mServer->listen(serverName);
  if (!success) {
    WbLog::error(tr("Cannot listen to the local server (server name = '%1'): %2").arg(serverName).arg(mServer->errorString()));
    return;
  }
  if (mProcess) {
    info(tr("Starting controller: %1").arg(commandLine()));
    // for matlab controllers we must change to the lib/matlab directory
    // other controller types are executed in the controller dir
    mProcess->setWorkingDirectory((mType == WbFileUtil::MATLAB) ? WbStandardPaths::controllerLibPath() + "matlab" :
                                                                  mControllerPath);
    mProcess->start(mCommand, mArguments);
  }
}

void WbController::addLocalControllerConnection() {
  if (mSocket || mTcpSocket) {  // already connected, refusing
    mServer->nextPendingConnection()->close();
    info(tr("refusing connection attempt from another extern controller."));
    return;
  }
  if (mExtern) {
    info(tr("connected."));
    WbControlledWorld::instance()->externConnection(this, true);
  }
  mSocket = mServer->nextPendingConnection();
  mRobot->setConfigureRequest(true);

  // wb_robot_init performs a wb_robot_step(0) generating a request which has to be catch.
  // This request is forced because the first packets coming from libController
  // may be splitted (wb_robot_init() sends firstly the robotId and the robot_step(0) package which have to be eaten there)
  while (mSocket->bytesAvailable() == 0)
    mSocket->waitForReadyRead();
  readRequest();
  connect(mSocket, &QLocalSocket::readyRead, this, &WbController::readRequest);
  connect(mSocket, &QLocalSocket::disconnected, this, &WbController::disconnected);
  writeAnswer();  // send configure message and immediate answers if any
}

void WbController::addRemoteControllerConnection() {
  info(tr("connected."));
  WbControlledWorld::instance()->externConnection(this, true);
  mRobot->newRemoteExternController();
  mRobot->setConfigureRequest(true);

  // wb_robot_init performs a wb_robot_step(0) generating a request which has to be catch.
  // This request is forced because the first packets coming from libController
  // may be splitted (wb_robot_init() sends firstly the robotId and the robot_step(0) package which have to be eaten there)
  while (mTcpSocket->bytesAvailable() == 0)
    mTcpSocket->waitForReadyRead();
  readRequest();
  connect(mTcpSocket, &QTcpSocket::readyRead, this, &WbController::readRequest);
  connect(mTcpSocket, &QTcpSocket::disconnected, this, &WbController::disconnected);
  writeAnswer();  // send configure message and immediate answers if any
}

void WbController::addToPathEnvironmentVariable(QProcessEnvironment &env, const QString &key, const QString &value,
                                                bool override, bool shouldPrepend) {
  const QString nativeValue(QDir::toNativeSeparators(value));
  if (!env.contains(key) || override) {  // key is the name of the environment variable
    env.insert(key, nativeValue);
    return;
  }
  const QString &previousValue = env.value(key);
  if (!previousValue.split(QDir::listSeparator()).contains(nativeValue)) {
    if (shouldPrepend)
      env.insert(key, nativeValue + QDir::listSeparator() + previousValue);
    else
      env.insert(key, previousValue + QDir::listSeparator() + nativeValue);
  }
}

bool WbController::removeFromPathEnvironmentVariable(QProcessEnvironment &env, const QString &key, const QString &value) {
  const QString path = env.value(key);
  QStringList paths = path.split(QDir::listSeparator());
#ifdef _WIN32
  Qt::CaseSensitivity cs = Qt::CaseInsensitive;
#else
  Qt::CaseSensitivity cs = Qt::CaseSensitive;
#endif
  if (!paths.contains(value, cs))
    return false;
  env.remove(key);
  paths.removeAll(QString(""));
  paths.removeDuplicates();
  QMutableStringListIterator i(paths);
  while (i.hasNext()) {
    if (i.next().compare(value, cs) == 0)
      i.remove();
  }
  env.insert(key, paths.join(';'));
  return true;
}

void WbController::setProcessEnvironment() {
#ifdef __linux__
  static const QString ldEnvironmentVariable("LD_LIBRARY_PATH");
#elif defined(__APPLE__)
  static const QString ldEnvironmentVariable("DYLD_LIBRARY_PATH");
#else  // _WIN32
  static const QString ldEnvironmentVariable("PATH");
#endif

  // starts from the parent process environment
  QProcessEnvironment env = QProcessEnvironment::systemEnvironment();

  // store a unique robot name for the controller
  env.insert("WEBOTS_ROBOT_NAME", mRobot->name());

  // Add the Webots lib path to be able to load (at least) libController
  QString ldLibraryPath = WbStandardPaths::controllerLibPath();
  ldLibraryPath.chop(1);
  addToPathEnvironmentVariable(env, ldEnvironmentVariable, ldLibraryPath, false, true);
  // Remove paths needed by Webots only
#ifdef _WIN32
  const QString msys64 = QDir::toNativeSeparators(WbStandardPaths::webotsMsys64Path());
  removeFromPathEnvironmentVariable(env, ldEnvironmentVariable, msys64 + "mingw64\\bin");
  removeFromPathEnvironmentVariable(env, ldEnvironmentVariable, msys64 + "usr\\bin");
#else
  ldLibraryPath = WbStandardPaths::webotsLibPath();
  ldLibraryPath.chop(1);
  removeFromPathEnvironmentVariable(env, ldEnvironmentVariable, ldLibraryPath);
  // add the controller path in the PATH-like environment variable
  // in order to be able to add easily dynamic libraries there
  // Note: on windows, this is the default behavior
  ldLibraryPath = mControllerPath;
  ldLibraryPath.chop(1);
  addToPathEnvironmentVariable(env, ldEnvironmentVariable, ldLibraryPath, false, true);
#endif

  if (QFile::exists(mControllerPath + "runtime.ini")) {
    WbIniParser iniParser(mControllerPath + "runtime.ini");
    if (!iniParser.isValid())
      warn(tr("Environment variables from runtime.ini could not be loaded: the file contains illegal definitions."));
    else {
      for (int i = 0; i < iniParser.size(); ++i) {
        const QString &value = iniParser.resolvedValueAt(i, env);
        iniParser.setValue(i, value);
        if (iniParser.sectionAt(i) == "environment variables with relative paths")
          warn(
            "[environment variables with relative path] is deprecated, please use [environment variables with path] instead");
        if (iniParser.sectionAt(i) == "environment variables with relative paths" ||
            iniParser.sectionAt(i) == "environment variables with paths")
          addToPathEnvironmentVariable(env, iniParser.keyAt(i), iniParser.valueAt(i), true);
        if (iniParser.sectionAt(i) == "environment variables")
          env.insert(iniParser.keyAt(i), iniParser.valueAt(i));
        if (iniParser.sectionAt(i) == "java") {
          if (iniParser.keyAt(i) == "COMMAND")
            mJavaCommand = iniParser.valueAt(i);
          else if (iniParser.keyAt(i) == "OPTIONS")
            mJavaOptions = iniParser.valueAt(i);
          else
            WbLog::warning(tr("Unknown key: %1 in java section").arg(iniParser.keyAt(i)));
        }
        if (iniParser.sectionAt(i) == "python") {
          if (iniParser.keyAt(i) == "COMMAND")
            mPythonCommand = WbLanguageTools::pythonCommand(mPythonShortVersion, iniParser.valueAt(i), env);
          else if (iniParser.keyAt(i) == "OPTIONS")
            mPythonOptions = iniParser.valueAt(i);
          else
            WbLog::warning(tr("Unknown key: %1 in python section").arg(iniParser.keyAt(i)));
        }
        if (iniParser.sectionAt(i) == "matlab") {
          if (iniParser.keyAt(i) == "COMMAND")
            mMatlabCommand = iniParser.valueAt(i);
          else if (iniParser.keyAt(i) == "OPTIONS")
            mMatlabOptions = iniParser.valueAt(i);
          else
            WbLog::warning(tr("Unknown key: %1 in matlab section").arg(iniParser.keyAt(i)));
        }
#ifdef _WIN32
        if (iniParser.sectionAt(i) == "environment variables for windows")
          addToPathEnvironmentVariable(env, iniParser.keyAt(i), iniParser.valueAt(i), true);
#elif defined(__APPLE__)
        if (iniParser.sectionAt(i) == "environment variables for mac os x" ||
            iniParser.sectionAt(i) == "environment variables for macos")
          addToPathEnvironmentVariable(env, iniParser.keyAt(i), iniParser.valueAt(i), true);
#else
        if (iniParser.sectionAt(i) == "environment variables for linux")
          addToPathEnvironmentVariable(env, iniParser.keyAt(i), iniParser.valueAt(i), true);
        if (!WbSysInfo::isPointerSize64bits()) {
          if (iniParser.sectionAt(i) == "environment variables for linux 32")
            addToPathEnvironmentVariable(env, iniParser.keyAt(i), iniParser.valueAt(i), true);
        } else {
          if (iniParser.sectionAt(i) == "environment variables for linux 64")
            addToPathEnvironmentVariable(env, iniParser.keyAt(i), iniParser.valueAt(i), true);
        }
#endif
      }
    }
  }
  // WEBOTS_LIBRARY_PATH is an environment variable of Webots that users can edit to
  // prepend paths to the library path
  if (env.contains("WEBOTS_LIBRARY_PATH"))
    addToPathEnvironmentVariable(env, ldEnvironmentVariable, env.value("WEBOTS_LIBRARY_PATH"), false, true);

  // Add all the libraries subdirectories to the environment
  QStringList librariesSearchPaths;
  if (QFile::exists(WbProject::current()->librariesPath()))
    librariesSearchPaths << WbProject::current()->librariesPath();

  if (mRobot->isProtoInstance()) {
    // search in project folder associated with PROTO instance
    const QString protoLibrariesPath = mRobot->protoModelProjectPath() + "/libraries/";
    if (QDir(protoLibrariesPath).exists())
      librariesSearchPaths << protoLibrariesPath;
  }

  QList<WbNode *> nodes = mRobot->subNodes(true, true, true);
  for (int i = 0; i < nodes.size(); ++i) {
    if (nodes.at(i)->isProtoInstance()) {
      const WbProtoModel *protoModel = nodes.at(i)->proto();
      do {
        if (!protoModel->projectPath().isEmpty()) {
          QDir protoProjectDir(protoModel->projectPath());
          const QString protoLibrariesPath = protoProjectDir.absolutePath() + "/libraries/";
          if (QDir(protoLibrariesPath).exists())
            librariesSearchPaths << protoLibrariesPath;
        }
        protoModel = WbProtoManager::instance()->findModel(protoModel->ancestorProtoName(), "", protoModel->diskPath());
      } while (protoModel);
    }
  }

  foreach (const QString &librariesSearchPath, librariesSearchPaths) {
    const QDir dir(librariesSearchPath);
    const QStringList subDirectories = dir.entryList(QDir::Dirs | QDir::NoDotAndDotDot);
    foreach (const QString &subDirectory, subDirectories)
      addToPathEnvironmentVariable(env, ldEnvironmentVariable, librariesSearchPath + subDirectory, false, true);
  }
  if (mType == WbFileUtil::PYTHON) {
    if (mPythonCommand.isEmpty())
      mPythonCommand = WbLanguageTools::pythonCommand(
        mPythonShortVersion, WbPreferences::instance()->value("General/pythonCommand", "python").toString(), env);
    // read the python shebang (first line starting with #!) to possibly override the python command
    QFile pythonSourceFile(mControllerPath + name() + ".py");
    if (pythonSourceFile.open(QIODevice::ReadOnly)) {
      QTextStream in(&pythonSourceFile);
      const QString &line = in.readLine();
      if (line.startsWith("#!")) {
#ifndef _WIN32
        if (line.startsWith("#!/usr/bin/env "))
          mPythonCommand = WbLanguageTools::pythonCommand(mPythonShortVersion, line.mid(15).trimmed(), env);
        else
          mPythonCommand = WbLanguageTools::pythonCommand(mPythonShortVersion, line.mid(2).trimmed(), env);
#else  // Windows: check that the version specified in the shebang corresponds to the version of Python installed
        const QString &expectedVersion = line.mid(line.lastIndexOf("python", -1, Qt::CaseInsensitive) + 6);
        bool mismatch = false;
        int l = expectedVersion.length();
        if (l == 1 && expectedVersion[0] != mPythonShortVersion[0])
          mismatch = true;
        if (l >= 3 && (expectedVersion[0] != mPythonShortVersion[0] || expectedVersion[2] != mPythonShortVersion[1]))
          mismatch = true;
        if (mismatch)
          warn(tr("Python shebang requests python%1, but current path points to Python%2")
                 .arg(expectedVersion, mPythonShortVersion));
#endif
      }
      pythonSourceFile.close();
    }
    addToPathEnvironmentVariable(env, "PYTHONPATH", WbStandardPaths::controllerLibPath() + "python", false, true);
    env.insert("PYTHONIOENCODING", "UTF-8");
  } else if (mType == WbFileUtil::MATLAB) {
    if (mMatlabCommand.isEmpty())
      mMatlabCommand = WbPreferences::instance()->value("General/matlabCommand", "").toString();
    // these variables are read by lib/matlab/launcher.m
    env.insert("WEBOTS_PROJECT", WbProject::current()->current()->path().toUtf8());
    env.insert("WEBOTS_CONTROLLER_NAME", name().toUtf8());
#ifdef _WIN32
    env.insert("WEBOTS_CONTROLLER_ARGS", mRobot->controllerArgs().join(';').toUtf8());
#else
    env.insert("WEBOTS_CONTROLLER_ARGS", mRobot->controllerArgs().join(':').toUtf8());
#endif
    env.insert("WEBOTS_VERSION", WbApplicationInfo::version().toString().toUtf8());
  }
  env.insert("WEBOTS_INSTANCE_PATH", WbStandardPaths::webotsTmpPath());
  // qDebug() << "Environment:";
  // foreach (const QString &element, env)
  //  qDebug() << element;
  mProcess->setProcessEnvironment(env);
}

void WbController::info(const QString &message) {
  if (mExtern)
    WbLog::info(tr("'%1' extern controller: ").arg(mRobot->name()) + message);
  else
    WbLog::info(name() + ": " + message);
}

void WbController::warn(const QString &message) {
  WbLog::warning(name() + ": " + message);
}

void WbController::error(const QString &message) {
  WbLog::error(name() + ": " + message);
}

void WbController::appendMessageToConsole(const QString &message, bool useStdout) {
  appendMessageToBuffer(message, useStdout ? &mStdoutBuffer : &mStderrBuffer);
}

void WbController::readStdout() {
  appendMessageToBuffer(QString::fromUtf8(mProcess->readAllStandardOutput()), &mStdoutBuffer);
}

void WbController::readStderr() {
  appendMessageToBuffer(QString::fromUtf8(mProcess->readAllStandardError()), &mStderrBuffer);
}

void WbController::appendMessageToBuffer(const QString &message, QString *buffer) {
#ifdef _WIN32
  // on windows replace CR+LF by LF
  QString text = message;
  text.replace("\r\n", "\n");
#else
  const QString &text = message;
#endif
  buffer->append(text);
  if (*buffer == mStdoutBuffer)
    mStdoutNeedsFlush = true;
  else
    mStderrNeedsFlush = true;
}

void WbController::flushBuffer(QString *buffer) {
  // Split string into lines by detecting '\n', then send lines one by one to WbLog.
  // When several streams or several controllers are used, this prevents to mix unrelated lines
  int index = buffer->indexOf('\n');
  while (index != -1) {
    const QString line = buffer->mid(0, index + 1);
    if (*buffer == mStdoutBuffer)
      WbLog::appendStdout(line, robot()->name());
    else
      WbLog::appendStderr(line, robot()->name());
    // remove line from buffer
    buffer->remove(0, index + 1);
    index = buffer->indexOf('\n');
  }
  if (*buffer == mStdoutBuffer)
    mStdoutNeedsFlush = false;
  else
    mStderrNeedsFlush = false;
}

void WbController::processFinished(int exitCode, QProcess::ExitStatus exitStatus) {
  mHasBeenTerminatedByItself = true;
  flushBuffers();
  switch (exitStatus) {
    case QProcess::NormalExit:
      if (exitCode == 0)
        WbLog::info(tr("'%1' controller exited successfully.").arg(name()));
      else
        WbLog::warning(tr("'%1' controller exited with status: %2.").arg(name()).arg(exitCode));
      break;
    case QProcess::CrashExit:
      WbLog::warning(tr("'%1' controller crashed.").arg(name()));
      break;
  }
  emit hasTerminatedByItself(this);
}

void WbController::reportControllerNotFound() {
  warn(tr("Could not find controller file:"));
  warn(tr("Expected either: %1, %2, %3, %4, %5 or %6")
         .arg(name() + WbStandardPaths::executableExtension(), name() + ".jar", name() + ".class", name() + ".py",
              name() + ".m ", "Dockerfile"));

  // try to give a smart advice
  QDir dir(mControllerPath);
  if (dir.exists(name() + ".c") || dir.exists(name() + ".cpp"))
    info(tr("Try to compile the C/C++ source code, to get a new executable file."));
  else if (dir.exists(name() + ".java"))
    info(tr("Try to compile the Java source code, to get a new .class or .jar file."));

  warn(tr("Starts the <generic> controller instead."));
}

void WbController::reportMissingCommand(const QString &command) {
  WbLog::warning(tr("Unable to find the '%1' executable in the current PATH. "
                    "Please check your %1 installation. "
                    "It should be possible to launch %1 from a terminal by typing '%1'. "
                    "It may be necessary to add the %1 bin directory to your PATH environment variable. "
                    "More information about the %1 installation is available in Webots' User guide.")
                   .arg(command));
}

void WbController::reportFailedStart() {
  warn(tr("failed to start: %1").arg(commandLine()));
  QString matlabDefaultPath = "/usr/local/MATLAB/R20XXx/bin/matlab";
  QString preferencesLocation = "Tools > Preferences... > General";
  switch (mType) {
    case WbFileUtil::EXECUTABLE: {
      QFileInfo fi(mCommand);
      if (!fi.isFile()) {
        warn(tr("This is not a valid file, maybe a directory."));
        warn(tr("Webots expects a binary executable file at this location."));
        return;
      }
      if (!fi.isExecutable()) {
        warn(tr("This is not an executable file, try to change its permissions."));
        return;
      }
      warn(tr("This is not a valid executable file."));
      warn(tr("Maybe it has the wrong binary architecture: try to recompile this controller."));
      return;
    }
    case WbFileUtil::CLASS:
    case WbFileUtil::JAR:
      reportMissingCommand("java");
      break;
    case WbFileUtil::PYTHON:
      reportMissingCommand("python");
      break;
    case WbFileUtil::MATLAB:
#ifndef __linux__
#ifdef __APPLE__
      matlabDefaultPath = "/Applications/MATLAB_R20XXx.app";
      preferencesLocation = "Webots > Preferences... > General";
#else  // _WIN32
      matlabDefaultPath = "C:\\Program Files\\MATLAB\\R20XXx\\bin\\win64\\MATLAB.exe";
#endif
#endif
      if (mCommand == "!")
        warn(tr("Webots could not find the MATLAB executable at the default MATLAB installation path. Please provide the "
                "correct absolute path to the "
                "MATLAB executable in the Webots preferences (%1).")
               .arg(preferencesLocation));
      else
        warn(tr("The MATLAB executable could not be started. Please provide the correct absolute path to the MATLAB "
                "executable in the Webots preferences (%1) or leave it empty to use the default MATLAB installation path: %2")
               .arg(preferencesLocation)
               .arg(matlabDefaultPath));

      break;
    case WbFileUtil::DOCKER:
      reportMissingCommand("docker");
      break;
    default:
      break;
  }
}

void WbController::processErrorOccurred(QProcess::ProcessError error) {
  switch (error) {
    case QProcess::FailedToStart:
      reportFailedStart();
      break;
    case QProcess::Crashed:
      warn(tr("The process crashed some time after starting successfully."));
      break;
    case QProcess::Timedout:
      warn(tr("The process didn't respond in time."));
      break;
    case QProcess::WriteError:
      warn(tr("An error occurred when attempting to write to the process."));
      break;
    case QProcess::ReadError:
      warn(tr("An error occurred when attempting to read from the process."));
      break;
    default:
      warn(tr("Unknown error."));
      break;
  }
}

WbFileUtil::FileType WbController::findType(const QString &controllerPath) {
  QDir dir(controllerPath);
  const QString &controllerName = (name() == "<generic>") ? "generic" : name();
  if (dir.exists("Dockerfile"))
    return WbFileUtil::DOCKER;
  else if (dir.exists(controllerName + WbStandardPaths::executableExtension()))
    return WbFileUtil::EXECUTABLE;
  else if (dir.exists(QString("build/release/%1%2").arg(controllerName).arg(WbStandardPaths::executableExtension())))
    return WbFileUtil::EXECUTABLE;
  else if (dir.exists(controllerName + ".class"))
    return WbFileUtil::CLASS;
  else if (dir.exists(controllerName + ".jar"))
    return WbFileUtil::JAR;
  else if (dir.exists(controllerName + ".py"))
    return WbFileUtil::PYTHON;
  else if (dir.exists(controllerName + ".m"))
    return WbFileUtil::MATLAB;
  else if (dir.exists(controllerName + ".bsg"))
    return WbFileUtil::BOTSTUDIO;

  return WbFileUtil::UNKNOWN;
}

void WbController::startGenericExecutable() {
  updateName("<generic>");
  mControllerPath = WbStandardPaths::resourcesControllersPath() + "generic/";
  mCommand = mControllerPath + "generic" + WbStandardPaths::executableExtension();

  copyBinaryAndDependencies(mCommand);

  mCommand = QDir::toNativeSeparators(mCommand);
  mArguments << mRobot->controllerArgs();
}

void WbController::startExecutable() {
  mCommand = mControllerPath + name() + WbStandardPaths::executableExtension();

  copyBinaryAndDependencies(mCommand);

  mCommand = QDir::toNativeSeparators(mCommand);
  mArguments << mRobot->controllerArgs();
}

void WbController::startJava(bool jar) {
  if (mJavaCommand.isEmpty())
    mCommand = WbLanguageTools::javaCommand();
  else
    mCommand = mJavaCommand;

  mArguments = WbLanguageTools::javaArguments();
  const QProcessEnvironment &env = mProcess->processEnvironment();

  // add -classpath option (which is necessary for load find Controller.jar).
  // Note: the user cannot specify the "-classpath" java option in the runtime.ini
  // file, instead (s)he should define a CLASSPATH environment variable.
  QString classPath(env.value("CLASSPATH"));
  QString extraClassPath;
  if (jar)
    extraClassPath = WbProject::current()->controllersPath() + "/" + name() + "/" + name() + ".jar";
  else
    extraClassPath = mControllerPath;
  WbLanguageTools::prependToPath(WbSysInfo::shortPath(extraClassPath), classPath);
  WbLanguageTools::prependToPath(WbStandardPaths::controllerLibPath() + "java/Controller.jar", classPath);
  mArguments << "-classpath" << classPath;

  // add the java.library.path variable based on the custom JAVA_LIBRARY_PATH
  // environment variable (typically defined in runtime.ini)
  // in order to find the JNI libraries
  QString javaLibraryPath = env.value("JAVA_LIBRARY_PATH");
  WbLanguageTools::prependToPath(WbStandardPaths::controllerLibPath() + "java", javaLibraryPath);
  mArguments << QString("-Djava.library.path=%1").arg(javaLibraryPath);
  if (!mJavaOptions.isEmpty())
    mArguments << mJavaOptions.split(" ");
  mArguments << name();
  mArguments << mRobot->controllerArgs();
}

void WbController::startPython() {
  if (mPythonCommand == "!")  // wrong python version
    return;
  mCommand = mPythonCommand;
  mArguments = WbLanguageTools::pythonArguments();
  if (!mPythonOptions.isEmpty())
    mArguments << mPythonOptions.split(" ");
  mArguments << name() + ".py";
  mArguments << mRobot->controllerArgs();
}

void WbController::startMatlab() {
  if (WbSysInfo::isSnap()) {
    warn(tr("MATLAB controllers should be launched as extern controllers with the snap package of Webots."));
    return;
  }

  if (mMatlabCommand.isEmpty()) {
    mCommand = WbLanguageTools::matlabCommand();

    if (mCommand.isEmpty()) {
      mCommand = "!";
      return;
    }
  } else
    mCommand = mMatlabCommand;

  mArguments = WbLanguageTools::matlabArguments();
  mArguments << "-sd" << WbStandardPaths::controllerLibPath() + "matlab"
             << "-batch"
             << "launcher";
}

void WbController::startBotstudio() {
  // display a warning if the robot window is not "botstudio"
  if (mRobot->window() != "botstudio")
    warn(tr("A BotStudio controller was detected, but the 'window' field of the Robot node is not set to \"botstudio\". "
            "The controller probably won't work as expected."));

  // start simply the generic controller, but without modifying the controller path
  QString genericContollerPath = WbStandardPaths::resourcesControllersPath() + "generic/";
  mCommand = genericContollerPath + "generic" + WbStandardPaths::executableExtension();
  copyBinaryAndDependencies(mCommand);
  mCommand = QDir::toNativeSeparators(mCommand);
}

void WbController::startDocker() {
#ifndef __linux__
  warn(tr("Docker controllers are supported only on Linux."));
#else
  mCommand = "docker";
  // execute "docker build -q ." in the controller folder to build the image if needed and retrieve the image id
  QProcess dockerBuild;
  dockerBuild.setWorkingDirectory(mControllerPath);
  dockerBuild.start(mCommand, {"build", "-q", "."});
  if (!dockerBuild.waitForStarted() || !dockerBuild.waitForFinished()) {
    warn(tr("Unable to run docker, is docker installed?"));
    return;
  }
  const QString image(dockerBuild.readAll().trimmed());
  if (image.isEmpty()) {
    warn(tr("Failed to build the docker image in '%1'.").arg(mControllerPath));
    return;
  }
  const QStringList dockerArguments = {"run",  "--network",
                                       "none",  // add "--cpu-shares", "512",
                                       "-v",   WbStandardPaths::webotsTmpPath() + ":" + WbStandardPaths::webotsTmpPath(),
                                       "-e",   "WEBOTS_INSTANCE_PATH=" + WbStandardPaths::webotsTmpPath(),
                                       "-e",   "WEBOTS_ROBOT_NAME=" + mRobot->name(),
                                       image};  // the raw robot name is set, if needed libController will encode it
  mArguments = dockerArguments + mRobot->controllerArgs();
#endif
}

void WbController::copyBinaryAndDependencies(const QString &filename) {
  if (WbBinaryIncubator::copyBinaryAndDependencies(filename) == WbBinaryIncubator::FILE_REMOVE_ERROR) {
    warn(tr("An error occurred during the copy of controller '%1'. An older version will be executed.\n"
            "Please close any running instances of the controller and reload the world.")
           .arg(filename));
    return;
  }

#ifdef __APPLE__
  // silently change RPATH before launching controller, if the controller is not in the installation path.
  if (WbFileUtil::isLocatedInInstallationDirectory(filename, true) || !QFileInfo(filename).isWritable())
    return;

  QProcess process;
  bool success;

  // get current RPATH
  const QString cmd = QString("otool -l %1 | grep LC_RPATH -A 3 | grep path | cut -c15- | cut -d' ' -f1").arg(filename);
  process.start("bash", QStringList() << "-c" << cmd);
  success = process.waitForFinished(500);
  if (!success || !process.readAllStandardError().isEmpty())
    return;
  const QString oldRPath = process.readAllStandardOutput().trimmed();

  // change RPATH
  QStringList args;
  if (oldRPath.isEmpty())
    args << "-add_rpath" << WbStandardPaths::webotsHomePath() << filename;
  else
    args << "-rpath" << oldRPath << WbStandardPaths::webotsHomePath() << filename;
  process.start("install_name_tool", args);
  process.waitForFinished(-1);
#endif
}

int WbController::robotId() const {
  return mRobot->uniqueId();
}

const QString &WbController::name() const {
  return mName;
}

QString WbController::commandLine() const {  // returns the command line with double quotes if needed
  QString commandLine = mCommand.contains(' ') ? '"' + mCommand + '"' : mCommand;
  foreach (QString argument, mArguments)
    commandLine +=
      ' ' + (argument.contains(' ') || (argument.contains('"')) ? '\"' + argument.replace('"', "\\\"") + '"' : argument);
  return commandLine;
}

void WbController::handleControllerExit() {
  if (mExtern) {
    processFinished(0, QProcess::NormalExit);
    mRobot->setControllerNeedRestart();
  }
}

void WbController::writeUserInputEventAnswer() {
  if (mInprocStep)
    return;
  // prepare stream
  WbDataStream stream(0);
  if (mTcpSocket)
    prepareTcpStream(stream);

  int delay = 0;
  stream << delay;

  // dispatch the stream to the devices
  mRobot->setNeedToWriteUserInputEventAnswer();
  mRobot->dispatchAnswer(stream, false);

  // size management
  int size = streamSizeManagement(stream);

  // write the request
  if (mTcpSocket) {
    mTcpSocket->write(stream.constData(), size);
    mTcpSocket->flush();  // sometimes packets are simply not sent without flushing
  } else {
    mSocket->write(stream.constData(), size);
    mSocket->flush();  // sometimes packets are simply not sent without flushing
  }
}

void WbController::writeAnswer(bool immediateAnswer) {
  if (mRobot == NULL)
    // controller is being destroyed
    return;

  if (mInprocStep) {
    if (immediateAnswer)
      return;
    mHasPendingImmediateAnswer = false;
    for (int i = 0, n = mRobot->deviceCount(); i < n; ++i) {
      if (WbDevice *d = mRobot->device(i))
        d->stepInproc();
    }
    mRobot->inprocResetKeyCursor();
    mProcessingRequest = true;
    const int nextDt = mInprocStep(mInprocCtx, static_cast<int>(mDeltaTimeRequested));
    mProcessingRequest = false;
    if (nextDt < 0) {
      mRequestPending = false;
      mHasBeenTerminatedByItself = true;
      cleanupInproc();
      QMetaObject::invokeMethod(
        this, [this]() { emit hasTerminatedByItself(this); }, Qt::QueuedConnection);
      return;
    }
    const double now = WbSimulationState::instance()->time();
    mDeltaTimeMeasured = now - mRequestTime;
    mDeltaTimeRequested =
      (nextDt > 0) ? static_cast<unsigned int>(nextDt) : static_cast<unsigned int>(WbWorld::instance()->basicTimeStep());
    mRequestTime = now;
    mRequestPending = true;
    return;
  }

  mHasPendingImmediateAnswer = false;

  // prepare stream
  WbDataStream stream(0);
  if (mTcpSocket)
    prepareTcpStream(stream);

  // delay management
  // the time including the controller process time is the
  // time between two answers
  int delay = 0;
  if (!immediateAnswer && mRequestPending) {
    delay = mDeltaTimeMeasured - mDeltaTimeRequested;
    if (delay < 0)
      delay = 0;
  }
  stream << delay;
  // dispatch the stream to the devices
  mRobot->dispatchAnswer(stream);
  if (mRobot->hasImmediateAnswer())
    mRobot->writeImmediateAnswer(stream);

  // size management
  int size = streamSizeManagement(stream);

  // write the request
  if (mTcpSocket) {
    mTcpSocket->write(stream.constData(), size);
    mTcpSocket->flush();  // sometimes packets are simply not sent without flushing
  } else {
    mSocket->write(stream.constData(), size);
    mSocket->flush();  // sometimes packets are simply not sent without flushing
  }

  // reset request time
  if (!immediateAnswer)
    mRequestPending = false;

  // Debug code to see the content of the packet
  // static int id = 0;
  // printArray(buffer, "Answer", id++, true, true);
  WbPerformanceLog *log = WbPerformanceLog::instance();
  if (log)
    log->startMeasure(WbPerformanceLog::CONTROLLER, mName);
}

void WbController::writeImmediateAnswer() {
  if (mInprocStep)
    return;
  if (!isRequestPending() || isIncompleteRequest() || WbControlledWorld::instance()->isExecutingStep()) {
    // mixing immediate messages sent by Webots and the libController could
    // make the simulation hang because of the reception of unexpected messages
    // in order to avoid that the Webots immediate messages are postponed
    mHasPendingImmediateAnswer = true;
    return;
  }

  mHasPendingImmediateAnswer = false;
  if (mRobot == NULL)
    // controller is being destroyed
    return;

  if (!mRobot->hasImmediateAnswer())
    return;

  // prepare stream
  WbDataStream stream(0);
  if (mTcpSocket)
    prepareTcpStream(stream);

  // immediate message
  const int delay = -1;
  stream << delay;

  // dispatch answer
  mRobot->writeImmediateAnswer(stream);

  // size management
  int size = streamSizeManagement(stream);
  assert(size > 8);  // the immediate message shouldn't be empty

  // write the request
  if (mTcpSocket) {
    mTcpSocket->write(stream.constData(), size);
    mTcpSocket->flush();  // sometimes packets are simply not sent without flushing
  } else {
    mSocket->write(stream.constData(), size);
    mSocket->flush();  // sometimes packets are simply not sent without flushing
  }
}

void WbController::prepareTcpStream(WbDataStream &stream) {
  unsigned short nbChunks = 0;
  int dataSize = 0;
  int size = 0;
  unsigned char type = TCP_DATA_TYPE;
  stream << (unsigned short)(nbChunks);
  stream << (int)(dataSize);
  stream << (int)(size);
  stream << (unsigned char)(type);
  stream.mSizePtr = sizeof(unsigned short) + sizeof(int);
  stream.mDataSize = 0;
}

int WbController::streamSizeManagement(WbDataStream &stream) {
  unsigned int size = stream.length();
  if (!mTcpSocket) {
    size += sizeof(int);
    QByteArray baSize;
    for (int i = 0; i != sizeof(size); ++i) {
      baSize.append((char)((size & (0xFFu << (i * 8))) >> (i * 8)));
    }
    stream.prepend(baSize);
  } else {
    int chunkSize = stream.length() - stream.mSizePtr;
    int chunkDataSize = chunkSize - sizeof(int) - sizeof(unsigned char);

    if (chunkDataSize) {
      // increase first char by 1
      stream.increaseNbChunks(1);

      // add size and type information for the data chunk
      WbDataStream newDataMeta;
      unsigned char newDataType = TCP_DATA_TYPE;
      newDataMeta << chunkDataSize << newDataType;
      stream.replace(stream.mSizePtr, sizeof(int) + sizeof(unsigned char), newDataMeta);
      stream.mDataSize += chunkDataSize;
    } else
      stream.remove(stream.mSizePtr, 5);

    size = stream.length();
    WbDataStream dataSize;
    dataSize << stream.mDataSize;
    stream.replace(sizeof(unsigned short), (int)sizeof(int), dataSize);
  }
  return size;
}

// this function matches with the reception of a datagram
// Warning: several Webots packets can be into a datagram, and
// a Webots packet can be splitted into several datagrams
void WbController::readRequest() {
  mProcessingRequest = true;
  if ((mSocket == NULL && mTcpSocket == NULL) || mRobot == NULL)
    return;

  // concat all the data which has not been parsed
  if (mTcpSocket)
    mRequest += mTcpSocket->readAll();
  else
    mRequest += mSocket->readAll();

  const bool needToBlockRegeneration = robot()->supervisor();
  if (needToBlockRegeneration)
    WbTemplateManager::instance()->blockRegeneration(true);

  bool immediateMessagesPending = false;
  bool configureMessagePending = false;
  while (true) {
    const unsigned int requestSize = mRequest.size();
    unsigned int webotsPacketSize = 0;

    // get a webots packet size
    if (requestSize < sizeof(int))
      break;

    QDataStream sizeStream(mRequest);
    sizeStream.setByteOrder(QDataStream::LittleEndian);
    sizeStream >> webotsPacketSize;

    if (webotsPacketSize == 0)
      break;  // could occur when a controller stops itself

    // check if packet is complete
    mIncompleteRequest = (requestSize < webotsPacketSize);
    if (mIncompleteRequest)
      break;

    // create the Webots packet
    const QByteArray webotsPacket = mRequest.left(webotsPacketSize);

    // Debug code to see the content of the packet
    // static int id = 0;
    // printArray(webotsPacket, "Request", id++, true, true);

    // create the stream on the Webots packet
    QDataStream stream(webotsPacket);
    stream.setByteOrder(QDataStream::LittleEndian);

    // read the first int (confirmation of the already readed webotsPacketSize
    unsigned int webotsPacketSizeConfirmation;
    stream >> webotsPacketSizeConfirmation;
    assert(webotsPacketSize == webotsPacketSizeConfirmation);

    // read ms
    immediateMessagesPending = false;  // e.g. supervisor
    if (webotsPacketSize >= 2 * sizeof(int)) {
      unsigned int ms;
      stream >> ms;

      const bool isConfigureMessage = !mRobot->isConfigureDone();

      // dispatch the message
      if (webotsPacketSize > 2 * sizeof(int))
        mRobot->dispatchMessage(stream);

      if (mRobot->isWaitingForUserInputEvent())
        // force the controller buffers flush to make sure eventual instructions are shown
        flushBuffers();

      // store stuff
      immediateMessagesPending = (ms == 0 && !isConfigureMessage);
      if (isConfigureMessage)
        configureMessagePending = true;
      // Do not mark a step request pending during the initial configure handshake:
      // addLocalControllerConnection()/addRemoteControllerConnection() immediately
      // sends the configure writeAnswer() itself. Marking mRequestPending here
      // allows a reentrant step() via requestReceived() to fire writeAnswer()
      // twice and permanently shift the controller IPC framing by one packet.
      if (!immediateMessagesPending && !isConfigureMessage)
        mRequestPending = (webotsPacketSize > 2 * sizeof(int)) || ms > 0;

      if (ms > 0) {
        mDeltaTimeMeasured = WbSimulationState::instance()->time() - mRequestTime;
        mDeltaTimeRequested = ms;
        mRequestTime = WbSimulationState::instance()->time();
      }
    }

    // remove the packet from the request
    mRequest.remove(0, webotsPacketSize);

    if (immediateMessagesPending)
      writeAnswer(true);

    WbControlledWorld::instance()->checkIfReadRequestCompleted();
  }

  WbPerformanceLog *log = WbPerformanceLog::instance();
  if (log && !immediateMessagesPending)
    log->stopMeasure(WbPerformanceLog::CONTROLLER, mName);

  if (needToBlockRegeneration)
    WbTemplateManager::instance()->blockRegeneration(false);

  if (!configureMessagePending)
    emit requestReceived();
  mProcessingRequest = false;
}

void WbController::robotDestroyed() {
  mRobot = NULL;
  WbControlledWorld::instance()->deleteController(this);
}

void WbController::disconnected() {
  if (!mHasBeenTerminatedByItself) {
    if (mSocket) {
      mSocket->deleteLater();
      mSocket = NULL;
    } else if (mTcpSocket) {
      mRobot->removeRemoteExternController();
      mTcpSocket->deleteLater();
      mTcpSocket = NULL;
    }
    mRequestPending = false;
    mProcessingRequest = false;
    mHasPendingImmediateAnswer = false;

    if (mExtern) {
      info(tr("disconnected, waiting for new connection."));
      WbControlledWorld::instance()->externConnection(this, false);
    }
  }
}
