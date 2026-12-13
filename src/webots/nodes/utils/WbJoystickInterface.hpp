// Ironlark Webots: header-only joystick stub (OIS excised for minimal footprint & fast builds).
#ifndef WB_JOYSTICK_INTERFACE__HPP
#define WB_JOYSTICK_INTERFACE__HPP

#include <QtGui/qwindowdefs.h>
#include <QtCore/QString>

class WbJoystickInterface {
public:
  WbJoystickInterface() : mError("Joystick support disabled in Ironlark Webots.") {}
  virtual ~WbJoystickInterface() {}
  void capture() {}
  bool isButtonPressed(int) const { return false; }
  int axisValue(int) const { return 0; }
  int povValue(int) const { return 0; }
  int numberOfAxes() const { return 0; }
  int numberOfPovs() const { return 0; }
  int numberOfButtons() const { return 0; }
  int numberOfPressedButtons() const { return 0; }
  void releaseButtons() {}
  const QString model() const { return QString(); }
  int updateRate() const { return 50; }
  void addForce(int) {}
  void setAutoCenteringGain(double) {}
  void setResistanceGain(double) {}
  void setConstantForceDuration(double) {}
  void setForceAxis(int) {}
  const QString &initializationError() const { return mError; }
  bool isCorrectlyInitialized() const { return false; }
  bool hasForceFeedback() const { return false; }
  bool supportConstantForceFeedbackEffect() const { return false; }
  bool buttonHasChanged() { return false; }
  bool povHasChanged() { return false; }
  bool axisHasChanged() { return false; }
  void resetButtonHasChanged() {}
  void resetPovHasChanged() {}
  void resetAxisHasChanged() {}
  void step() {}
  static void setWindowHandle(WId) {}

private:
  QString mError;
};

#endif  // WB_JOYSTICK_INTERFACE__HPP
