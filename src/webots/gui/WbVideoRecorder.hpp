// Ironlark Webots: header-only video recorder stub.
#ifndef WB_VIDEO_RECORDER_HPP
#define WB_VIDEO_RECORDER_HPP

#include <QtCore/QSize>
#include <QtCore/QString>

class WbSimulationView;
class WbMainWindow;

class WbVideoRecorder {
public:
  static WbVideoRecorder *instance() {
    static WbVideoRecorder inst;
    return &inst;
  }
  static void setMainWindow(WbMainWindow *) {}
  static int displayRefresh() { return 40; }
  void setScreenPixelRatio(int) {}
  bool initRecording(WbSimulationView *, double) { return false; }
  bool initRecording(WbSimulationView *, double, const QSize &, int, int = 0, double = 1.0, bool = false,
                     const QString & = "") {
    return false;
  }
  bool isRecording() const { return false; }
  void stopRecording(bool = false) {}
};

#endif
