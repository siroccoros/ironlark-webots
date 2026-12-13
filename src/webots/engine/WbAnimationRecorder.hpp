// Ironlark Webots: header-only animation recorder stub.
#ifndef WB_ANIMATION_RECORDER_HPP
#define WB_ANIMATION_RECORDER_HPP

#include <QtCore/QString>

class WbNode;

class WbAnimationRecorder {
public:
  static WbAnimationRecorder *instance() {
    static WbAnimationRecorder inst;
    return &inst;
  }
  static bool isInstantiated() { return false; }
  void setStartFromGuiFlag(bool) {}
  void initFromStreamingServer() {}
  QString computeUpdateData(bool = false) { return QString(); }
  void cleanupFromStreamingServer() {}
  void start(const QString &) {}
  void stop() {}
  void propagateNodeAddition(WbNode *) {}
};

#endif
