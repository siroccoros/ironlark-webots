// Ironlark Webots: header-only sound stub (OpenAL/PicoTTS excised for minimal footprint & fast builds).
#ifndef WB_SOUND_ENGINE_HPP
#define WB_SOUND_ENGINE_HPP

#include <QtCore/QString>

class QIODevice;
class WbWorld;
class WbSoundClip;
class WbSoundSource;

namespace WbSoundEngine {
  inline bool openAL() { return false; }
  inline const QString &device() {
    static const QString empty;
    return empty;
  }
  inline void setWorld(WbWorld *) {}
  inline void setMute(bool) {}
  inline void setVolume(int) {}
  inline void setPause(bool) {}
  inline void updateAfterPhysicsStep() {}
  inline void updateListener() {}
  inline WbSoundSource *createSource() { return nullptr; }
  inline void deleteSource(WbSoundSource *) {}
  inline void stopAllSources() {}
  inline WbSoundClip *sound(const QString &, const QString &, QIODevice * = nullptr, double = 0.0, int = 0) {
    return nullptr;
  }
  inline WbSoundClip *soundFromText(const QString &, const QString &, const QString &) { return nullptr; }
  inline void clearAllMotorSoundSources() {}
  inline void clearAllContactSoundSources() {}
  inline void updateViewpointConnection() {}
};  // namespace WbSoundEngine

#endif
