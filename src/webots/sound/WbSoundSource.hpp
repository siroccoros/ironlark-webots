// Ironlark Webots: header-only sound source stub.
#ifndef WB_SOUND_SOURCE_HPP
#define WB_SOUND_SOURCE_HPP

class WbSoundClip;
class WbVector3;

class WbSoundSource {
public:
  WbSoundSource() : mSource(0) {}
  virtual ~WbSoundSource() {}
  bool isPlaying() const { return false; }
  bool isStopped() const { return true; }
  bool isPaused() const { return false; }
  void play() {}
  void stop() {}
  void pause() {}
  void setLooping(bool) {}
  void setSoundClip(const WbSoundClip *) {}
  void setPitch(double) {}
  void setGain(double) {}
  void setPosition(const WbVector3 &) {}
  void setVelocity(const WbVector3 &) {}
  void setDirection(const WbVector3 &) {}

private:
  unsigned int mSource;
};

#endif
