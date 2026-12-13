// Ironlark Webots: header-only sound clip stub.
#ifndef WB_SOUND_CLIP_HPP
#define WB_SOUND_CLIP_HPP

#include <QtCore/QString>

class QIODevice;
class WbWaveFile;

class WbSoundClip {
public:
  WbSoundClip() : mBuffer(0), mSide(0), mBalance(0.0) {}
  virtual ~WbSoundClip() {}
  const QString &filename() const { return mFilename; }
  int side() const { return mSide; }
  double balance() const { return mBalance; }
  void load(const QString &, const QString &, QIODevice * = nullptr, double = 0.0, int = 0) {}
  void load(const WbWaveFile *) {}
  unsigned int openALBuffer() const { return mBuffer; }

protected:
  QString mFilename;
  unsigned int mBuffer;
  int mSide;
  double mBalance;
};

#endif
