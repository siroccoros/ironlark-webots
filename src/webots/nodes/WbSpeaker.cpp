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

#include "WbSpeaker.hpp"

#include "../../controller/c/messages.h"

#include <QtCore/QDataStream>

#include <cassert>

WbSpeaker::WbSpeaker(WbTokenizer *tokenizer) : WbSolidDevice("Speaker", tokenizer) {
}

WbSpeaker::WbSpeaker(const WbSpeaker &other) : WbSolidDevice(other) {
}

WbSpeaker::WbSpeaker(const WbNode &other) : WbSolidDevice(other) {
}

WbSpeaker::~WbSpeaker() {
}

void WbSpeaker::handleMessage(QDataStream &stream) {
  unsigned char command;
  stream >> command;
  switch (command) {
    case C_SPEAKER_PLAY_SOUND: {
      int numberOfSound = 0;
      stream >> numberOfSound;
      for (int i = 0; i < numberOfSound; ++i) {
        short size = 0, side = 0;
        double volume = 0.0, pitch = 0.0, balance = 0.0;
        unsigned char loopByte = 0;
        int rawLength = 0;
        stream >> size;
        stream.skipRawData(size);
        stream >> volume >> pitch >> balance >> side >> loopByte >> rawLength;
        if (rawLength > 0)
          stream.skipRawData(rawLength);
      }
      return;
    }
    case C_SPEAKER_STOP: {
      short numberOfSound = 0;
      stream >> numberOfSound;
      for (int i = 0; i < numberOfSound; ++i) {
        short size = 0;
        stream >> size;
        stream.skipRawData(size);
      }
      return;
    }
    case C_SPEAKER_SET_ENGINE:
    case C_SPEAKER_SET_LANGUAGE: {
      short size = 0;
      stream >> size;
      stream.skipRawData(size);
      return;
    }
    case C_SPEAKER_SPEAK: {
      short size = 0;
      double volume = 0.0;
      stream >> size;
      stream.skipRawData(size);
      stream >> volume;
      return;
    }
    default:
      assert(0);
  }
}
