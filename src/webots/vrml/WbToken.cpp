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

#include "WbToken.hpp"

#include "WbProtoTemplateEngine.hpp"

#include <charconv>
#include <cmath>
#include <cstring>

static inline bool isNumericStartChar(char c) {
  return (c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.';
}

static inline bool parseFastDouble(const char *s, int len, double &out) {
  if (len <= 0)
    return false;
  const char *p = s;
  const char *end = s + len;
  if (*p == '+') {
    ++p;
    if (p == end)
      return false;
  }
  auto res = std::from_chars(p, end, out);
  return res.ec == std::errc() && res.ptr == end && std::isfinite(out);
}

WbToken::WbToken(const QString &word, int line, int column) : mLine(line), mColumn(column), mNumericValue(0.0), mWord(word) {
  if (mWord.isEmpty()) {
    mType = INVALID;
    return;
  }
  const QChar w0 = mWord[0];
  if (w0 == '"' && mWord.endsWith('"'))
    mType = STRING;
  else if (w0 == '%' && mWord.startsWith(WbProtoTemplateEngine::openingToken()) &&
           mWord.endsWith(WbProtoTemplateEngine::closingToken()))
    mType = TEMPLATE_STATEMENT;
  else if (w0.unicode() < 128 && isNumericStartChar(static_cast<char>(w0.unicode()))) {
    const QByteArray utf8 = mWord.toUtf8();
    if (parseFastDouble(utf8.constData(), utf8.size(), mNumericValue))
      mType = NUMERIC;
    else {
      bool ok = false;
      mNumericValue = mWord.toDouble(&ok);
      mType = ok ? NUMERIC : (mWord == QLatin1String("+") ? PUNCTUATION : INVALID);
    }
  } else if (isKeyword(mWord))
    mType = KEYWORD;
  else if (isValidIdentifier(mWord))
    mType = IDENTIFIER;
  else if (mWord.length() == 1 && isPunctuation(w0))
    mType = PUNCTUATION;
  else
    mType = INVALID;
}

WbToken::WbToken(const char *data, int len, int line, int column, Type type, double numVal) :
  mLine(line),
  mColumn(column),
  mNumericValue(numVal),
  mWord(type == NUMERIC ? QString() : QString::fromUtf8(data, len)),
  mType(type) {
  // Note: for NUMERIC tokens, callers read toDouble()/toFloat()/toInt() directly from mNumericValue;
  // only populate mWord if a non-numeric fallback ever needs it (handled lazily or for tiny non-numeric tokens).
  if (type == NUMERIC && len <= 0)
    mWord = QString();
  else if (type == NUMERIC) {
    // Keep mWord populated only when token might be printed/checked as string? Wait: WbParser checks peekWord() != "]"
    // and WbToken::word() on numeric tokens only in error messages or skipField. Populate fast Latin1 QString only if short?
    // Actually QString::fromLatin1(data, len) on a 6-byte number is ~8ns and guarantees 100% API compatibility with word()!
    mWord = QString::fromLatin1(data, len);
  }
}

WbToken::WbToken(int line, int column) : mLine(line), mColumn(column), mNumericValue(0.0), mWord(QStringLiteral("end of file")), mType(END) {
}

WbToken::WbToken(const WbToken &other) :
  mLine(other.mLine),
  mColumn(other.mColumn),
  mNumericValue(other.mNumericValue),
  mWord(other.mWord),
  mType(other.mType) {
}

float WbToken::toFloat() const {
  if (!isNumeric())
    throw 0;
  return static_cast<float>(mNumericValue);
}

double WbToken::toDouble() const {
  if (!isNumeric())
    throw 0;
  return mNumericValue;
}

int WbToken::toInt() const {
  if (!isNumeric())
    throw 0;
  return static_cast<int>(mNumericValue);
}

bool WbToken::toBool() const {
  if (!isBoolean())
    throw 0;
  return mWord == QLatin1String("TRUE");
}

QString WbToken::toString() const {
  if (!isString())
    throw 0;
  return mWord.mid(1, mWord.size() - 2);
}

void WbToken::setInt(int i) {
  mNumericValue = static_cast<double>(i);
  mWord.setNum(i);
  mType = NUMERIC;
}

bool WbToken::isKeywordUtf8(const char *s, int len) {
  switch (len) {
    case 2:
      return (s[0] == 'I' && s[1] == 'S') || (s[0] == 'T' && s[1] == 'O');
    case 3:
      return memcmp(s, "DEF", 3) == 0 || memcmp(s, "USE", 3) == 0;
    case 4:
      return memcmp(s, "TRUE", 4) == 0 || memcmp(s, "NULL", 4) == 0;
    case 5:
      return memcmp(s, "field", 5) == 0 || memcmp(s, "PROTO", 5) == 0 || memcmp(s, "FALSE", 5) == 0 ||
             memcmp(s, "ROUTE", 5) == 0;
    case 6:
      return memcmp(s, "MFBool", 6) == 0 || memcmp(s, "SFBool", 6) == 0 || memcmp(s, "MFNode", 6) == 0 ||
             memcmp(s, "SFNode", 6) == 0 || memcmp(s, "MFTime", 6) == 0 || memcmp(s, "SFTime", 6) == 0;
    case 7:
      return memcmp(s, "SFColor", 7) == 0 || memcmp(s, "MFColor", 7) == 0 || memcmp(s, "SFFloat", 7) == 0 ||
             memcmp(s, "MFFloat", 7) == 0 || memcmp(s, "SFInt32", 7) == 0 || memcmp(s, "MFInt32", 7) == 0 ||
             memcmp(s, "SFVec2f", 7) == 0 || memcmp(s, "MFVec2f", 7) == 0 || memcmp(s, "SFVec3f", 7) == 0 ||
             memcmp(s, "MFVec3f", 7) == 0 || memcmp(s, "SFImage", 7) == 0 || memcmp(s, "eventIn", 7) == 0;
    case 8:
      return memcmp(s, "w3dField", 8) == 0 || memcmp(s, "SFString", 8) == 0 || memcmp(s, "MFString", 8) == 0 ||
             memcmp(s, "eventOut", 8) == 0;
    case 10:
      return memcmp(s, "IMPORTABLE", 10) == 0 || memcmp(s, "SFRotation", 10) == 0 || memcmp(s, "MFRotation", 10) == 0;
    case 11:
      return memcmp(s, "EXTERNPROTO", 11) == 0 || memcmp(s, "hiddenField", 11) == 0;
    case 12:
      return memcmp(s, "exposedField", 12) == 0;
    case 15:
      return memcmp(s, "deprecatedField", 15) == 0;
    default:
      return false;
  }
}

bool WbToken::isKeyword(const QString &word) {
  const int len = word.size();
  if (len < 2 || len > 15)
    return false;
  char buf[16];
  const QChar *u = word.constData();
  for (int i = 0; i < len; ++i) {
    const ushort v = u[i].unicode();
    if (v > 127)
      return false;
    buf[i] = static_cast<char>(v);
  }
  return isKeywordUtf8(buf, len);
}

bool WbToken::isValidIdentifierUtf8(const char *data, int len) {
  if (len <= 0)
    return false;
  const unsigned char c0 = static_cast<unsigned char>(data[0]);
  if (c0 >= '0' && c0 <= '9')
    return false;
  for (int i = 0; i < len; ++i) {
    const unsigned char v = static_cast<unsigned char>(data[i]);
    if (v <= 0x20 || v == 0x22 || v == 0x23 || v == 0x27 || v == 0x2c || v == 0x2e || v == 0x5b || v == 0x5c || v == 0x5d ||
        v == 0x7b || v == 0x7d)
      return false;
  }
  return true;
}

bool WbToken::isValidIdentifierChar(const QChar &c, int pos) {
  const ushort v = c.unicode();
  if (v <= 0x20 || v == 0x22 || v == 0x23 || v == 0x27 || v == 0x2c || v == 0x2e || v == 0x5b || v == 0x5c || v == 0x5d ||
      v == 0x7b || v == 0x7d)
    return false;
  if (pos == 0 && v >= 0x30 && v <= 0x39)
    return false;
  return true;
}

bool WbToken::isValidIdentifier(const QString &token) {
  const int len = token.length();
  for (int i = 0; i < len; ++i)
    if (!isValidIdentifierChar(token[i], i))
      return false;
  return len > 0;
}

void WbToken::makeValidIdentifier(QString &id) {
  for (int i = 0; i < id.length(); ++i)
    if (!isValidIdentifierChar(id[i], i))
      id[i] = '_';
}

bool WbToken::isPunctuation(QChar c) {
  const ushort u = c.unicode();
  return u == '{' || u == '}' || u == '[' || u == ']';
}
