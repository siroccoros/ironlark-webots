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

#ifndef WB_TOKEN_HPP
#define WB_TOKEN_HPP

#include <QtCore/QString>
#include <cstdint>

class WbToken {
public:
  enum Type : uint8_t { INVALID, STRING, IDENTIFIER, KEYWORD, NUMERIC, PUNCTUATION, TEMPLATE_STATEMENT, END };

  WbToken(const QString &word, int line, int column);
  // Fast zero-overhead constructor from already-classified raw UTF-8 span
  WbToken(const char *data, int len, int line, int column, Type type, double numVal = 0.0);
  // create special END token
  WbToken(int line, int column);
  // copy
  WbToken(const WbToken &other);

  const QString &word() const { return mWord; }

  int line() const { return mLine; }
  int column() const { return mColumn; }

  bool isValid() const { return mType != INVALID; }
  bool isString() const { return mType == STRING; }
  bool isIdentifier() const { return mType == IDENTIFIER; }
  bool isKeyword() const { return mType == KEYWORD; }
  bool isNumeric() const { return mType == NUMERIC; }
  bool isPunctuation() const { return mType == PUNCTUATION; }
  bool isBoolean() const { return mType == KEYWORD && (mWord == QLatin1String("TRUE") || mWord == QLatin1String("FALSE")); }
  bool isTemplateStatement() const { return mType == TEMPLATE_STATEMENT; }
  bool isEof() const { return mType == END; }

  float toFloat() const {
    if (!isNumeric())
      throw 0;
    return static_cast<float>(mNumericValue);
  }
  double toDouble() const {
    if (!isNumeric())
      throw 0;
    return mNumericValue;
  }
  int toInt() const {
    if (!isNumeric())
      throw 0;
    return static_cast<int>(mNumericValue);
  }

  bool toBool() const;
  QString toString() const;
  void setInt(int i);

  static bool isValidIdentifier(const QString &token);
  static bool isValidIdentifierUtf8(const char *data, int len);
  static void makeValidIdentifier(QString &id);
  static bool isKeyword(const QString &word);
  static bool isKeywordUtf8(const char *data, int len);
  static bool isPunctuation(QChar c);
  static bool isSpace(QChar c) { return c.isSpace() || c == ','; }

private:
  int mLine, mColumn;
  double mNumericValue;
  QString mWord;
  Type mType;

  WbToken &operator=(const WbToken &);
  static bool isValidIdentifierChar(const QChar &c, int pos);
};

#endif
