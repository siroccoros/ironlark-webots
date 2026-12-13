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

#include "WbTokenizer.hpp"

#include "WbApplicationInfo.hpp"
#include "WbFileUtil.hpp"
#include "WbLog.hpp"
#include "WbNetwork.hpp"
#include "WbProtoTemplateEngine.hpp"
#include "WbStandardPaths.hpp"
#include "WbToken.hpp"

#include <QtCore/QFile>
#include <QtCore/QStandardPaths>
#include <QtCore/QStringList>
#include <QtCore/QTextStream>

#include <cassert>
#include <charconv>
#include <cmath>
#include <cstring>

static WbVersion cWorldFileVersion;

const WbVersion &WbTokenizer::worldFileVersion() {
  return cWorldFileVersion;
}

WbTokenizer::WbTokenizer() :
  mFileType(UNKNOWN),
  mFileVersion(WbApplicationInfo::version()),
  mStream(NULL),
  mLine(1),
  mColumn(0),
  mTokenLine(1),
  mTokenColumn(-1),
  mIndex(-1),
  mAtEnd(false),
  mErrorOffset(0) {
}

WbTokenizer::~WbTokenizer() {
  clear();
}

void WbTokenizer::clear() {
  mVector.clear();
  mVector.squeeze();
  mTokenPool.clear();
  mIndex = 0;
}

void WbTokenizer::skipToken(const char *expectedWord) {
  if (!hasMoreTokens()) {
    reportError(QObject::tr("Expected '%1' but reached the end of the file").arg(expectedWord), lastToken());
    throw 0;
  }

  const WbToken *token = nextToken();

  if (token->word() != expectedWord) {
    reportError(QObject::tr("Expected '%1' but found '%2'").arg(expectedWord).arg(token->word()), token);
    throw 0;
  }
}

const QString &WbTokenizer::nextWord() {
  return nextToken()->word();
}

WbToken *WbTokenizer::lastToken() const {
  assert(mIndex > 0);
  if (mIndex > 0)
    return mVector[mIndex - 1];
  else
    return NULL;
}

const QString &WbTokenizer::lastWord() const {
  // cppcheck-suppress unassignedVariable
  // cppcheck-suppress variableScope
  static QString emptyWord;
  if (lastToken())
    return lastToken()->word();
  else
    return emptyWord;
}

const QString &WbTokenizer::peekWord() const {
  return peekToken()->word();
}

void WbTokenizer::markTokenStart() {
  mTokenLine = mLine;
  mTokenColumn = mColumn;
}

void WbTokenizer::displayHeaderHelp(const QString &fileName, const QString &headerTag) {
  const WbVersion &v = WbApplicationInfo::version();
  WbLog::info(
    QObject::tr("Please modify the first line of '%1' to \"#%2 %3 utf8\".").arg(fileName).arg(headerTag).arg(v.toString(false)),
    false, WbLog::PARSING);
}

bool WbTokenizer::readFileInfo(bool headerRequired, bool displayWarning, const QString &headerTag, bool isProto) {
  // reset version
  const WbVersion &webotsVersion = WbApplicationInfo::version();
  mFileVersion = webotsVersion;

  // store all the comments into mInfo
  while (true) {
    qint64 savedPos = mStream->pos();
    QString line = readLine();
    if (line.startsWith('#')) {
      line = line.mid(1).trimmed();  // remove '#' and whitespace at the beginning and end
      mInfo.append(line + '\n');
    } else {
      mStream->seek(savedPos);
      mLine--;        // one extra line was read
      mInfo.chop(1);  // remove last '\n'
      break;
    }
  }

  // empty info case
  if (mInfo.isEmpty()) {
    if (headerRequired) {
      WbLog::error(QObject::tr("'%1': error: Missing header.").arg(mFileName), false, WbLog::PARSING);
      displayHeaderHelp(mFileName, headerTag);
      return false;
    } else
      return true;
  }
  // get the first line
  QStringList splittedInfo = mInfo.split('\n');
  QString header = splittedInfo[0];

  // check if the first line is an header

  // matches examples:
  //   "#VRML_SIM R2018a utf8"
  //   "#VRML_SIM V6.0 utf8"
  bool found = mFileVersion.fromString(header, "^VRML_SIM ", " utf8$");

  if (found) {
    if (mFileType == WORLD)
      cWorldFileVersion = mFileVersion;
    // remove the header and trim whitespaces from mInfo
    mInfo.clear();
    for (int i = 1; i < splittedInfo.size(); ++i)
      mInfo.append(splittedInfo[i].trimmed() + '\n');
    mInfo.chop(1);  // remove last '\n'

    if (mFileType == MODEL)
      return true;

    // do a forward compatibility test based on the file and webots versions without the maintenance id
    WbVersion forwardCompatiblityFileVersion = mFileVersion;
    forwardCompatiblityFileVersion.setRevision(0);
    WbVersion forwardCompatiblityWebotsVersion = webotsVersion;
    forwardCompatiblityWebotsVersion.setRevision(0);
    const WbVersion r2021b(2021, 1, 0);
    if (forwardCompatiblityFileVersion > forwardCompatiblityWebotsVersion)
      WbLog::warning(QObject::tr("'%1': This file was created by Webots %2 while you are using Webots %3. "
                                 "Forward compatibility may not work.")
                       .arg(mFileName)
                       .arg(mFileVersion.toString())
                       .arg(webotsVersion.toString()),
                     false, WbLog::PARSING);
    else if (forwardCompatiblityFileVersion < r2021b && forwardCompatiblityWebotsVersion >= r2021b)
      WbLog::warning(
        QObject::tr("'%1': This file was created with Webots %2 while you are using Webots %3. "
                    "You may need to adjust urls for textures and meshes, see details in the change log of Webots R2021b.")
          .arg(mFileName)
          .arg(mFileVersion.toString())
          .arg(webotsVersion.toString()),
        false, WbLog::PARSING);

    return true;
  } else {
    if (headerRequired) {
      WbLog::error(QObject::tr("'%1': Invalid header.").arg(mFileName), false, WbLog::PARSING);
      displayHeaderHelp(mFileName, headerTag);
      return false;
    } else {
      if (displayWarning) {
        WbLog::warning(QObject::tr("'%1': Missing header.").arg(mFileName), false, WbLog::PARSING);
        displayHeaderHelp(mFileName, headerTag);
      }
      return true;
    }
  }
}

bool WbTokenizer::checkFileHeader() {
  switch (mFileType) {
    case WORLD:
      return readFileInfo(true, true, "VRML_SIM");
    case PROTO:
      return readFileInfo(true, true, "VRML_SIM", true);
    case MODEL:
      return readFileInfo(false, false, "VRML");
    default:
      return true;
  }
}

QString WbTokenizer::readLine() {
  mLine++;
  mColumn = 0;
  return mStream->readLine();
}

QChar WbTokenizer::readChar() {
  if (mStream->atEnd()) {
    if (!mAtEnd) {
      mAtEnd = true;
      return '\n';
    }
    throw 0;
  }

  QChar c;
  *mStream >> c;
  mColumn++;

  if (c == '\n') {
    mLine++;
    mColumn = 0;
  }

  return c;
}

void WbTokenizer::skipWhiteSpace() {
  while (WbToken::isSpace(mChar) || mChar == '#') {
    // skip comments
    if (mChar == '#') {
      mChar = readChar();
      while (mChar != '\n')
        mChar = readChar();
    } else
      mChar = readChar();
  }
}

QString WbTokenizer::readWord() {
  skipWhiteSpace();

  QString word;
  word.append(mChar);
  markTokenStart();

  // handle string literals
  if (mChar == '"') {
    mChar = readChar();
    // we must find the closing double quotes
    while (mChar != '"') {
      if (mChar == '\\') {
        mChar = readChar();
        if (mChar == 'n')  // '\n' is allowed to create new line in SFString
          word.append('\\');
        else if (mChar != '\\' && mChar != '"')  // only allowed to escape double quotes and backslash
          reportError(QObject::tr("Invalid escaped character"), mLine, mColumn);
      }
      if (mChar == '\n') {
        reportError(QObject::tr("Unclosed string literal"), mTokenLine, mTokenColumn);
        mChar = '"';
        break;
      }
      word.append(mChar);
      mChar = readChar();
    }
    word.append(mChar);
    mChar = readChar();
    return word;
  }

  const QString &open = WbProtoTemplateEngine::openingToken();
  const QString &close = WbProtoTemplateEngine::closingToken();
  // tokenize template code but skip comments
  if (mChar == open[0]) {
    int nOpen = open.size();

    for (int i = 1; i < nOpen; ++i) {
      mChar = readChar();
      word.append(mChar);
      if (mChar != open[i]) {
        reportError(QObject::tr("Unexpected template statement opening. Expected='%1', Received='%2'").arg(open[i]).arg(mChar),
                    mTokenLine, mTokenColumn);
        return word;
      }
    }

    // skip comments:
    // * single line comment starting with '--'
    // * multi line comment between '--[[' and '--]]'
    int commentCharIndex = 0;  // count consecutive '-' characters
    bool shortComment = false;
    bool longComment = false;
    QChar stringStart = '\0';
    int finalEscapeCharactersCount = 0;
    while (!word.endsWith(close)) {
      mChar = readChar();

      // short or long comment found
      if (stringStart == 0) {  // ignore comment prefix in strings
        if (commentCharIndex == 2) {
          // sequence '--'
          shortComment = !longComment;
          if (longComment && mChar == ']') {
            mChar = readChar();
            if (mChar == ']') {  // sequence '--]]'
              longComment = false;
              mChar = readChar();
            }
          } else if (!longComment && mChar == '[') {
            mChar = readChar();
            if (mChar == '[') {  // sequence '--[['
              longComment = true;
              mChar = readChar();
            }
          }

          if (shortComment) {
            word.remove(-2, 2);  // remove '--'
            if (longComment)
              shortComment = false;
          }
          commentCharIndex = 0;
        }

        if (!shortComment && mChar == '-')
          ++commentCharIndex;
        else
          // count consecutive '-' characters only
          commentCharIndex = 0;
      }

      if (!shortComment && !longComment) {
        if (stringStart == mChar && finalEscapeCharactersCount % 2 == 0)
          stringStart = '\0';
        else if (stringStart == '\0' && (mChar == '\'' || mChar == '\"'))
          stringStart = mChar;
        if (mChar == '\\')
          finalEscapeCharactersCount += 1;
        else
          finalEscapeCharactersCount = 0;
        word.append(mChar);
      }

      if (shortComment && mChar == '\n')
        shortComment = false;
    }
  }

  // handle "[]{}"
  if (WbToken::isPunctuation(mChar)) {
    mChar = readChar();
    return word;
  }

  mChar = readChar();

  while (!WbToken::isSpace(mChar) && !WbToken::isPunctuation(mChar) && mChar != '#') {
    word.append(mChar);
    mChar = readChar();
  }

  return word;
}

static inline bool isFastSpace(unsigned char c) {
  return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == ',' || c == '\v' || c == '\f';
}

static inline bool isFastPunct(unsigned char c) {
  return c == '{' || c == '}' || c == '[' || c == ']';
}

int WbTokenizer::tokenizeBuffer(const char *buf, size_t len, bool parseHeader) {
  clear();
  mLine = 1;
  mColumn = 0;
  mTokenLine = 1;
  mTokenColumn = 1;
  mIndex = 0;

  size_t pos = 0;

  if (parseHeader) {
    const WbVersion &webotsVersion = WbApplicationInfo::version();
    mFileVersion = webotsVersion;
    mInfo.clear();

    // Read leading '#' comment lines
    while (pos < len && buf[pos] == '#') {
      size_t lineStart = pos + 1;
      while (pos < len && buf[pos] != '\n')
        ++pos;
      size_t lineEnd = pos;
      if (lineEnd > lineStart && buf[lineEnd - 1] == '\r')
        --lineEnd;
      if (pos < len && buf[pos] == '\n')
        ++pos;
      ++mLine;
      QString line = QString::fromUtf8(buf + lineStart, static_cast<int>(lineEnd - lineStart)).trimmed();
      mInfo.append(line + '\n');
    }
    if (!mInfo.isEmpty())
      mInfo.chop(1);

    const bool headerRequired = (mFileType == WORLD || mFileType == PROTO);
    const bool displayWarning = headerRequired;
    const char *headerTag = (mFileType == MODEL) ? "VRML" : "VRML_SIM";

    if (mInfo.isEmpty()) {
      if (headerRequired) {
        WbLog::error(QObject::tr("'%1': error: Missing header.").arg(mFileName), false, WbLog::PARSING);
        displayHeaderHelp(mFileName, headerTag);
        return 1;
      }
    } else {
      QStringList splittedInfo = mInfo.split('\n');
      QString header = splittedInfo[0];
      bool found = mFileVersion.fromString(header, "^VRML_SIM ", " utf8$");
      if (found) {
        if (mFileType == WORLD)
          cWorldFileVersion = mFileVersion;
        mInfo.clear();
        for (int i = 1; i < splittedInfo.size(); ++i)
          mInfo.append(splittedInfo[i].trimmed() + '\n');
        if (!mInfo.isEmpty())
          mInfo.chop(1);
        if (mFileType != MODEL) {
          WbVersion fwdFile = mFileVersion;
          fwdFile.setRevision(0);
          WbVersion fwdWb = webotsVersion;
          fwdWb.setRevision(0);
          const WbVersion r2021b(2021, 1, 0);
          if (fwdFile > fwdWb)
            WbLog::warning(QObject::tr("'%1': This file was created by Webots %2 while you are using Webots %3. "
                                       "Forward compatibility may not work.")
                             .arg(mFileName)
                             .arg(mFileVersion.toString())
                             .arg(webotsVersion.toString()),
                           false, WbLog::PARSING);
          else if (fwdFile < r2021b && fwdWb >= r2021b)
            WbLog::warning(
              QObject::tr("'%1': This file was created with Webots %2 while you are using Webots %3. "
                          "You may need to adjust urls for textures and meshes, see details in the change log of Webots R2021b.")
                .arg(mFileName)
                .arg(mFileVersion.toString())
                .arg(webotsVersion.toString()),
              false, WbLog::PARSING);
        }
      } else {
        if (headerRequired) {
          WbLog::error(QObject::tr("'%1': Invalid header.").arg(mFileName), false, WbLog::PARSING);
          displayHeaderHelp(mFileName, headerTag);
          return 1;
        } else if (displayWarning) {
          WbLog::warning(QObject::tr("'%1': Missing header.").arg(mFileName), false, WbLog::PARSING);
          displayHeaderHelp(mFileName, headerTag);
        }
      }
    }
  }

  // Reserve vector pointers cleanly (~1 token per 6 bytes in coordinate-heavy files)
  mVector.reserve(static_cast<int>(len / 6) + 16);

  const QByteArray openUtf8 = WbProtoTemplateEngine::openingToken().toUtf8();
  const QByteArray closeUtf8 = WbProtoTemplateEngine::closingToken().toUtf8();
  const char open0 = openUtf8.isEmpty() ? '\0' : openUtf8[0];

  int errors = 0;
  while (pos < len) {
    // Skip whitespace and '#' comments at raw byte speed
    while (pos < len) {
      unsigned char c = static_cast<unsigned char>(buf[pos]);
      if (c == '#') {
        ++pos;
        while (pos < len && buf[pos] != '\n')
          ++pos;
        if (pos < len) {
          ++pos;
          ++mLine;
          mColumn = 0;
        }
      } else if (isFastSpace(c)) {
        if (c == '\n') {
          ++mLine;
          mColumn = 0;
        } else
          ++mColumn;
        ++pos;
      } else
        break;
    }
    if (pos >= len)
      break;

    const int tokLine = mLine;
    const int tokCol = mColumn + 1;
    const unsigned char c0 = static_cast<unsigned char>(buf[pos]);

    // 1. Single-char punctuation "{}[]"
    if (isFastPunct(c0)) {
      mTokenPool.emplace_back(buf + pos, 1, tokLine, tokCol, WbToken::PUNCTUATION);
      mVector.append(&mTokenPool.back());
      ++pos;
      ++mColumn;
      continue;
    }

    // 2. String literal "..."
    if (c0 == '"') {
      ++pos;
      ++mColumn;
      QByteArray s;
      s.reserve(64);
      s.append('"');
      while (pos < len && buf[pos] != '"') {
        if (buf[pos] == '\\') {
          ++pos;
          ++mColumn;
          if (pos >= len)
            break;
          if (buf[pos] == 'n')
            s.append('\\');
          else if (buf[pos] != '\\' && buf[pos] != '"')
            reportError(QObject::tr("Invalid escaped character"), mLine, mColumn);
        }
        if (buf[pos] == '\n') {
          reportError(QObject::tr("Unclosed string literal"), tokLine, tokCol);
          break;
        }
        s.append(buf[pos]);
        ++pos;
        ++mColumn;
      }
      s.append('"');
      if (pos < len && buf[pos] == '"') {
        ++pos;
        ++mColumn;
      }
      mTokenPool.emplace_back(s.constData(), s.size(), tokLine, tokCol, WbToken::STRING);
      mVector.append(&mTokenPool.back());
      continue;
    }

    // 3. Template statement "%< ... >%"
    if (open0 != '\0' && c0 == static_cast<unsigned char>(open0) && pos + static_cast<size_t>(openUtf8.size()) <= len &&
        memcmp(buf + pos, openUtf8.constData(), openUtf8.size()) == 0) {
      QByteArray t;
      t.append(openUtf8);
      pos += openUtf8.size();
      mColumn += openUtf8.size();
      int commentCharIndex = 0;
      bool shortComment = false;
      bool longComment = false;
      char stringStart = '\0';
      int finalEscapeCount = 0;
      const int closeLen = closeUtf8.size();
      while (pos < len && !(t.size() >= closeLen && memcmp(t.constData() + t.size() - closeLen, closeUtf8.constData(), closeLen) == 0)) {
        char ch = buf[pos++];
        if (ch == '\n') {
          ++mLine;
          mColumn = 0;
        } else
          ++mColumn;
        if (stringStart == '\0') {
          if (commentCharIndex == 2) {
            shortComment = !longComment;
            if (longComment && ch == ']' && pos < len && buf[pos] == ']') {
              longComment = false;
              ++pos;
              ++mColumn;
              commentCharIndex = 0;
              continue;
            } else if (!longComment && ch == '[' && pos < len && buf[pos] == '[') {
              longComment = true;
              ++pos;
              ++mColumn;
              shortComment = false;
              if (t.size() >= 2)
                t.chop(2);
              commentCharIndex = 0;
              continue;
            }
            if (shortComment && t.size() >= 2)
              t.chop(2);
            commentCharIndex = 0;
          }
          if (!shortComment && ch == '-')
            ++commentCharIndex;
          else
            commentCharIndex = 0;
        }
        if (!shortComment && !longComment) {
          if (stringStart == ch && (finalEscapeCount & 1) == 0)
            stringStart = '\0';
          else if (stringStart == '\0' && (ch == '\'' || ch == '"'))
            stringStart = ch;
          finalEscapeCount = (ch == '\\') ? (finalEscapeCount + 1) : 0;
          t.append(ch);
        }
        if (shortComment && ch == '\n')
          shortComment = false;
      }
      mTokenPool.emplace_back(t.constData(), t.size(), tokLine, tokCol, WbToken::TEMPLATE_STATEMENT);
      mVector.append(&mTokenPool.back());
      continue;
    }

    // 4. General word (number, keyword, or identifier)
    const size_t start = pos;
    ++pos;
    ++mColumn;
    while (pos < len) {
      const unsigned char c = static_cast<unsigned char>(buf[pos]);
      if (isFastSpace(c) || isFastPunct(c) || c == '#')
        break;
      ++pos;
      ++mColumn;
    }
    const int wlen = static_cast<int>(pos - start);
    const char *wptr = buf + start;

    WbToken::Type type = WbToken::INVALID;
    double numVal = 0.0;
    if ((c0 >= '0' && c0 <= '9') || c0 == '-' || c0 == '+' || c0 == '.') {
      const char *np = wptr;
      const char *nend = wptr + wlen;
      if (*np == '+')
        ++np;
      if (np < nend) {
        auto res = std::from_chars(np, nend, numVal);
        if (res.ec == std::errc() && res.ptr == nend && std::isfinite(numVal))
          type = WbToken::NUMERIC;
        else {
          // fallback for weird locale/inf/hex edge cases
          QString tmp = QString::fromLatin1(wptr, wlen);
          bool ok = false;
          numVal = tmp.toDouble(&ok);
          type = ok ? WbToken::NUMERIC : WbToken::INVALID;
        }
      } else if (wlen == 1 && c0 == '+') {
        type = WbToken::PUNCTUATION;
      }
    } else if (WbToken::isKeywordUtf8(wptr, wlen)) {
      type = WbToken::KEYWORD;
    } else if (WbToken::isValidIdentifierUtf8(wptr, wlen)) {
      type = WbToken::IDENTIFIER;
    }

    mTokenPool.emplace_back(wptr, wlen, tokLine, tokCol, type, numVal);
    WbToken *tok = &mTokenPool.back();
    mVector.append(tok);
    if (!tok->isValid()) {
      reportError(QObject::tr("Invalid token \"%1\"").arg(tok->word()), tok);
      ++errors;
    }
  }

  mTokenPool.emplace_back(mLine, mColumn);
  mVector.append(&mTokenPool.back());
  return errors;
}

int WbTokenizer::tokenize(const QString &fileName, const QString &prefix) {
  mFileName = fileName;
  mFileType = fileTypeFromFileName(fileName);
  mIndex = 0;

  QFile file(mFileName);
  if (!file.open(QIODevice::ReadOnly)) {
    WbLog::error(QObject::tr("Could not open file: '%1'.").arg(mFileName), false, WbLog::PARSING);
    return 1;
  }

  QByteArray contents = file.readAll();
  if (contents.isEmpty()) {
    WbLog::error(QObject::tr("File is empty: '%1'.").arg(mFileName), false, WbLog::PARSING);
    return 1;
  }
  if (!prefix.isEmpty() && prefix != QLatin1String("webots://"))
    contents.replace("webots://", prefix.toUtf8());

  return tokenizeBuffer(contents.constData(), static_cast<size_t>(contents.size()), true);
}

int WbTokenizer::tokenizeString(const QString &string) {
  mIndex = 0;
  const QByteArray utf8 = string.toUtf8();
  if (utf8.isEmpty()) {
    WbLog::error(QObject::tr("File is empty: '%1'.").arg(mFileName), false, WbLog::PARSING);
    return 1;
  }
  return tokenizeBuffer(utf8.constData(), static_cast<size_t>(utf8.size()), false);
}

const QStringList WbTokenizer::tags() const {
  const QStringList lines = mInfo.split("\n");
  foreach (QString line, lines) {
    line.replace(" ", "");
    if (line.startsWith("tags:")) {
      line.remove("tags:");
      return line.split(",");
    }
  }
  return QStringList();
}

const QString WbTokenizer::license() const {
  const QStringList lines = mInfo.split("\n");
  foreach (QString line, lines) {
    if (line.startsWith("license:")) {
      line.remove("license:");
      return line;
    }
  }
  return QString();
}

const QString WbTokenizer::licenseUrl() const {
  const QStringList lines = mInfo.split("\n");
  foreach (QString line, lines) {
    if (line.startsWith("license url:")) {
      line.remove("license url:");
      return line;
    }
  }
  return QString();
}

const QString WbTokenizer::documentationUrl() const {
  const QStringList lines = mInfo.split("\n");
  foreach (QString line, lines) {
    if (line.startsWith("documentation url:")) {
      line.remove("documentation url:");
      return line.trimmed();
    }
  }
  return QString();
}

const QString WbTokenizer::parent() const {
  const QStringList lines = mInfo.split("\n");
  foreach (QString line, lines) {
    if (line.startsWith("parent:")) {
      line.remove("parent:");
      return line.trimmed();
    }
  }
  return QString();
}

void WbTokenizer::reportError(const QString &message, int line, int column) const {
  const QString prefix = mFileName.isEmpty() ? mReferralFile : mFileName;
  if (prefix.isEmpty())
    WbLog::error(QObject::tr("%1.").arg(message), false, WbLog::PARSING);
  else
    WbLog::error(QObject::tr("'%1':%2:%3: error: %4.").arg(prefix).arg(line + mErrorOffset).arg(column).arg(message), false,
                 WbLog::PARSING);
}

void WbTokenizer::reportError(const QString &message, const WbToken *token) const {
  if (!token)
    token = mVector[mIndex - 1];

  reportError(message, token->line(), token->column());
}

void WbTokenizer::reportFileError(const QString &message) const {
  const QString prefix = mFileName.isEmpty() ? mReferralFile : mFileName;
  WbLog::error(QObject::tr("'%1': error: %2.").arg(prefix, message), false, WbLog::PARSING);
}

WbTokenizer::FileType WbTokenizer::fileTypeFromFileName(const QString &fileName) {
  QString name = fileName;
  if (WbFileUtil::isLocatedInDirectory(fileName, WbStandardPaths::cachedAssetsPath())) {
    // attempting to tokenize a cached file, determine its original format from the ephemeral cache representation
    name = WbNetwork::instance()->getUrlFromEphemeralCache(fileName);
  }

  if (name.endsWith(".wbt", Qt::CaseInsensitive))
    return WORLD;
  else if (name.endsWith(".proto", Qt::CaseInsensitive))
    return PROTO;
  else if (name.endsWith(".wrl", Qt::CaseInsensitive))
    return MODEL;
  else
    return UNKNOWN;
}

void WbTokenizer::skipNode(bool deleteTokens) {
  int startPos = mIndex;
  if (deleteTokens && peekWord() == "{")
    // delete node name
    --startPos;

  // move to next "{"
  while (hasMoreTokens() && nextWord() != "{") {
  }

  if (lastToken()->isEof()) {
    ungetToken();
    return;
  }

  // count the same number of opening and closing braces
  int counter = 1;
  while (counter > 0 && hasMoreTokens()) {
    const QString &word = nextWord();
    if (word == "{")
      counter++;
    else if (word == "}")
      counter--;
  }

  if (deleteTokens) {
    int count = mIndex - startPos;
    mVector.remove(startPos, count);
    mIndex = startPos;
  }
}

void WbTokenizer::skipField(bool deleteTokens) {
  if (!hasMoreTokens()) {
    reportError(QObject::tr("End of file reached while a token is expected"), lastToken());
    throw 0;
  }

  // skip node
  if (peekWord() == "USE" || peekWord() == "IS") {
    if (deleteTokens) {
      --mIndex;
      mVector.remove(mIndex, 3);
    } else {
      nextToken();
      nextToken();
    }
    return;
  }

  // skip node
  if (peekToken()->isIdentifier() || peekWord() == "DEF") {
    skipNode(deleteTokens);
    // remove field name
    --mIndex;
    mVector.remove(mIndex);
    return;
  }

  // skip unknown multiple value
  if (peekWord() == "[") {
    int startPos = mIndex - 1;
    nextToken();
    int counter = 1;
    do {
      const QString &word = nextWord();
      if (word == "[")
        counter++;
      else if (word == "]")
        counter--;
    } while (counter > 0);

    if (deleteTokens) {
      mVector.remove(startPos, mIndex - startPos);
      mIndex = startPos;
    }

    return;
  }

  // skip unknown single value
  int startPos = mIndex - 1;
  while (peekToken()->isNumeric() || peekToken()->isString() || peekToken()->isBoolean())
    nextToken();

  if (deleteTokens) {
    mVector.remove(startPos, mIndex - startPos);
    mIndex = startPos;
  }
}
