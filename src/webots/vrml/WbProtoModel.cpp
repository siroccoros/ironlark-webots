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

#include "WbProtoModel.hpp"

#include "WbField.hpp"
#include "WbFieldModel.hpp"
#include "WbFileUtil.hpp"
#include "WbLog.hpp"
#include "WbNetwork.hpp"
#include "WbNode.hpp"
#include "WbNodeModel.hpp"
#include "WbNodeReader.hpp"
#include "WbParser.hpp"
#include "WbProtoManager.hpp"
#include "WbProtoTemplateEngine.hpp"
#include "WbStandardPaths.hpp"
#include "WbToken.hpp"
#include "WbTokenizer.hpp"
#include "WbUrl.hpp"
#include "WbValue.hpp"

#include <QtCore/QDir>
#include <QtCore/QFileInfo>
#include <QtCore/QRegularExpression>
#include <QtCore/QStringList>
#include <QtCore/QTemporaryFile>
#include <QtCore/QTextStream>
#include <QtCore/QUrl>

#include <cassert>

static inline bool isIdentChar(QChar c) {
  const ushort u = c.unicode();
  return (u >= 'a' && u <= 'z') || (u >= 'A' && u <= 'Z') || (u >= '0' && u <= '9') || u == '_';
}

static void markTemplateRegeneratorsInSpan(const QString &s, int from, int to, const QVector<WbFieldModel *> &fieldModels) {
  static const QString kFieldsDot = QStringLiteral("fields.");
  int pos = from;
  while (pos < to) {
    const int idx = s.indexOf(kFieldsDot, pos);
    if (idx < 0 || idx >= to)
      break;
    if (idx == from || !isIdentChar(s.at(idx - 1))) {
      const int nameStart = idx + kFieldsDot.size();
      int nameEnd = nameStart;
      while (nameEnd < to && isIdentChar(s.at(nameEnd)))
        ++nameEnd;
      if (nameEnd > nameStart) {
        const QStringView nameView = QStringView(s).mid(nameStart, nameEnd - nameStart);
        for (int i = 0; i < fieldModels.size(); ++i) {
          if (!fieldModels[i]->isTemplateRegenerator() && nameView == fieldModels[i]->name())
            fieldModels[i]->setTemplateRegenerator(true);
        }
      }
      pos = nameEnd;
    } else
      pos = idx + 1;
  }
}

WbProtoModel::WbProtoModel(WbTokenizer *tokenizer, const QString &worldPath, const QString &url, const QString &prefix,
                           QStringList baseTypeList) :
  mTemplate(false),
  mIsDeterministic(true),
  mHasIndirectFieldAccess(false),
  mRefCount(0),
  mAncestorRefCount(0),
  mContentStartingLine(0),
  mDerived(false),
  mAncestorProtoModel(NULL) {
  // nodes in proto parameters or proto body should not be instantiated
  assert(!WbNode::instantiateMode());

  QString baseTypeSlotType;

  mFileVersion = tokenizer->fileVersion();

  mInfo.clear();
  const QString &tokenizerInfo = tokenizer->info();
  if (!tokenizerInfo.isEmpty() && !tokenizerInfo.trimmed().isEmpty()) {
    const QStringList headerInfo = tokenizerInfo.split("\n");  // # comments
    for (int i = 0; i < headerInfo.size(); ++i) {
      if (!headerInfo.at(i).startsWith("tags:") && !headerInfo.at(i).startsWith("license:") &&
          !headerInfo.at(i).startsWith("license url:") && !headerInfo.at(i).startsWith("documentation url:") &&
          !headerInfo.at(i).startsWith("template language:") && !headerInfo.at(i).startsWith("keywords:"))
        mInfo += headerInfo.at(i) + "\n";
    }
    mInfo.chop(1);
  }
  mTags = tokenizer->tags();
  mLicense = tokenizer->license();
  mLicenseUrl = tokenizer->licenseUrl();
  mDocumentationUrl = tokenizer->documentationUrl();
  mIsDeterministic = !mTags.contains("nonDeterministic");
  mHasIndirectFieldAccess = mTags.contains("indirectFieldAccess");

  WbParser parser(tokenizer);
  while (!tokenizer->hasError() && (tokenizer->peekWord() == "EXTERNPROTO" || tokenizer->peekWord() == "IMPORTABLE"))  // consume EXTERNPROTO declarations
    parser.skipExternProto();
  if (tokenizer->hasError())
    return;

  while (tokenizer->hasMoreTokens() && !tokenizer->peekToken()->isEof() && tokenizer->peekWord() != "PROTO")
    tokenizer->nextToken();
  tokenizer->skipToken("PROTO");
  if (tokenizer->hasError() || !tokenizer->hasMoreTokens() || tokenizer->peekToken()->isEof()) {
    tokenizer->setError();
    return;
  }
  mName = tokenizer->nextWord();
  // check recursive definition
  if (baseTypeList.contains(mName)) {
    tokenizer->reportError(tr("Recursive definition of PROTO node '%1' is not supported").arg(baseTypeList.first()));
    tokenizer->setError();
    return;
  }
  // check if PROTO name is not an existing base node name
  if (WbNodeModel::baseModelNames().contains(mName)) {
    tokenizer->reportError(tr("PROTO node '%1' cannot have a base node name").arg(mName));
    tokenizer->setError();
    return;
  }

  mRefCount = 0;
  mAncestorRefCount = 0;

  mPrefix = prefix;
  mUrl = url;

  assert(mUrl.endsWith(".proto", Qt::CaseInsensitive));      // mUrl needs to be the full reference, including file name
  assert(WbUrl::isWeb(mUrl) || QDir::isAbsolutePath(mUrl));  // by this point, all urls must be resolved

  if (!mUrl.endsWith(mName + ".proto", Qt::CaseInsensitive)) {
    tokenizer->reportFileError(tr("'%1' PROTO identifier does not match filename").arg(mName));
    tokenizer->setError();
    return;
  }

  // start proto parameters list
  tokenizer->skipToken("[");
  if (tokenizer->hasError())
    return;

  // read proto parameters
  while (tokenizer->hasMoreTokens() && !tokenizer->peekToken()->isEof() && tokenizer->peekWord() != "]") {
    WbFieldModel *parameter = new WbFieldModel(tokenizer, worldPath);
    if (tokenizer->hasError()) {
      parameter->destroy();
      tokenizer->reportError(tr("Errors when parsing the PROTO parameters"),
                             tokenizer->hasMoreTokens() ? tokenizer->peekToken() : tokenizer->lastToken());
      return;
    }
    // qDebug() << parameter->name() << ((parameter->defaultValue() != NULL) ? parameter->defaultValue()->vrmlTypeName() :
    // "NULL");
    if (findFieldModel(parameter->name())) {
      tokenizer->reportError(tr("Ignoring duplicate '%1' PROTO parameter declaration").arg(parameter->name()),
                             parameter->nameToken());
      parameter->destroy();
    } else {
      parameter->ref();
      mFieldModels.append(parameter);
    }
  }

  tokenizer->skipToken("]");
  if (tokenizer->hasError())
    return;
  tokenizer->skipToken("{");
  if (tokenizer->hasError() || !tokenizer->hasMoreTokens())
    return;

  const WbToken *token = tokenizer->peekToken();
  int contentLine = token->line() - 1;
  mContentStartingLine = contentLine;
  int contentColumn = token->column() - 1;

  const QString &open = WbProtoTemplateEngine::openingToken();
  const QString &close = WbProtoTemplateEngine::closingToken();

  QFile file(diskPath());
  if (file.open(QIODevice::ReadOnly)) {
    for (int i = 0; i < contentLine; i++)
      file.readLine();
    file.read(contentColumn);

    mContent.clear();

    QTextStream in(&file);
    bool insideTemplateStatement = false;
    while (!in.atEnd()) {
      QString line = in.readLine();

      // Remove comments in order to filter out the template statements using VRML comments.
      // Typical cases to support:
      //   #"my string" # my comment
      //   "my string" # my comment
      //   "my string" # my "quoted comment"
      //   "my string with # character" # my comment
      //   "my string with protected \"quote\"." # my comment
      QString lineWithoutComments;
      bool insideDoubleQuotes = false;
      QChar pc;
      for (int i = 0; i < line.size(); ++i) {
        const QChar c = line[i];
        if (c == open[1] && pc == open[0])
          insideTemplateStatement = true;
        else if (c == close[1] && pc == close[0])
          insideTemplateStatement = false;
        else if (c == '"' && pc != '\\')
          insideDoubleQuotes = !insideDoubleQuotes;
        else if (!insideTemplateStatement && c == '#' && !insideDoubleQuotes)
          // ignore VRML comments
          break;
        lineWithoutComments.append(c);
        pc = c;
      }

      mContent += lineWithoutComments + "\n";
    }
    int lastClosingBracket = mContent.lastIndexOf('}');
    if (lastClosingBracket > 0)
      mContent = mContent.left(lastClosingBracket);
    else {
      tokenizer->reportFileError(tr("Bracket issue"));
      tokenizer->setError();
      return;
    }
    file.close();
  }

  // inject the prefix prior to tokenizing the content
  if (!mPrefix.isEmpty() && mPrefix != "webots://")
    mContent.replace(QString("webots://").toUtf8(), mPrefix.toUtf8());

  // read the remaining tokens in order to
  // - determine if it's a template
  // - check which parameter need to regenerate the template instance
  mTemplate = false;
  mAncestorProtoModel = NULL;
  token = NULL;
  const WbToken *previousToken = NULL;
  bool readBaseType = true;
  QStringList sharedParameterNames;
  QString previousRedirectedFieldName;
  bool hasPreviousSlotTypeFieldName = false;
  int insideBrackets = -1;
  if (mHasIndirectFieldAccess) {
    foreach (WbFieldModel *model, mFieldModels)
      model->setTemplateRegenerator(true);
  }
  while (tokenizer->hasMoreTokens()) {
    previousToken = token;
    token = tokenizer->nextToken();

    if (token->isTemplateStatement()) {
      mTemplate = true;

      if (!mHasIndirectFieldAccess) {
        const QString &w = token->word();
        markTemplateRegeneratorsInSpan(w, 0, w.size(), mFieldModels);
      }
    } else if (readBaseType) {
      // read base type
      if (token->word() == "DEF") {
        // skip DEF name
        tokenizer->nextToken();
        // read base type
        token = tokenizer->nextToken();
      }

      mBaseType = token->word();
      mDerived = !WbNodeModel::isBaseModelName(mBaseType);
      mAncestorProtoName = "";
      readBaseType = false;

      if (mDerived) {
        baseTypeList.append(mName);
        WbProtoModel *baseProtoModel = WbProtoManager::instance()->findModel(mBaseType, worldPath, url, baseTypeList);
        mAncestorProtoModel = baseProtoModel;
        bool error = !baseProtoModel;
        if (baseProtoModel) {
          mAncestorProtoName = mBaseType;
          mBaseType = baseProtoModel->baseType();
          QStringList derivedParameterNames = parameterNames();
          QStringList baseParameterNames = baseProtoModel->parameterNames();
          baseTypeSlotType = baseProtoModel->slotType();
          foreach (const QString &derivedName, derivedParameterNames) {
            if (baseParameterNames.contains(derivedName))
              sharedParameterNames.append(derivedName);
          }
        }
        baseTypeList.removeLast();

        if (error) {
          tokenizer->reportError(tr("Errors when parsing the base PROTO"), token);
          tokenizer->setError();
          return;
        }
      }
    } else if (sharedParameterNames.contains(token->word()) && !previousRedirectedFieldName.isEmpty()) {
      // check that derived parameter is only redirected to corresponding base parameter
      // cppcheck-suppress variableScope
      QString parameterName = token->word();
      if (previousRedirectedFieldName != token->word()) {
        tokenizer->reportError(
          tr("Derived and base PROTO can use the same parameter name only if it is linked directly, like '%1 IS %1'")
            .arg(parameterName));
        tokenizer->setError();
        return;
      }
    } else if (token->isString()) {
      const QString &w = token->word();
      if (!mHasIndirectFieldAccess && w.contains(open)) {
        // Zero-regex scan of %< ... >% template spans inside string literals (ignoring quoted segments).
        int p = 0;
        while ((p = w.indexOf(open, p)) >= 0) {
          const int spanStart = p + open.size();
          const int spanEnd = w.indexOf(close, spanStart);
          if (spanEnd < 0)
            break;
          int seg = spanStart;
          bool inQ = false;
          for (int k = spanStart; k <= spanEnd; ++k) {
            if (k == spanEnd || w.at(k) == '"') {
              if (!inQ && k > seg)
                markTemplateRegeneratorsInSpan(w, seg, k, mFieldModels);
              inQ = !inQ;
              seg = k + 1;
            }
          }
          p = spanEnd + close.size();
        }
      }
    }

    if (mSlotType.isEmpty() && mBaseType == "Slot") {
      if (hasPreviousSlotTypeFieldName) {
        if (token->isString())
          mSlotType = token->toString();
        hasPreviousSlotTypeFieldName = false;
      } else if (insideBrackets == 0 && token->word() == "type") {
        hasPreviousSlotTypeFieldName = true;
      } else if (token->word() == "{") {
        ++insideBrackets;
      } else if (token->word() == "}") {
        --insideBrackets;
      }
    }

    if (token->word() == "IS") {
      assert(previousToken);
      previousRedirectedFieldName = previousToken->word();
    } else {
      previousRedirectedFieldName.clear();
    }
  }

  if (mSlotType.isEmpty() && mBaseType == "Slot" && mDerived)
    mSlotType = baseTypeSlotType;

  if (mDocumentationUrl.isEmpty()) {
    const QStringList &bookAndPage = documentationBookAndPage(mBaseType == "Robot", true);
    if (!bookAndPage.isEmpty())
      mDocumentationUrl =
        QString("%1/doc/%2/%3").arg(WbStandardPaths::cyberboticsUrl()).arg(bookAndPage[0]).arg(bookAndPage[1]);
  }
}

WbProtoModel::~WbProtoModel() {
  foreach (const WbFieldModel *model, mFieldModels)
    model->unref();
  mFieldModels.clear();
  releaseTransientParseData();
}

void WbProtoModel::releaseTransientParseData() {
  qDeleteAll(mDeterministicTokenizerMap);
  mDeterministicTokenizerMap.clear();
  qDeleteAll(mDeterministicPrototypeMap);
  mDeterministicPrototypeMap.clear();
}

static bool hasNestedProtoInstance(const WbNode *root) {
  if (!root)
    return false;
  if (root->isProtoInstance())
    return true;
  const QList<WbNode *> subs = root->subNodes(true, true, false);
  for (int i = 0; i < subs.size(); ++i) {
    if (subs[i]->isProtoInstance())
      return true;
  }
  return false;
}

WbNode *WbProtoModel::generateRoot(const QVector<WbField *> &parameters, const QString &worldPath, int uniqueId,
                                   bool *borrowedPrototype) {
  if (borrowedPrototype)
    *borrowedPrototype = false;
  if (mContent.isEmpty())
    return NULL;

  assert(!WbNode::instantiateMode());

  int rootUniqueId = -1;
  QString key;
  QString content;
  bool useStoredTokenizer = false;
  WbTokenizer *activeTokenizer = NULL;
  WbTokenizer localTokenizer;

  bool canUsePrototype = (borrowedPrototype != NULL) && mIsDeterministic && !mDerived && !mContent.contains("context.id");
  if (canUsePrototype) {
    for (int i = 0; i < mFieldModels.size(); ++i) {
      const WbFieldType t = mFieldModels[i]->type();
      if (t == WB_SF_NODE || t == WB_MF_NODE) {
        canUsePrototype = false;
        break;
      }
    }
  }

  if (mTemplate) {
    if (mIsDeterministic) {
      foreach (const WbField *parameter, parameters) {
        if (parameter->isTemplateRegenerator()) {
          QString statement = WbProtoTemplateEngine::convertFieldValueToJavaScriptStatement(parameter);
          key += statement;
        }
      }
      if (canUsePrototype) {
        auto protoIt = mDeterministicPrototypeMap.find(key);
        if (protoIt != mDeterministicPrototypeMap.end() && protoIt.value()) {
          *borrowedPrototype = true;
          return protoIt.value();
        }
      }
      auto tokIt = mDeterministicTokenizerMap.find(key);
      if (tokIt != mDeterministicTokenizerMap.end() && tokIt.value()) {
        activeTokenizer = tokIt.value();
        activeTokenizer->rewind();
        useStoredTokenizer = true;
      }
    }
    if (!useStoredTokenizer) {
      WbProtoTemplateEngine te(mContent);
      rootUniqueId = uniqueId >= 0 ? uniqueId : WbNode::getFreeUniqueId();
      if (!te.generate(name() + ".proto", parameters, mUrl, worldPath, rootUniqueId)) {
        localTokenizer.setErrorOffset(mContentStartingLine);
        localTokenizer.setReferralFile(mUrl);
        localTokenizer.reportFileError(tr("Template engine error: %1").arg(te.error()));
        return NULL;
      }
      content = te.result();
    }
  } else {
    mIsDeterministic = true;
    if (canUsePrototype) {
      auto protoIt = mDeterministicPrototypeMap.find(key);
      if (protoIt != mDeterministicPrototypeMap.end() && protoIt.value()) {
        *borrowedPrototype = true;
        return protoIt.value();
      }
    }
    auto tokIt = mDeterministicTokenizerMap.find(key);
    if (tokIt != mDeterministicTokenizerMap.end() && tokIt.value()) {
      activeTokenizer = tokIt.value();
      activeTokenizer->rewind();
      useStoredTokenizer = true;
    } else
      content = mContent;
  }

  if (!useStoredTokenizer) {
    WbTokenizer *tok = mIsDeterministic ? new WbTokenizer() : &localTokenizer;
    tok->setErrorOffset(mContentStartingLine);
    tok->setReferralFile(mUrl);
    if (tok->tokenizeString(content) > 0) {
      tok->reportFileError(tr("Failed to load due to syntax error(s)"));
      if (mIsDeterministic)
        delete tok;
      return NULL;
    }

    // parse & validate generated PROTO once
    WbParser parser(tok);
    if (!parser.parseProtoBody(worldPath)) {
      if (mIsDeterministic)
        delete tok;
      return NULL;
    }
    tok->rewind();
    if (mIsDeterministic)
      mDeterministicTokenizerMap.insert(key, tok);
    activeTokenizer = tok;
  }

  // read node in a local DEF/USE scope
  WbNode *root = NULL;
  {
    WbNodeReader reader(WbNodeReader::PROTO_MODEL);
    root = reader.readNode(activeTokenizer, worldPath);
  }
  if (activeTokenizer->hasError()) {
    delete root;
    activeTokenizer->reportFileError(tr("Cannot create the '%1' PROTO").arg(mName));
    return NULL;
  }

  if (!root) {
    activeTokenizer->reportFileError(tr("PROTO has unknown base type"));
    return NULL;
  }

  // verifyAliasing only needed on the first parse of this deterministic body!
  if (!useStoredTokenizer) {
    activeTokenizer->setErrorOffset(0);
    verifyAliasing(root, activeTokenizer);
  }

  if (canUsePrototype && !hasNestedProtoInstance(root)) {
    mDeterministicPrototypeMap.insert(key, root);
    *borrowedPrototype = true;
    return root;
  }

  if (mTemplate) {
    if (rootUniqueId >= 0 && rootUniqueId != uniqueId)
      root->setUniqueId(rootUniqueId);
  }

  return root;
}

QStringList WbProtoModel::parentProtoNames() const {
  QStringList parents;
  const WbProtoModel *parentProtoModel = this;
  while ((parentProtoModel = parentProtoModel->ancestorProtoModel()))
    parents << parentProtoModel->name();
  return parents;
}

void WbProtoModel::ref(bool isFromProtoInstanceCreation) {
  mRefCount++;
  if (isFromProtoInstanceCreation)
    mAncestorRefCount++;
}

void WbProtoModel::unref() {
  mRefCount--;
  if (mRefCount < mAncestorRefCount) {
    mAncestorRefCount--;
    if (isDerived() && mAncestorProtoModel)
      mAncestorProtoModel->unref();
  }
  if (mRefCount == 0)
    delete this;
}

void WbProtoModel::destroy() {
  assert(mRefCount == 0);
  delete this;
}

WbFieldModel *WbProtoModel::findFieldModel(const QString &fieldName) const {
  foreach (WbFieldModel *fieldModel, mFieldModels)
    if (fieldModel->name() == fieldName)
      return fieldModel;

  return NULL;  // not found
}

const QString WbProtoModel::projectPath() const {
  QString protoPath = path();

  if (!protoPath.isEmpty()) {
    if (WbUrl::isWeb(protoPath)) {
      const QString pfx = WbUrl::computePrefix(protoPath);
      if (!pfx.isEmpty())
        protoPath.replace(0, pfx.size(), WbStandardPaths::webotsHomePath());
    }
#ifdef __APPLE__
    if (WbFileUtil::isLocatedInInstallationDirectory(protoPath, true))
      protoPath.insert(WbStandardPaths::webotsHomePath().length(), "Contents/");
#endif

    QDir protoProjectDir(protoPath);
    while (protoProjectDir.dirName() != "protos") {
      QString dir = protoProjectDir.path();
      // cd up (we don't use QDir::cdUp() as it doesn't cd up if the upper folder doesn't exist which may happen here)
      dir.chop(protoProjectDir.dirName().size());
      assert(!dir.isEmpty());
      protoProjectDir.setPath(dir);
      if (protoProjectDir.isRoot())
        return QString();
    }
    // cppcheck-suppress ignoredReturnErrorCode
    protoProjectDir.cdUp();
    return protoProjectDir.absolutePath();
  }
  return QString();
}

QStringList WbProtoModel::parameterNames() const {
  QStringList names;
  foreach (const WbFieldModel *fieldModel, mFieldModels)
    names.append(fieldModel->name());
  return names;
}

void WbProtoModel::setIsTemplate(bool value) {
  mTemplate = value;
  if (mTemplate && mIsDeterministic)
    // if ancestor is nonDeterministic this proto can't be either
    mIsDeterministic = mAncestorProtoModel->isDeterministic();
}

void WbProtoModel::verifyNodeAliasing(WbNode *node, WbFieldModel *param, WbTokenizer *tokenizer, bool searchInParameters,
                                      bool &ok) const {
  QVector<WbField *> fields;
  if (searchInParameters)
    fields = node->parameters();
  else
    fields = node->fields();

  // search self
  foreach (const WbField *field, fields) {
    if (field->alias() == param->name()) {
      if (field->type() == param->type())
        ok = true;
      else
        tokenizer->reportError(
          tr("Type mismatch between '%1' PROTO parameter and field '%2'").arg(param->name(), field->name()),
          param->nameToken());
    }
  }

  // recursively search sub nodes
  const QList<WbNode *> &l = node->subNodes(false, !searchInParameters, true);
  foreach (WbNode *subnode, l) {
    if (subnode->isProtoInstance())
      // search only in parameters of sub protos: fields are in sub proto parameter scope
      verifyNodeAliasing(subnode, param, tokenizer, true, ok);
    else
      verifyNodeAliasing(subnode, param, tokenizer, false, ok);
  }
}

// verify that each proto parameter has at least one matching IS parameter
void WbProtoModel::verifyAliasing(WbNode *root, WbTokenizer *tokenizer) const {
  if (!root)
    return;

  foreach (WbFieldModel *param, mFieldModels) {
    if (param->isUnconnected())
      continue;
    bool ok = false;
    verifyNodeAliasing(root, param, tokenizer, isDerived(), ok);
    if (!isTemplate() && !ok)
      tokenizer->reportError(tr("PROTO parameter '%1' has no matching IS field").arg(param->name()), param->nameToken());
  }
}

QStringList WbProtoModel::documentationBookAndPage(bool isRobot, bool skipProtoTag) const {
  QStringList bookAndPage;
  if (isRobot) {
    // check for robot doc
    const QString &nodeName = mName.toLower();

    const QString page("guide/" + nodeName + ".md");
    if (checkIfDocumentationPageExist(page)) {
      bookAndPage << "guide" << nodeName;
      return bookAndPage;
    }
  } else {
    // check for object doc
    const QDir &objectsDir(WbStandardPaths::projectsPath() + "objects");
    QDir dir(projectPath());
    QString directoryName = dir.dirName().replace('_', '-');
    while (!dir.isRoot()) {
      if (dir == objectsDir) {
        const QString page("guide/object-" + directoryName + ".md");
        if (checkIfDocumentationPageExist(page)) {
          bookAndPage << "guide"
                      << "object-" + directoryName;
          return bookAndPage;
        }
        break;
      }
      directoryName = dir.dirName().replace('_', '-');
      if (!dir.cdUp())
        break;
    }
  }
  if (!skipProtoTag) {
    const QString &rawDocumentationUrl = mDocumentationUrl;
    if (!rawDocumentationUrl.isEmpty()) {
      const QStringList &splittedPath = rawDocumentationUrl.split("doc/");
      if (splittedPath.size() == 2) {
        const QString file(splittedPath[1].split('#')[0]);
        const QString page(file + ".md");
        if (checkIfDocumentationPageExist(page)) {
          bookAndPage = file.split('/');
          if (splittedPath[1].contains('#'))
            bookAndPage[1] += '#' + splittedPath[1].split('#')[1];
          return bookAndPage;
        }
      }
    }
  }

  return bookAndPage;  // return empty
}

bool WbProtoModel::checkIfDocumentationPageExist(const QString &page) const {
  bool exist = false;
  QFile file(WbStandardPaths::webotsHomePath() + "docs/list.txt");
  if (!file.open(QIODevice::ReadOnly))
    return false;
  QTextStream in(&file);
  QString line = in.readLine();
  while (!line.isNull()) {
    if (line.contains(page, Qt::CaseSensitive)) {
      exist = true;
      break;
    }
    line = in.readLine();
  }

  file.close();

  return exist;
}

const QString WbProtoModel::diskPath() const {
  if (WbUrl::isWeb(mUrl))
    return WbNetwork::instance()->get(mUrl);

  return mUrl;
}

const QString WbProtoModel::path() const {
  if (WbUrl::isWeb(mUrl))
    return QUrl(mUrl).adjusted(QUrl::RemoveFilename).toString();

  return QFileInfo(mUrl).absolutePath() + "/";
}
