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

#include "WbTemplateEngine.hpp"

#include "WbLog.hpp"
#include "WbProject.hpp"
#include "WbQjsFile.hpp"
#include "WbStandardPaths.hpp"

#include <QtCore/QDir>
#include <QtCore/QDirIterator>
#include <QtCore/QFile>
#include <QtCore/QFileInfo>
#include <QtCore/QRegularExpression>
#include <QtCore/QSet>
#include <QtCore/QStringList>
#include <QtCore/QTemporaryFile>
#include <QtCore/QTextStream>
#include <QtCore/QVector>
#include <QtQml/QJSEngine>

#include <cassert>

static bool gValidJavaScriptResources = true;
static QString gJavaScriptTemplateFileContent;
static QJSEngine *gSharedJsEngine = NULL;
static QSet<QString> gLoadedBuiltinModules;

static bool loadBuiltinModule(QJSEngine *engine, const QString &fileName, const QString &fullPath) {
  QFile f(fullPath);
  if (!f.open(QIODevice::ReadOnly)) return false;
  QString src = QString::fromUtf8(f.readAll());
  // Convert `import * as alias from './dep.js';` -> `const alias = __wbModules['dep.js'];`
  QRegularExpression reImp(
      "import\\s*\\*\\s*as\\s+([A-Za-z_$][A-Za-z0-9_$]*)\\s+from\\s+['\"](?:\\./)?([^'\"]+)['\"]\\s*;?");
  src.replace(reImp, "const \\1 = __wbModules['\\2'];");
  // Collect exported function names and strip `export `
  QStringList exports;
  QRegularExpression reExp("\\bexport\\s+function\\s+([A-Za-z_$][A-Za-z0-9_$]*)");
  QRegularExpressionMatchIterator it = reExp.globalMatch(src);
  while (it.hasNext())
    exports << it.next().captured(1);
  src.replace(QRegularExpression("\\bexport\\s+function\\s+"), "function ");

  QString wrapped;
  wrapped.reserve(src.size() + 256);
  wrapped += "__wbModules['" + fileName + "'] = (function() { \"use strict\";\n";
  wrapped += src;
  wrapped += "\nreturn { ";
  for (int i = 0; i < exports.size(); ++i) {
    if (i > 0) wrapped += ", ";
    wrapped += exports[i] + ": " + exports[i];
  }
  wrapped += " }; })();";
  QJSValue r = engine->evaluate(wrapped, fileName);
  if (r.isError()) return false;
  gLoadedBuiltinModules.insert(fileName);
  return true;
}

static QJSEngine *sharedJsEngine() {
  if (!gSharedJsEngine) {
    gSharedJsEngine = new QJSEngine();
    WbQjsFile *jsFileObject = new WbQjsFile();
    gSharedJsEngine->globalObject().setProperty("wbfile", gSharedJsEngine->newQObject(jsFileObject));
    gSharedJsEngine->evaluate(
        "var stdout = []; var stderr = []; var __wbModules = Object.create(null);\n"
        "function render(text) { return text; }\n"
        "var console = {\n"
        "  digest: function() {\n"
        "    var out = '';\n"
        "    for (var i = 0; i < arguments.length; ++i)\n"
        "      out += (typeof arguments[i] === 'object') ? JSON.stringify(arguments[i], null, 1) : arguments[i];\n"
        "    return out;\n"
        "  },\n"
        "  log: function() { stdout.push(this.digest.apply(this, arguments)); },\n"
        "  info: function() { stdout.push(this.digest.apply(this, arguments)); },\n"
        "  warn: function() { stdout.push(this.digest.apply(this, arguments)); },\n"
        "  debug: function() { stdout.push(this.digest.apply(this, arguments)); },\n"
        "  error: function() { stderr.push(this.digest.apply(this, arguments)); }\n"
        "};\n");
    // Preload the 6 builtin Webots JS helper modules once in dependency order (zero disk copies, zero cold QJSEngine!).
    const QString modDir = WbStandardPaths::resourcesPath() + "web/wwi/protoVisualizer/templating/modules/webots/";
    const char *ordered[] = {"wbutility.js",  "wbvector2.js", "wbvector3.js",
                             "wbrotation.js", "wbrandom.js",  "wbgeometry.js"};
    for (const char *name : ordered)
      loadBuiltinModule(gSharedJsEngine, QString::fromLatin1(name), modDir + QString::fromLatin1(name));
  }
  return gSharedJsEngine;
}

namespace {
// Note: not the default opening/closing tokens in order to allow
//       VRML comments to comment templates
QString gOpeningToken("%<");  // default: "#{"
QString gClosingToken(">%");  // default: "}#"
};  // namespace

void WbTemplateEngine::initializeJavaScript() {
  // copy JavaScript modules to the temporary directory
  QDirIterator it(WbStandardPaths::resourcesPath() + "web/wwi/protoVisualizer/templating/",
                  QDirIterator::Subdirectories);
  while (it.hasNext()) {
    QDir jsModulesPath(it.next());

    if (jsModulesPath.exists()) {
      QStringList filter("*.js");
      QFileInfoList files = jsModulesPath.entryInfoList(filter, QDir::Files | QDir::NoSymLinks);
      foreach (const QFileInfo &file, files)
        QFile::copy(file.absoluteFilePath(), WbStandardPaths::webotsTmpPath() + file.fileName());
    }
  }

  // load template skeleton only once
  QFile templateFile(WbStandardPaths::webotsTmpPath() + "jsTemplate.js");
  if (!templateFile.open(QIODevice::ReadOnly)) {
    gValidJavaScriptResources = false;
    return;
  }

  gJavaScriptTemplateFileContent = templateFile.readAll();
}

WbTemplateEngine::WbTemplateEngine(const QString &templateContent) : mTemplateContent(templateContent) {}

const QString &WbTemplateEngine::openingToken() {
  return gOpeningToken;
}

const QString &WbTemplateEngine::closingToken() {
  return gClosingToken;
}

QString WbTemplateEngine::escapeString(const QString &string) {
  QString escaped(string);
  return escaped.replace("\\", "\\\\").replace("\n", "\\n").replace("'", "\\'").toUtf8();
}

bool WbTemplateEngine::generate(QHash<QString, QString> tags, const QString &logHeaderName) {
  gOpeningToken = "%<";
  gClosingToken = ">%";

  return generateJavascript(tags, logHeaderName);
}

bool WbTemplateEngine::generateJavascript(QHash<QString, QString> tags, const QString &logHeaderName) {
  mResult.clear();
  mError = "";

  QString initialDir = QDir::currentPath();

  // cd to temporary directory
  bool success = QDir::setCurrent(WbStandardPaths::webotsTmpPath());
  if (!success) {
    mError = tr("Cannot change directory to: '%1'").arg(WbStandardPaths::webotsTmpPath());
    return false;
  }

  // translate mixed proto into pure JavaScript
  QString javaScriptBody = "";
  QString javaScriptImport = "";

  int indexClosingToken = 0;
  int lastIndexClosingToken = -1;
  mTemplateContent = mTemplateContent.toUtf8();
  const QString expressionToken = gOpeningToken + "=";
  while (1) {
    int indexOpeningToken = mTemplateContent.indexOf(gOpeningToken, indexClosingToken);
    if (indexOpeningToken == -1) {  // no more matches
      if (indexClosingToken < mTemplateContent.size()) {
        // what comes after the last closing token is plain vrml
        // note: ___vrml is a local variable to the generateVrml javascript function
        javaScriptBody += "___vrml += render(`" +
                          mTemplateContent.mid(indexClosingToken, mTemplateContent.size() - indexClosingToken) + "`);";
        break;
      }
    }

    indexClosingToken = mTemplateContent.indexOf(gClosingToken, indexOpeningToken);
    if (indexClosingToken == -1) {
      mError = tr("Expected JavaScript closing token '%1' is missing.").arg(gClosingToken);
      return false;
    }

    indexClosingToken = indexClosingToken + gClosingToken.size();  // point after the template token

    if (indexOpeningToken > 0 && lastIndexClosingToken == -1)
      // what comes before the first opening token should be treated as plain vrml
      javaScriptBody += "___vrml += render(`" + mTemplateContent.left(indexOpeningToken) + "`);";

    if (lastIndexClosingToken != -1 && indexOpeningToken - lastIndexClosingToken > 0)
      // what is between the previous closing token and the current opening token should be treated as plain vrml
      javaScriptBody += "___vrml += render(`" +
                        mTemplateContent.mid(lastIndexClosingToken, indexOpeningToken - lastIndexClosingToken) + "`);";

    // anything inbetween the tokens is either an expression or plain JavaScript
    QString statement = mTemplateContent.mid(indexOpeningToken, indexClosingToken - indexOpeningToken);
    // if it starts with '%<=' it's an expression
    if (statement.startsWith(expressionToken)) {
      statement = statement.replace(expressionToken, "").replace(gClosingToken, "");
      javaScriptBody += "___tmp = (" + statement + "); ___vrml += ___tmp;";
    } else {
      // raw javascript snippet, remove the tokens
      javaScriptBody += statement.replace(gOpeningToken, "").replace(gClosingToken, "");
    }

    lastIndexClosingToken = indexClosingToken;
  }

  // extract imports from javaScriptBody, if any
  // QRegularExpression explanation: any statement of the form "import ... from '...' " that ends with a new line or
  // semi-colon
  QRegularExpression reImport("import(.*?from.*?'.*?')[;\n]");
  QRegularExpressionMatchIterator it = reImport.globalMatch(javaScriptBody);
  while (it.hasNext()) {
    const QRegularExpressionMatch match = it.next();
    if (match.hasMatch()) {
      QString statement = match.captured();
      javaScriptBody.replace(statement, "");  // remove it from javaScriptBody

      if (statement.endsWith(";"))
        statement.append("\n");
      else if (statement.endsWith("\n") && statement.at(statement.size() - 2) != QString(";"))
        statement.insert(statement.size() - 2, ";");
      else
        statement.append(";\n");

      javaScriptImport += statement;
    }
  }

  // Fast path: if all imports are preloaded builtin wb*.js modules (or none), evaluate directly in memory on
  // sharedJsEngine().
  QJSEngine *sharedEngine = sharedJsEngine();
  QString inlinedImports;
  bool canUseSharedEngine = true;
  if (!javaScriptImport.isEmpty()) {
    QRegularExpression reBuiltin(
        "^\\s*import\\s*\\*\\s*as\\s+([A-Za-z_$][A-Za-z0-9_$]*)\\s+from\\s+['\"](?:\\./)?([^'\"]+)['\"]\\s*;?\\s*$");
    const QStringList lines = javaScriptImport.split('\n', Qt::SkipEmptyParts);
    for (const QString &ln : lines) {
      const QRegularExpressionMatch m = reBuiltin.match(ln);
      if (m.hasMatch() && gLoadedBuiltinModules.contains(m.captured(2))) {
        inlinedImports += "const " + m.captured(1) + " = __wbModules['" + m.captured(2) + "']; ";
        if (m.captured(2) == "wbrandom.js") inlinedImports += m.captured(1) + ".seed(0); ";
      } else {
        canUseSharedEngine = false;
        break;
      }
    }
  }

  if (canUseSharedEngine) {
    QJSValue jsStdOut = sharedEngine->newArray();
    QJSValue jsStdErr = sharedEngine->newArray();
    sharedEngine->globalObject().setProperty("stdout", jsStdOut);
    sharedEngine->globalObject().setProperty("stderr", jsStdErr);

    QString script;
    script.reserve(inlinedImports.size() + javaScriptBody.size() + tags["context"].size() + tags["fields"].size() +
                   128);
    script += "(function() { \"use strict\"; ";
    script += inlinedImports;
    script += "let ___vrml = ''; let ___tmp; const context = { ";
    script += tags["context"];
    script += " }; const fields = { ";
    script += tags["fields"];
    script += " }; ";
    script += javaScriptBody;
    script += " return ___vrml; })()";

    QJSValue r = sharedEngine->evaluate(script, logHeaderName);
    if (r.isError()) {
      mError = tr("failed to execute JavaScript template: %1").arg(r.property("message").toString());
      QDir::setCurrent(initialDir);
      return false;
    }

    mResult = r.toString().toUtf8();
    for (int i = 0; i < jsStdOut.property("length").toInt(); ++i)
      WbLog::instance()->info(
          QString("'%1': JavaScript output: %2").arg(logHeaderName).arg(jsStdOut.property(i).toString()), false,
          WbLog::PARSING);
    for (int i = 0; i < jsStdErr.property("length").toInt(); ++i)
      WbLog::instance()->error(
          QString("'%1': JavaScript error: %2").arg(logHeaderName).arg(jsStdErr.property(i).toString()), false,
          WbLog::PARSING);
    QDir::setCurrent(initialDir);
    return true;
  }

  // Lazy-init temp module files only if a third-party PROTO imports a non-builtin ES module.
  static bool jsTempFilesInitialized = false;
  if (!jsTempFilesInitialized) {
    initializeJavaScript();
    jsTempFilesInitialized = true;
  }

  // Module import path (needs ES module loader)
  QString javaScriptTemplate = gJavaScriptTemplateFileContent;
  javaScriptTemplate.replace("%import%", javaScriptImport);
  javaScriptTemplate.replace("%context%", tags["context"]);
  javaScriptTemplate.replace("%fields%", tags["fields"]);
  javaScriptTemplate.replace("%body%", javaScriptBody);

  QFile outputFile("jsTemplateFilled.js");
  if (!outputFile.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
    mError = tr("Couldn't write jsTemplateFilled in %1").arg(QDir::currentPath());
    return false;
  }

  QTextStream outputStream(&outputFile);
  outputStream << javaScriptTemplate;
  outputFile.close();

  // create engine and define global space
  QJSEngine engine;
  // create and add file manipulation module
  WbQjsFile *jsFileObject = new WbQjsFile();
  QJSValue jsFile = engine.newQObject(jsFileObject);
  engine.globalObject().setProperty("wbfile", jsFile);
  // add stream holders
  QJSValue jsStdOut = engine.newArray();
  engine.globalObject().setProperty("stdout", jsStdOut);
  QJSValue jsStdErr = engine.newArray();
  engine.globalObject().setProperty("stderr", jsStdErr);
  // import filled template as module
  QJSValue module = engine.importModule("jsTemplateFilled.js");
  if (module.isError()) {
    mError = tr("failed to import JavaScript template: %1").arg(module.property("message").toString());
    return false;
  }

  QJSValue generateVrml = module.property("generateVrml");
  QJSValue r = generateVrml.call();
  if (r.isError()) {
    mError = tr("failed to execute JavaScript template: %1").arg(r.property("message").toString());
    return false;
  }

  mResult = r.toString().toUtf8();

  // display stream messages
  for (int i = 0; i < jsStdOut.property("length").toInt(); ++i)
    WbLog::instance()->info(
        QString("'%1': JavaScript output: %2").arg(logHeaderName).arg(jsStdOut.property(i).toString()), false,
        WbLog::PARSING);

  for (int i = 0; i < jsStdErr.property("length").toInt(); ++i)
    WbLog::instance()->error(
        QString("'%1': JavaScript error: %2").arg(logHeaderName).arg(jsStdErr.property(i).toString()), false,
        WbLog::PARSING);

  // restore initial directory
  QDir::setCurrent(initialDir);

  return true;
}
