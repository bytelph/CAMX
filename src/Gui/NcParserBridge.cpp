#include "Gui/NcParserBridge.h"

#include "Nc/nc_dialect.h"

#include <QFile>
#include <QFileInfo>
#include <QUrl>

#include <cmath>

namespace {

QString localPath(const QString& path) {
    if (path.startsWith(QStringLiteral("file:"), Qt::CaseInsensitive))
        return QUrl(path).toLocalFile();
    return path;
}

} // namespace

NcParserBridge::NcParserBridge(QObject* parent) : QObject(parent) {}

QVariantMap NcParserBridge::parseFile(const QString& path, const QString& dialectId) const {
    QVariantMap out;
    const QString local = localPath(path);
    QFile file(local);
    if (!file.open(QIODevice::ReadOnly)) {
        out.insert(QStringLiteral("ok"), false);
        out.insert(QStringLiteral("error"),
                   QStringLiteral("无法打开 NC 文件: %1").arg(local));
        return out;
    }
    const QByteArray bytes = file.readAll();
    file.close();

    const std::string text(bytes.constData(), static_cast<std::size_t>(bytes.size()));
    const std::string pathHint = QFileInfo(local).fileName().toStdString();
    const camx::nc::Program program =
        camx::nc::DialectRegistry::instance().parseText(text, pathHint, dialectId.toStdString());

    out.insert(QStringLiteral("ok"), program.ok);
    out.insert(QStringLiteral("error"), QString::fromStdString(program.error));
    out.insert(QStringLiteral("dialect"), QString::fromStdString(program.dialect));
    out.insert(QStringLiteral("dialectName"), QString::fromStdString(program.dialectName));
    out.insert(QStringLiteral("programName"), QString::fromStdString(program.programName));
    out.insert(QStringLiteral("unit"), QString::fromStdString(program.unit));
    out.insert(QStringLiteral("blockCount"), static_cast<int>(program.blocks.size()));
    out.insert(QStringLiteral("skipped"), static_cast<int>(program.skipped));
    out.insert(QStringLiteral("unsupported"), static_cast<int>(program.unsupported));
    bool rotary = false;
    for (const camx::nc::Block& b : program.blocks) {
        for (int k = 3; k < 6; ++k) {
            if (b.hasWord[k] && std::fabs(b.word[k]) > 1e-9) {
                rotary = true;
                break;
            }
        }
        if (rotary) break;
    }
    out.insert(QStringLiteral("hasRotaryMotion"), rotary);
    QVariantList warnings;
    for (const std::string& w : program.warnings)
        warnings.append(QString::fromStdString(w));
    out.insert(QStringLiteral("warnings"), warnings);
    return out;
}

QVariantList NcParserBridge::dialects() const {
    QVariantList list;
    for (const camx::nc::DialectInfo& info :
         camx::nc::DialectRegistry::instance().dialects()) {
        QVariantMap item;
        item.insert(QStringLiteral("id"), QString::fromStdString(info.id));
        item.insert(QStringLiteral("name"), QString::fromStdString(info.displayName));
        QVariantList ext;
        for (const std::string& e : info.extensions)
            ext.append(QString::fromStdString(e));
        item.insert(QStringLiteral("extensions"), ext);
        list.append(item);
    }
    return list;
}
