#include "Gui/ToolLibraryController.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QMetaType>
#include <QSaveFile>
#include <QStandardPaths>
#include <QString>

#include <cmath>

#include "ToolLib/tool_library.h"

namespace {

using camx::toollib::Assembly;
using camx::toollib::HolderParams;
using camx::toollib::HolderSection;
using camx::toollib::ToolLibrary;
using camx::toollib::ToolParams;

// ---------------- QVariant helpers ----------------
QString strOf(const QVariantMap& m, const char* key) {
    return m.value(QString::fromLatin1(key)).toString();
}

double numOf(const QVariantMap& m, const char* key, double def) {
    const QString k = QString::fromLatin1(key);
    if (!m.contains(k)) return def;
    bool ok = false;
    const double v = m.value(k).toDouble(&ok);
    return ok ? v : def;
}

int intOf(const QVariantMap& m, const char* key, int def) {
    const QString k = QString::fromLatin1(key);
    if (!m.contains(k)) return def;
    bool ok = false;
    const int v = m.value(k).toInt(&ok);
    return ok ? v : def;
}

bool isMap(const QVariant& v) {
    if (!v.isValid()) return false;
    const int t = v.metaType().id();
    return t == QMetaType::QVariantMap || t == QMetaType::QVariantHash;
}

// ---------------- ToolLib → QVariant ----------------
QVariantMap toVariant(const ToolParams& p) {
    QVariantMap m;
    m.insert("id", QString::fromStdString(p.id));
    m.insert("name", QString::fromStdString(p.name));
    m.insert("spec", QString::fromStdString(p.spec));
    m.insert("desc", QString::fromStdString(p.desc));
    m.insert("D", p.D);
    m.insert("R", p.R);
    m.insert("LC", p.LC);
    m.insert("B", p.B);
    m.insert("LT", p.LT);
    m.insert("DB", p.DB);
    m.insert("D1", p.D1);
    m.insert("L1", p.L1);
    m.insert("D2", p.D2);
    m.insert("L2", p.L2);
    m.insert("feed", p.feed);
    m.insert("speed", p.speed);
    m.insert("flutes", p.flutes);
    m.insert("mode", p.mode);
    m.insert("probeFeed", p.probeFeed);
    m.insert("probeFeed2", p.probeFeed2);
    m.insert("probeHead", QString::fromStdString(p.probeHead));
    m.insert("probeHolder", QString::fromStdString(p.probeHolder));
    return m;
}

QVariantMap toVariant(const HolderParams& p) {
    QVariantList sections;
    sections.reserve(static_cast<int>(p.sections.size()));
    for (const HolderSection& s : p.sections) {
        QVariantMap sm;
        sm.insert("D", s.D);
        sm.insert("L", s.L);
        sm.insert("B", s.B);
        sm.insert("R", s.R);
        sections.append(sm);
    }
    QVariantMap m;
    m.insert("id", QString::fromStdString(p.id));
    m.insert("name", QString::fromStdString(p.name));
    m.insert("spec", QString::fromStdString(p.spec));
    m.insert("desc", QString::fromStdString(p.desc));
    m.insert("custom", p.custom);
    m.insert("sections", sections);
    return m;
}

QVariantMap toVariant(const Assembly& a) {
    QVariantMap m;
    m.insert("id", QString::fromStdString(a.id));
    m.insert("number", a.number);
    m.insert("asmId", QString::fromStdString(a.asmId));
    m.insert("asmDesc", QString::fromStdString(a.asmDesc));
    m.insert("clampPoint", QString::fromStdString(a.clampPoint));
    m.insert("expanded", a.expanded);
    m.insert("tool", QString::fromStdString(a.toolLabel));
    m.insert("toolKind", QString::fromStdString(a.toolKind));
    m.insert("toolParams", a.hasTool ? QVariant(toVariant(a.toolParams)) : QVariant());
    m.insert("holder", QString::fromStdString(a.holderLabel));
    m.insert("holderKind", QString::fromStdString(a.holderKind));
    m.insert("holderParams", a.hasHolder ? QVariant(toVariant(a.holderParams)) : QVariant());
    return m;
}

QVariantList toVariantList(const ToolLibrary& lib) {
    QVariantList nodes;
    nodes.reserve(static_cast<int>(lib.assemblies.size()));
    for (const Assembly& a : lib.assemblies)
        nodes.append(toVariant(a));
    return nodes;
}

// ---------------- QVariant → ToolLib ----------------
ToolParams readToolParams(const QVariantMap& m) {
    ToolParams p;
    p.id = strOf(m, "id").toStdString();
    p.name = strOf(m, "name").toStdString();
    p.spec = strOf(m, "spec").toStdString();
    p.desc = strOf(m, "desc").toStdString();
    p.D = numOf(m, "D", p.D);
    p.R = numOf(m, "R", p.R);
    p.LC = numOf(m, "LC", p.LC);
    p.B = numOf(m, "B", p.B);
    p.LT = numOf(m, "LT", p.LT);
    p.DB = numOf(m, "DB", p.DB);
    p.D1 = numOf(m, "D1", p.D1);
    p.L1 = numOf(m, "L1", p.L1);
    p.D2 = numOf(m, "D2", p.D2);
    p.L2 = numOf(m, "L2", p.L2);
    p.feed = numOf(m, "feed", p.feed);
    p.speed = numOf(m, "speed", p.speed);
    p.flutes = intOf(m, "flutes", p.flutes);
    p.mode = intOf(m, "mode", p.mode);
    p.probeFeed = numOf(m, "probeFeed", p.probeFeed);
    p.probeFeed2 = numOf(m, "probeFeed2", p.probeFeed2);
    p.probeHead = strOf(m, "probeHead").toStdString();
    p.probeHolder = strOf(m, "probeHolder").toStdString();
    return p;
}

HolderSection readSection(const QVariantMap& m) {
    HolderSection s;
    s.D = numOf(m, "D", s.D);
    s.L = numOf(m, "L", s.L);
    s.B = numOf(m, "B", s.B);
    s.R = numOf(m, "R", s.R);
    return s;
}

HolderParams readHolderParams(const QVariantMap& m) {
    HolderParams p;
    p.id = strOf(m, "id").toStdString();
    p.name = strOf(m, "name").toStdString();
    p.spec = strOf(m, "spec").toStdString();
    p.desc = strOf(m, "desc").toStdString();
    p.custom = m.value("custom").toBool();
    const QVariantList secs = m.value("sections").toList();
    for (const QVariant& sv : secs)
        if (isMap(sv))
            p.sections.push_back(readSection(sv.toMap()));
    return p;
}

Assembly readAssembly(const QVariantMap& m) {
    Assembly a;
    a.id = strOf(m, "id").toStdString();
    a.number = intOf(m, "number", 0);
    a.asmId = strOf(m, "asmId").toStdString();
    a.asmDesc = strOf(m, "asmDesc").toStdString();
    const QString cp = strOf(m, "clampPoint");
    if (!cp.isEmpty())
        a.clampPoint = cp.toStdString();
    a.expanded = m.value("expanded").toBool();

    const QString tool = strOf(m, "tool");
    a.toolLabel = tool.toStdString();
    a.toolKind = strOf(m, "toolKind").toStdString();
    a.hasTool = !tool.isEmpty();
    if (a.hasTool) {
        const QVariant tpv = m.value("toolParams");
        if (isMap(tpv))
            a.toolParams = readToolParams(tpv.toMap());
        else
            a.toolParams = ToolLibrary::defaultToolParams(a.toolKind, a.toolLabel);
    }

    const QString holder = strOf(m, "holder");
    a.holderLabel = holder.toStdString();
    a.holderKind = strOf(m, "holderKind").toStdString();
    a.hasHolder = !holder.isEmpty();
    if (a.hasHolder) {
        const QVariant hpv = m.value("holderParams");
        if (isMap(hpv))
            a.holderParams = readHolderParams(hpv.toMap());
        else
            a.holderParams = ToolLibrary::defaultHolderParams();
    }

    return a;
}

} // namespace

ToolLibraryController::ToolLibraryController(QObject* parent) : QObject(parent) {}

QString ToolLibraryController::path() const {
    QString dir = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation);
    if (dir.isEmpty())
        dir = QDir::homePath() + "/.camx";
    return dir + "/tool_library.json";
}

QString ToolLibraryController::filePath() const {
    return path();
}

QVariantMap ToolLibraryController::load() {
    ToolLibrary lib;
    QFile f(path());
    bool loaded = false;
    if (f.exists() && f.open(QIODevice::ReadOnly)) {
        const QByteArray bytes = f.readAll();
        f.close();
        // 非空即尝试解析；空文件视为「无数据」，回退示例库。
        if (!bytes.isEmpty()) {
            const std::string text(bytes.constData(), static_cast<size_t>(bytes.size()));
            loaded = lib.fromJson(text);
        }
    }
    if (!loaded)
        lib = ToolLibrary::defaultSeeded();

    QVariantMap out;
    out.insert("assemblies", toVariantList(lib));
    out.insert("equipSeq", lib.equipSeq);
    out.insert("firstRun", !loaded);
    out.insert("filePath", path());
    return out;
}

bool ToolLibraryController::save(const QVariantList& nodes, int equipSeq) {
    ToolLibrary lib;
    lib.equipSeq = equipSeq;
    lib.assemblies.reserve(static_cast<size_t>(nodes.size()));
    for (const QVariant& nv : nodes)
        if (isMap(nv))
            lib.assemblies.push_back(readAssembly(nv.toMap()));
    lib.normalize();

    const std::string text = lib.toJson();

    const QString file = path();
    const QFileInfo info(file);
    if (!QDir().mkpath(info.absolutePath()))
        return false;

    QSaveFile out(file);
    if (!out.open(QIODevice::WriteOnly | QIODevice::Truncate))
        return false;
    if (out.write(text.data(), static_cast<qint64>(text.size())) !=
        static_cast<qint64>(text.size())) {
        out.cancelWriting();
        return false;
    }
    return out.commit();
}

QVariantMap ToolLibraryController::makeDefaultToolParams(const QString& kind,
                                                         const QString& label) {
    const ToolParams p = ToolLibrary::defaultToolParams(kind.toStdString(),
                                                        label.toStdString());
    return toVariant(p);
}

QVariantMap ToolLibraryController::makeDefaultHolderParams() {
    return toVariant(ToolLibrary::defaultHolderParams());
}

QVariantList ToolLibraryController::listProbeHeads() {
    return listProbeStepModels(QStringLiteral("probe_head"));
}

QVariantList ToolLibraryController::listProbeHolders() {
    return listProbeStepModels(QStringLiteral("holder_interface"));
}

// 列出 library/probe_head_lib/<subdir> 下的 .stp/.step 模型（按文件名排序）。
QVariantList ToolLibraryController::listProbeStepModels(const QString& subdir) {
    QVariantList out;
    // 探头座模型目录：编译期由 CMake 注入工程根（CAMX_LIBRARY_DIR），M0 下库目录随源码树。
#ifdef CAMX_LIBRARY_DIR
    const QString dir = QStringLiteral(CAMX_LIBRARY_DIR) + QStringLiteral("/probe_head_lib/") + subdir;
#else
    const QString dir = QCoreApplication::applicationDirPath() + QStringLiteral("/library/probe_head_lib/") + subdir;
#endif
    QDir d(dir);
    const QStringList entries = d.entryList(QStringList() << QStringLiteral("*.stp")
                                                            << QStringLiteral("*.step"),
                                            QDir::Files | QDir::Readable, QDir::Name);
    for (const QString& file : entries) {
        const QString name = QFileInfo(file).completeBaseName();
        QVariantMap m;
        m.insert("name", name);
        m.insert("file", file);
        out.append(m);
    }
    return out;
}
