#pragma once

// NC 解析 Qt 桥：把 src/Nc 多方言解析模块接到 QML 树节点(程序节点自动解析/展示)。
// 文件读取走 QFile(支持 Unicode 路径)，解析仍由 camx::nc::DialectRegistry 完成。

#include <QObject>
#include <QString>
#include <QVariantList>
#include <QVariantMap>

class NcParserBridge : public QObject {
    Q_OBJECT

public:
    explicit NcParserBridge(QObject* parent = nullptr);

    // 解析 NC 文件(自动识别方言;dialectId 非空时强制指定)。失败时 ok=false 且 error 非空。
    // 返回 { ok, error, dialect, dialectName, programName, unit,
    //        blockCount, skipped, unsupported, hasRotaryMotion, warnings }
    Q_INVOKABLE QVariantMap parseFile(const QString& path, const QString& dialectId = QString()) const;

    // 已注册方言列表: [{ id, name, extensions: [...] }]
    Q_INVOKABLE QVariantList dialects() const;
};
