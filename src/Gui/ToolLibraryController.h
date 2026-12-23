#pragma once

// 刀具库 Qt 桥：把 ToolLib 纯 C++ 内核接到 QML。
//   * QVariantList（QML 的 equipNodes）⇄ camx::toollib::ToolLibrary
//   * 全局刀具库文件持久化（%APPDATA%/CAMX/CAMX/tool_library.json，原子写）
// 领域模型 / 默认参数 / JSON 格式都归 src/ToolLib 所有，本类只做适配与落盘。
//
// 注意：刀具库对话框里的「装配列表」是项目数据，由 CamxWindow.projectToolLibrary
// 持有（见 ToolLibraryDialog.qml），**不**经过这里的全局存档；本类当前只用于
// 默认参数工厂，load/save 留给后续「全局刀具库」功能。

#include <QObject>
#include <QVariantList>
#include <QVariantMap>

class ToolLibraryController : public QObject {
    Q_OBJECT

public:
    explicit ToolLibraryController(QObject* parent = nullptr);

    // 读取全局刀具库。文件缺失或损坏时返回内置示例库。
    // 返回 { "assemblies": [...], "equipSeq": N }
    Q_INVOKABLE QVariantMap load();

    // 保存全局刀具库（原子写）。nodes 即 QML 的 equipNodes 数组。
    Q_INVOKABLE bool save(const QVariantList& nodes, int equipSeq);

    // 默认参数工厂（默认值逻辑集中在 ToolLib 内核）。
    Q_INVOKABLE QVariantMap makeDefaultToolParams(const QString& kind, const QString& label);
    Q_INVOKABLE QVariantMap makeDefaultHolderParams();

    // 列出可用的探头座模型（library/probe_head_lib/probe_head/*.stp）：
    // 返回 [{ name:"RMP60", file:"RMP60.stp" }, …]，按文件名排序。
    Q_INVOKABLE QVariantList listProbeHeads();

    // 列出可用的探头接口刀柄模型（library/probe_head_lib/holder_interface/*.stp）：
    // 返回 [{ name:"HSK63A_Renishaw", file:"HSK63A_Renishaw.stp" }, …]，按文件名排序。
    Q_INVOKABLE QVariantList listProbeHolders();

    // 存档文件绝对路径（状态栏 / 调试用）。
    Q_INVOKABLE QString filePath() const;

private:
    QString path() const;
    static QVariantList listProbeStepModels(const QString& subdir);
};
