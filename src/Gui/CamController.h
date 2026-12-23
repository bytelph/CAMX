#pragma once

// CAM Qt 桥：把 CamSession（无 Qt 内核）接到 QML。
//
// 每个 CamxWindow 实例化一个 CamController，因此每个文档窗口拥有独立的项目 / 工序 /
// 模型集合；QML 只负责展示与参数录入，刀路生成、后处理与项目序列化都在 CamSession。

#include <QElapsedTimer>
#include <QObject>
#include <QString>
#include <QTimer>
#include <QUrl>
#include <QVector>
#include <QVariantList>
#include <QVariantMap>

#include "Cam/CamSession.h"
#include "Cam/Toolpath/toolpath.h"

class CamController : public QObject {
    Q_OBJECT

    // 已导入的加工模型：[{ id, name, path }]
    Q_PROPERTY(QVariantList models READ models NOTIFY modelsChanged)
    // 工序列表：[{ id, name, typeName, state, status, generated, segments, length }]
    Q_PROPERTY(QVariantList operations READ operations NOTIFY operationsChanged)
    // 当前选中工序 id（空 = 未选中）
    Q_PROPERTY(QString currentOperationId READ currentOperationId NOTIFY currentOperationChanged)
    // 当前工序全部参数（供参数面板回填）
    Q_PROPERTY(QVariantMap currentOperation READ currentOperation NOTIFY currentOperationChanged)
    // 当前显示刀路：每条折线 { rapid: bool, points: [[x,y,z], …] }
    Q_PROPERTY(QVariantList toolpathGeometry READ toolpathGeometry NOTIFY toolpathChanged)
    // 已解析的 APT/CLS 刀路段：逐段 { kind: "line"|"arc", color:[r,g,b], start/end（圆弧再带 mid） }
    Q_PROPERTY(QVariantList aptToolpathSegments READ aptToolpathSegments NOTIFY aptToolpathChanged)
    // APT/CLS 解析摘要：名称/刀具/段数/直线数/圆弧数/总长/各运动类型计数。
    Q_PROPERTY(QVariantMap aptToolpathSummary READ aptToolpathSummary NOTIFY aptToolpathChanged)
    // 导入 APT 刀路对应的刀具（供视口在刀路上叠加显示刀具模型）：
    // { kind: "flat"|"bull"|"ball"|"drill", params:{D,R,LC,LT,DB}, x, y, z, i, j, k }
    // （x/y/z 为刀尖位置，i/j/k 为刀轴朝向）。
    Q_PROPERTY(QVariantMap aptTool READ aptTool NOTIFY aptToolpathChanged)
    // APT 原文（逐行，供右侧 APT 面板显示；含空行/注释，行号与 parser 的 1-based 行号一致）。
    Q_PROPERTY(QVariantList aptSourceLines READ aptSourceLines NOTIFY aptToolpathChanged)
    // APT 刀路仿真状态：{ running, paused, x, y, z, i, j, k, segmentIndex, lineIndex, progress,
    // elapsed, totalTime, speed, currentFeed, toolVisible }。lineIndex 为 aptSourceLines 的下标
    // （0 起），-1 表示无；progress 0..1；elapsed/totalTime 为加工时长（秒）；speed 为播放倍速；
    // currentFeed 为当前段进给（mm/min，0 = 快速）；x/y/z 为刀尖位置，i/j/k 为当前刀轴朝向
    // （五轴刀路随刀位变化，三轴恒为 +Z）；toolVisible 表示仿真走到调刀（LOAD/TOOL）行后
    // 刀具是否可见（PAINT/TOOL,NOMORE 行起隐藏；未运行时恒 false）。
    Q_PROPERTY(QVariantMap aptSimulation READ aptSimulation NOTIFY aptSimulationChanged)
    // 仿真渐进显示：已完整走过的段数（0..N，视口只显示前 N 段）+ 当前段画到刀具当前位置的
    // 部分段（空 map = 无部分段，即刀具恰好停在段端点）。分段构建、每帧只改可见性 + 重画一段，
    // 避免每帧整体重建刀路对象导致卡顿。
    Q_PROPERTY(int aptRevealFullCount READ aptRevealFullCount NOTIFY aptSimulationChanged)
    Q_PROPERTY(QVariantMap aptRevealPartial READ aptRevealPartial NOTIFY aptSimulationChanged)
    // 最近一次操作结果（状态栏/气泡）
    Q_PROPERTY(QString status READ status NOTIFY statusChanged)

public:
    explicit CamController(QObject* parent = nullptr);

    QVariantList models() const { return m_models; }
    QVariantList operations() const { return m_operations; }
    QString currentOperationId() const { return m_currentId; }
    QVariantMap currentOperation() const;
    QVariantList toolpathGeometry() const { return m_toolpath; }
    QVariantList aptToolpathSegments() const { return m_aptSegments; }
    QVariantMap aptToolpathSummary() const { return m_aptSummary; }
    QVariantMap aptTool() const { return m_aptTool; }
    QVariantList aptSourceLines() const { return m_aptSourceLines; }
    QVariantMap aptSimulation() const { return m_aptSimulation; }
    int aptRevealFullCount() const { return m_aptRevealFullCount; }
    QVariantMap aptRevealPartial() const { return m_aptRevealPartial; }
    QString status() const { return m_status; }

    // —— 模型 ——
    Q_INVOKABLE bool importModel(const QUrl& url);

    // —— 工序：type 为 OperationType 的整数序号 ——
    Q_INVOKABLE QString addOperation(int type);
    Q_INVOKABLE bool removeCurrentOperation();
    Q_INVOKABLE void selectOperation(const QString& id);

    // —— 参数 / 生成 ——
    // 应用参数（不生成）：map 见 applyParameters。
    Q_INVOKABLE void applyParameters(const QVariantMap& values);
    // 应用参数并生成当前工序刀路；失败时 status 返回原因。
    Q_INVOKABLE bool generateWithParameters(const QVariantMap& values);
    Q_INVOKABLE bool generateCurrent();
    Q_INVOKABLE bool generateAll();

    // —— 项目 / NC ——
    Q_INVOKABLE bool saveProject(const QUrl& url);
    Q_INVOKABLE bool openProject(const QUrl& url);
    Q_INVOKABLE bool exportNc(const QUrl& url);

    Q_INVOKABLE void clearToolpath();

    // 解析 APT/CLS 刀路文件（如 reference/path.txt）：成功后填充 aptToolpathSegments /
    // aptToolpathSummary 并发出 aptToolpathChanged；失败仅写 status。
    Q_INVOKABLE bool importAptToolpath(const QUrl& url);

    // —— APT 刀路仿真：刀具沿刀路运动，右侧 APT 面板高亮对应行，刀路渐进显示 ——
    Q_INVOKABLE void startAptSimulation();   // 从头播放（右键菜单「仿真」）
    Q_INVOKABLE void playAptSimulation();    // 播放：未运行则从头，暂停则继续
    Q_INVOKABLE void pauseAptSimulation();   // 暂停（保留当前位置）
    Q_INVOKABLE void stopAptSimulation();    // 停止并回到起点
    Q_INVOKABLE void setAptSimulationSpeed(double multiplier);   // 播放倍速（0.1..20）

signals:
    void modelsChanged();
    void operationsChanged();
    void currentOperationChanged();
    void toolpathChanged();
    void aptToolpathChanged();
    void aptSimulationChanged();
    void statusChanged();

private:
    camx::cam::Operation* currentOperationPtr();
    const camx::cam::Operation* currentOperationPtr() const;
    void refreshLists();
    void rebuildToolpath(const camx::cam::Operation& operation);
    void setStatus(const QString& status);
    void applyParametersTo(camx::cam::Operation& operation, const QVariantMap& values);
    QVariantMap operationSummary(const camx::cam::Operation& operation) const;
    QVariantMap operationDetails(const camx::cam::Operation& operation) const;
    void advanceAptSimulation();
    void updateAptSimulationState();
    QVariantMap partialAptSegment(int index, const camx::cam::Vec3& pos,
                                  double offsetFrac) const;

    camx::cam::CamSession m_session;
    QVariantList m_models;
    QVariantList m_operations;
    QVariantList m_toolpath;
    QVariantList m_aptSegments;
    QVariantMap m_aptSummary;
    QVariantMap m_aptTool;
    QString m_currentId;
    QString m_status;
    int m_toolSequence = 0;

    // —— APT 仿真状态 ——
    QVariantList m_aptSourceLines;      // APT 原文（逐行）
    QVector<int> m_aptSegmentLine;      // 每段对应 APT 行号（1 起）
    std::size_t m_aptStartLine = 0;     // 起始 GOTO 行号（1 起）
    QVector<double> m_aptSegmentLength; // 每段弧长
    QVector<double> m_aptSegmentStart;  // 每段起始累计弧长
    double m_aptTotalLength = 0.0;
    QVector<double> m_aptSegmentTime;       // 每段走时（秒，按该段 FEDRAT 计算；Rapid 无进给时用快速默认值）
    QVector<double> m_aptSegmentStartTime;  // 每段起始累计时间（秒）
    double m_aptTotalTime = 0.0;            // 全程总时间（秒，含调刀/退刀等指令行驻留）
    camx::cam::Toolpath m_aptToolpath;  // 仿真时按弧长取点的原始刀路
    camx::cam::Vec3 m_aptStartToolAxis{0.0, 0.0, 1.0};   // 起始刀位点的刀轴 ijk（首段起点轴）

    // —— APT 行驱动仿真时间轴：调刀(LOAD/TOOL)、隐藏刀具(PAINT/TOOL,NOMORE)等指令行与
    //    运动段按源行号合并成的相位序列（每相位一个起始时间 + 时长 + 刀具显隐状态）。——
    struct AptPhase {
        int lineIndex = -1;       // aptSourceLines 下标（0 起）
        int segIndex = -1;        // 运动段序号（-1 = 指令行：调刀/隐藏刀具）
        int segIndexAfter = 0;    // 该相位开始前已完整走过的运动段数（供渐进显示 fullCount）
        bool showTool = false;    // 指令行：显示刀具（LOAD/TOOL）
        bool hideTool = false;    // 指令行：隐藏刀具（PAINT/TOOL,NOMORE）
        bool toolVisible = false; // 该相位期间刀具是否可见（已计入前面的显隐状态）
        double duration = 0.0;    // 相位时长（秒）：指令行用固定驻留，运动段用 FEDRAT 走时
        double startTime = 0.0;   // 相位累计起始时间（秒）
        double motionDistance = 0.0;  // 该相位开始前已走过的累计弧长（用于进度）
        camx::cam::Vec3 pos{};    // 指令行的静态刀位（运动相位运行时插值，此字段不用于运动）
    };
    QVector<AptPhase> m_aptPhases;

    QTimer* m_aptSimTimer = nullptr;
    QElapsedTimer m_aptSimClock;
    double m_aptSimTime = 0.0;          // 已仿真加工时长（秒，随倍速推进；含指令行驻留）
    bool m_aptSimRunning = false;
    bool m_aptSimPaused = false;        // 暂停（running 保持 true、计时器停掉）
    double m_aptSpeedMultiplier = 1.0;  // 播放倍速
    QVariantMap m_aptSimulation;
    int m_aptRevealFullCount = 0;       // 渐进显示：已完整显示的段数
    QVariantMap m_aptRevealPartial;     // 渐进显示：当前段的部分几何
    QString m_aptOperationId;           // 导入 APT 生成的工序 id（供树节点右键「仿真」识别）
};
