#pragma once

// 机床仿真控制器(设计 docs/superpowers/specs/2026-12-22-machine-simulation-design.md §6.8)。
//
// 负责:
//   - 扫描/加载 .qmch 机床定义(worker 线程导入 STL 与 XML,回 GUI 线程上传部件网格);
//   - NC / 内置位姿流轨迹构建(worker 线程解析 + 轨迹采样,回 GUI 线程保存样本);
//   - GUI 线程 16 ms 定时器播放/seek,按样本轴值调用 evaluateKinematics 并更新
//     视口部件世界矩阵与刀具位姿;
//   - 外壳/门与刀具显示开关。
//
// 线程模型沿用 SimulationController: generation + cancel 标记,worker 不访问 Qt 对象,
// 结果经 QMetaObject::invokeMethod(this, lambda, Qt::QueuedConnection) 回到 GUI 线程。

#include <QElapsedTimer>
#include <QObject>
#include <QString>
#include <QStringList>
#include <QUrl>

#include <atomic>
#include <cstdint>
#include <memory>
#include <thread>
#include <vector>

#include "Sim/Machine/kinematics.h"
#include "Sim/Machine/machine_definition.h"
#include "Sim/Machine/machine_trajectory.h"
#include "Sim/Machine/qmch_importer.h"

class GraphicsViewport;
class SimulationController;
class QTimer;

class MachineSimulationController : public QObject {
    Q_OBJECT
    Q_PROPERTY(GraphicsViewport* viewport READ viewport WRITE setViewport NOTIFY viewportChanged)
    // 同框对比右侧「普通仿真」视口：理论工件模型同样显示（工件坐标系，单位矩阵位姿）。
    Q_PROPERTY(GraphicsViewport* secondaryViewport READ secondaryViewport
                   WRITE setSecondaryViewport NOTIFY secondaryViewportChanged)
    Q_PROPERTY(QString status READ status NOTIFY statusChanged)
    Q_PROPERTY(QString machineName READ machineName NOTIFY machineNameChanged)
    Q_PROPERTY(QString machineInfo READ machineInfo NOTIFY machineInfoChanged)
    Q_PROPERTY(bool busy READ busy NOTIFY busyChanged)
    Q_PROPERTY(int displayStep READ displayStep NOTIFY displayStepChanged)
    Q_PROPERTY(int totalSteps READ totalSteps NOTIFY totalStepsChanged)
    Q_PROPERTY(bool scrubEnabled READ scrubEnabled NOTIFY scrubEnabledChanged)
    Q_PROPERTY(bool timelinePlaying READ timelinePlaying NOTIFY timelinePlayingChanged)
    Q_PROPERTY(qreal playbackSpeed READ playbackSpeed WRITE setPlaybackSpeed
                   NOTIFY playbackSpeedChanged)
    Q_PROPERTY(bool showEnclosure READ showEnclosure WRITE setShowEnclosure
                   NOTIFY showEnclosureChanged)
    Q_PROPERTY(bool showTool READ showTool WRITE setShowTool NOTIFY showToolChanged)
    Q_PROPERTY(bool showStock READ showStock WRITE setShowStock NOTIFY showStockChanged)
    // 理论工件模型显示开关（仅显示对照，不参与切削）。
    Q_PROPERTY(bool showWorkpiece READ showWorkpiece WRITE setShowWorkpiece
                   NOTIFY showWorkpieceChanged)
    // 机床门开/关状态（工具栏开门按钮；带平滑动画）。
    Q_PROPERTY(bool doorOpen READ doorOpen WRITE setDoorOpen NOTIFY doorOpenChanged)
    // 当前窗口视图是否显示机床（普通仿真模式下隐藏但保留全部状态，不重置）。
    Q_PROPERTY(bool machineVisible READ machineVisible WRITE setMachineVisible
                   NOTIFY machineVisibleChanged)
    // 材料去除（SimulationController）伙伴对象：机床切削仿真复用其 ZMap/Tri-Dexel
    // 内核、分页显示与回放时间轴；机床运动跟随其 displayStep 同步。
    Q_PROPERTY(QObject* cuttingController READ cuttingController WRITE setCuttingController
                   NOTIFY cuttingControllerChanged)

public:
    explicit MachineSimulationController(QObject* parent = nullptr);
    ~MachineSimulationController() override;

    GraphicsViewport* viewport() const { return m_viewport; }
    void setViewport(GraphicsViewport* viewport);
    GraphicsViewport* secondaryViewport() const { return m_secondaryViewport; }
    void setSecondaryViewport(GraphicsViewport* viewport);

    QString status() const { return m_status; }
    QString machineName() const { return m_machineName; }
    QString machineInfo() const { return m_machineInfo; }
    bool busy() const { return m_busy; }
    int displayStep() const;
    int totalSteps() const;
    bool scrubEnabled() const;
    bool timelinePlaying() const;
    qreal playbackSpeed() const;
    void setPlaybackSpeed(qreal speed);
    bool showEnclosure() const { return m_showEnclosure; }
    void setShowEnclosure(bool show);
    bool showTool() const { return m_showTool; }
    void setShowTool(bool show);
    bool showStock() const { return m_showStock; }
    void setShowStock(bool show);
    bool showWorkpiece() const { return m_showWorkpiece; }
    void setShowWorkpiece(bool show);
    bool doorOpen() const { return m_doorOpen; }
    void setDoorOpen(bool open);
    bool machineVisible() const { return m_machineVisible; }
    void setMachineVisible(bool visible);
    QObject* cuttingController() const { return m_cuttingObject; }
    void setCuttingController(QObject* controller);

    Q_INVOKABLE QStringList discoverMachineFiles() const;
    Q_INVOKABLE void loadMachine(const QUrl& qmchUrl);
    Q_INVOKABLE void startNc(const QUrl& ncUrl, double toolLength, double toolDiameter,
                             double offsetX, double offsetY, double offsetZ);
    // NC 模式 + 可选毛坯 STL（工件坐标系显示，随工作台运动）。
    Q_INVOKABLE void startNcWithBlank(const QUrl& ncUrl, const QUrl& blankUrl,
                                      double toolLength, double toolDiameter,
                                      double toolCornerRadius, double offsetX,
                                      double offsetY, double offsetZ);
    Q_INVOKABLE void startDemoPoses(double toolLength, double toolDiameter,
                                    double offsetX, double offsetY, double offsetZ);
    // 内置三轴综合刀路示例（复用既有三轴综合测试的圆/方/三角/直线/下刀刀路）。
    Q_INVOKABLE void startThreeAxisDemoPoses(double toolLength, double toolDiameter,
                                             double offsetX, double offsetY, double offsetZ);
    // 内置示例刀路统一入口(与普通仿真 Ribbon 动作一一对应):
    //   0 五轴位姿示例, 1 三轴综合, 2 三轴双刀, 3 球头下刀,
    //   4 平底刀铣圆, 5 平底刀铣方, 6 平底刀铣三角, 7 五轴 S 件,
    //   8 平底刀铣S线。
    Q_INVOKABLE void startBuiltinDemo(int kind, double toolLength, double toolDiameter,
                                      double offsetX, double offsetY, double offsetZ);
    // 导入理论工件模型 STL（仅显示，与毛坯同工件坐标系）；空 URL 清除。
    Q_INVOKABLE void setWorkpieceModel(const QUrl& url);
    Q_INVOKABLE void play();
    Q_INVOKABLE void pause();
    Q_INVOKABLE void togglePlayback();
    Q_INVOKABLE void seek(int step);
    Q_INVOKABLE void reset();
    Q_INVOKABLE void fitView();
    // 切换到指定轨迹采样步（材料去除仿真进度/回放时间轴驱动机床运动）。
    Q_INVOKABLE void applyDisplayStep(int step);

signals:
    void viewportChanged();
    void secondaryViewportChanged();
    void statusChanged();
    void machineNameChanged();
    void machineInfoChanged();
    void busyChanged();
    void displayStepChanged();
    void totalStepsChanged();
    void scrubEnabledChanged();
    void timelinePlayingChanged();
    void playbackSpeedChanged();
    void showEnclosureChanged();
    void showToolChanged();
    void showStockChanged();
    void showWorkpieceChanged();
    void doorOpenChanged();
    void machineVisibleChanged();
    void cuttingControllerChanged();
    void machineLoaded();
    void trajectoryReady();
    void errorOccurred(const QString& message);

private:
    void applyEnclosureVisibility();
    void applyAxes(const camx::sim::AxisValues& axes);
    void applySample(int index);
    void applyFractionalSample(double sample);
    QElapsedTimer m_motionClock;
    double m_sampleCursor=0.;
    void startTrajectory(int demoSource, const QString& ncPath, const QString& blankPath,
                         double toolLength, double toolDiameter, double toolCornerRadius,
                         const camx::sim::Vec3& offset);
    void onMachineImported(std::uint64_t generation, camx::sim::QmchImportResult result);
    void onTrajectoryFinished(std::uint64_t generation, camx::sim::MachineTrajectory trajectory,
                              double toolLength, double toolDiameter,
                              double toolCornerRadius, const camx::sim::Vec3& offset,
                              std::shared_ptr<std::vector<double>> poseCornerRadius,
                              std::shared_ptr<std::vector<bool>> poseStartsOp);
    void onPlaybackTick();
    void onDoorTick();
    void refreshToolMesh(double cornerRadius);
    camx::sim::Mat4 doorTransformForComponent(int componentIndex) const;
    // 普通仿真时间轴（非机床切削）：由当前刀具位姿逆解机床轴值并驱动整机。
    bool followSimulationPose();
    std::shared_ptr<const camx::sim::TriMesh> makeTipToolMesh(double cornerRadius) const;
    void applyStaticStockVisibility();
    void updateWorkpieceDisplay();
    void setStatus(const QString& text);
    void setMachineName(const QString& text);
    void setMachineInfo(const QString& text);
    void setBusy(bool on);
    void setTimelinePlaying(bool on);
    void clearTrajectory();
    void reportError(const QString& message);

    GraphicsViewport* m_viewport = nullptr;
    GraphicsViewport* m_secondaryViewport = nullptr;
    std::shared_ptr<const camx::sim::QmchImportResult> m_import;
    // 视口部件顺序对应的组件下标(仅含非空网格组件),用于按序生成世界矩阵/可见性向量。
    std::vector<int> m_partComponentIndex;

    std::vector<camx::sim::MachineTrajectorySample> m_samples;
    camx::sim::MachineTopology m_topology = camx::sim::MachineTopology::Unsupported;
    double m_toolLength = 0.0;
    double m_toolDiameter = 12.0;
    camx::sim::Vec3 m_workpieceOffset{0, 0, 0};

    QString m_status;
    QString m_machineName;
    QString m_machineInfo;
    bool m_busy = false;
    int m_displayStep = 0;
    int m_totalSteps = 0;
    bool m_timelinePlaying = false;
    qreal m_playbackSpeed = 1.0;
    bool m_showEnclosure = true;
    bool m_showTool = true;
    bool m_showStock = true;
    std::shared_ptr<const camx::sim::TriMesh> m_pendingStock;
    // 理论工件模型（仅显示对照；reset 不丢弃，重新加载机床后恢复显示）。
    std::shared_ptr<const camx::sim::TriMesh> m_workpieceMesh;
    QString m_workpiecePath;
    bool m_showWorkpiece = true;
    // 切削仿真伙伴（SimulationController）与机床材料去除状态。
    QObject* m_cuttingObject = nullptr;
    SimulationController* m_cutting = nullptr;
    bool m_useCuttingTimeline = false;
    std::vector<double> m_sampleToolCorner; // 各轨迹采样刀具圆角半径(0=平底,D/2=球头)
    double m_currentToolCorner = -1.0;
    bool m_machineVisible = false;
    double m_activeToolLength = 0.0; // 机床运动学使用的主轴到刀尖长度
    bool m_staticStockActive = false; // 是否使用静态毛坯对象（无共享切削页时回退）
    camx::sim::AxisValues m_lastAxes;
    bool m_hasLastAxes = false;
    // 门开合动画
    struct DoorSwing {
        int componentIndex = -1;
        camx::sim::Vec3 translation{0, 0, 0}; // 完全打开时的平移量（沿 X 左右滑开）
    };
    std::vector<DoorSwing> m_doorSwings;
    bool m_doorOpen = false;
    double m_doorProgress = 0.0;
    QElapsedTimer m_doorClock;
    QTimer* m_doorTimer = nullptr;

    QTimer* m_timer = nullptr;
    std::thread m_thread;
    std::atomic<bool> m_cancel{false};
    std::atomic<std::uint64_t> m_generation{0};
};
