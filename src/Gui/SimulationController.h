#pragma once

// GUI 加工仿真控制器(设计 docs/superpowers/specs/2026-12-03-gui-s-demo-design.md)。
//
// 支持六种场景:
//   - 五轴 S 件(球头刀,60 段);
//   - 3 轴双直线测试(平底刀 + 球头刀各切一条直线槽);
//   - 球头刀竖直下刀;
//   - 三轴整圆铣削(平底刀,48 段);
//   - 三轴方形环槽铣削(平底刀,48 段);
//   - 三轴三角环槽铣削(平底刀,36 段)。
// 每窗口一个实例。三轴场景使用 ZMapModel（Z-MAP 高度场）+ ZMapSweepProcessor，
// 四轴/3+2/五轴联动使用 TriDexelModel + MotionSegmentProcessor；两者复用同一
// ChunkManager/分页显示管线（Z-MAP 为 2.5D XY tile key={x,y,0}）。
//
// 线程模型:GUI 线程只读写 Q_PROPERTY 与 GraphicsViewport(通过 queued lambda);
// worker 独占模型 / ChunkManager / 可见网格表。析构先置取消再 join。

#include <QElapsedTimer>
#include <QObject>
#include <QString>
#include <QUrl>
#include <QVariant>

#include <atomic>
#include <cstdint>
#include <map>
#include <memory>
#include <set>
#include <thread>
#include <vector>

#include "Sim/Chunk/chunk.h"
#include "Sim/Chunk/chunk_coord.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Common/simulation_mode.h"
#include "Sim/Demo/three_axis_demo.h"
#include "Sim/Export/chunk_simplify.h"
#include "Sim/Export/mesh_simplify.h"
#include "Sim/Machine/machine_cutting.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/NC/nc_program.h"
namespace camx::playback { struct Preview; class TriHistory; class TriSurface; }
#include "Sim/Render/chunk_page.h"

namespace camx::sim {
class ChunkManager;
class SegmentRebuildPipeline;
struct TriDexelModel;
struct ZMapModel;
} // namespace camx::sim

class GraphicsViewport;
class QTimer;

class SimulationController : public QObject {
    Q_OBJECT
    Q_PROPERTY(GraphicsViewport* viewport READ viewport WRITE setViewport NOTIFY viewportChanged)
    // 同框对比模式右侧普通仿真视口：与主视口共享同一份仿真状态，只是单位装夹矩阵显示。
    Q_PROPERTY(GraphicsViewport* secondaryViewport READ secondaryViewport
                   WRITE setSecondaryViewport NOTIFY secondaryViewportChanged)
    Q_PROPERTY(bool running READ running NOTIFY runningChanged)
    Q_PROPERTY(QString collisionSummary READ collisionSummary NOTIFY collisionChanged)
    Q_PROPERTY(QStringList collisionItems READ collisionItems NOTIFY collisionChanged)
    Q_PROPERTY(QString status READ status NOTIFY statusChanged)
    Q_PROPERTY(qreal progress READ progress NOTIFY progressChanged)
    Q_PROPERTY(int currentStep READ currentStep NOTIFY currentStepChanged)
    Q_PROPERTY(int totalSteps READ totalSteps NOTIFY totalStepsChanged)
    // 当前显示的画面帧序号(0..totalSteps)。运行中跟随进度;拖动进度条时由 seek() 指定。
    Q_PROPERTY(int displayStep READ displayStep NOTIFY displayStepChanged)
    // 是否已有逐段帧缓存可回放(「只显示最终结果」模式下没有中间帧,不可回放)。
    Q_PROPERTY(bool scrubEnabled READ scrubEnabled NOTIFY scrubEnabledChanged)
    // 本次仿真已用实际时间(秒),运行中每 200 ms 刷新一次;结束后保留总用时。
    Q_PROPERTY(qreal elapsedSeconds READ elapsedSeconds NOTIFY elapsedSecondsChanged)
    // 按当前进度估算的剩余秒数;<0 表示暂不可估算(未开始或已完成)。
    Q_PROPERTY(qreal remainingSeconds READ remainingSeconds NOTIFY remainingSecondsChanged)
    // Dexel 采样步长(mm):越小精度越高、越慢。变更在下次 runS() 生效。
    Q_PROPERTY(qreal ncCutTolerance MEMBER m_ncCutTolerance NOTIFY ncCutToleranceChanged)
    Q_PROPERTY(QString ncPrecisionReport READ ncPrecisionReport NOTIFY ncPrecisionReportChanged)
    Q_PROPERTY(qreal dexelStep READ dexelStep WRITE setDexelStep NOTIFY dexelStepChanged)
    // true: 只显示最终结果(运行中不刷新中间帧,结束时一次重建/显示);
    // false: 逐段动画。变更在下次 runS() 生效。
    Q_PROPERTY(bool finalOnly READ finalOnly WRITE setFinalOnly NOTIFY finalOnlyChanged)
    // true: 显示刀具沿 S 刀路的半透明扫掠体(可透过毛坯看到)。
    // 已有缓存时立即显示/隐藏;否则在下次运行开始时构建。
    Q_PROPERTY(bool showSweptVolume READ showSweptVolume WRITE setShowSweptVolume
                   NOTIFY showSweptVolumeChanged)
    // true: 视口显示仿真刀具；false: 隐藏。立即生效，不改变仿真计算。
    Q_PROPERTY(bool showTool READ showTool WRITE setShowTool NOTIFY showToolChanged)
    // 三轴仿真数据模型（下拉选择）：0 = 2.5D Z-MAP，1 = Tri-Dexel；五轴固定 Tri-Dexel。
    // 变更在下次运行仿真时生效。
    Q_PROPERTY(int threeAxisModel READ threeAxisModel WRITE setThreeAxisModel
                   NOTIFY threeAxisModelChanged)
    // 动画/面片更新播放速度（0.02..1.0，1.0 = 最大速度；只影响显示节奏，不影响仿真数据计算）。
    Q_PROPERTY(bool ncAnimation READ ncAnimation NOTIFY scrubEnabledChanged)
    Q_PROPERTY(bool feedPlayback MEMBER m_feedPlayback NOTIFY playbackOptionsChanged)
    Q_PROPERTY(bool pauseOnContact MEMBER m_pauseOnContact NOTIFY playbackOptionsChanged)
    Q_PROPERTY(bool followingLive READ followingLive NOTIFY timelinePlayingChanged)
    Q_PROPERTY(bool timelinePlaying READ timelinePlaying NOTIFY timelinePlayingChanged)
    Q_PROPERTY(qreal playbackSpeed READ playbackSpeed WRITE setPlaybackSpeed
                   NOTIFY playbackSpeedChanged)
    // —— 最终毛坯网格简化 / STL 导出 ——
    Q_PROPERTY(bool exportBusy READ exportBusy NOTIFY exportBusyChanged)
    Q_PROPERTY(bool exportReady READ exportReady NOTIFY exportReadyChanged)
    Q_PROPERTY(QString exportStatus READ exportStatus NOTIFY exportStatusChanged)
    // 简化容限(mm)：0 = 自动（按有效采样步长）。在简化任务启动时采样；
    // 修改后不影响已启动/已缓存结果，下次仿真生效。
    Q_PROPERTY(qreal exportToleranceMm READ exportToleranceMm WRITE setExportToleranceMm
                   NOTIFY exportToleranceMmChanged)

public:
    explicit SimulationController(QObject* parent = nullptr);
    ~SimulationController() override;

    GraphicsViewport* viewport() const { return m_viewport; }
    void setViewport(GraphicsViewport* viewport);
    GraphicsViewport* secondaryViewport() const { return m_secondaryViewport; }
    void setSecondaryViewport(GraphicsViewport* viewport);
    // 显示/隐藏毛坯（共享状态，同步到所有视口）。
    Q_INVOKABLE void setStockVisible(bool on);
    bool stockVisible() const { return m_simStockVisible; }
    // 当前时间轴是否由机床切削仿真持有；否则（普通仿真）机床视图由当前刀具位姿逆解跟随。
    bool ncAnimation() const { return !m_path.empty() || !m_machinePoses.empty(); }
    bool machineCutting() const { return m_machineCutting; }
    bool hasToolPose() const { return m_hasToolPose; }
    camx::sim::ToolPose currentToolPose() const { return m_currentToolPose; }
    // 当前刀具显示网格总高度（刀尖到刀柄顶部），机床逆解用作主轴到刀尖长度。
    double currentToolLength() const { return m_currentToolLength; }

    bool running() const { return m_running; }
    QString status() const { return m_status; }
    qreal progress() const { return m_progress; }
    int currentStep() const { return m_currentStep; }
    int totalSteps() const { return m_totalSteps; }
    int displayStep() const { return m_displayStep; }
    bool scrubEnabled() const {
        if (!m_timelineReady) return false;
        return m_timelineMode == TimelineMode::Pages ? m_pageScrubFrames.size() > 1
                                                     : m_scrubFrames.size() > 1;
    }
    qreal elapsedSeconds() const { return m_elapsedSeconds; }
    qreal remainingSeconds() const { return m_remainingSeconds; }
    QString collisionSummary() const { return m_collisionSummary; }
    QStringList collisionItems() const { return m_collisionItems; }
    Q_INVOKABLE void configureCollision(const QUrl& fixture, const QVariantList& assemblies,
                                       bool enabled, bool machine, double cuttingLength);
    Q_INVOKABLE void showCollision(int index);
    const camx::sim::CollisionOptions& collisionOptions() const { return m_collisionOptions; }
    QString ncPrecisionReport() const { return m_ncPrecisionReport; }
    qreal dexelStep() const { return m_dexelStep; }
    void setDexelStep(qreal step);
    bool finalOnly() const { return m_finalOnly; }
    void setFinalOnly(bool on);
    bool showSweptVolume() const { return m_showSweptVolume; }
    void setShowSweptVolume(bool on);
    bool showTool() const { return m_showTool; }
    void setShowTool(bool on);
    int threeAxisModel() const { return static_cast<int>(m_threeAxisModel); }
    void setThreeAxisModel(int kind);
    bool timelinePlaying() const { return m_timelinePlaying; }
    bool followingLive() const { return ncAnimation() && m_running && !m_finalOnly && !m_seeking; }
    qreal playbackSpeed() const { return m_playbackSpeed; }
    void setPlaybackSpeed(qreal speed);
    bool exportBusy() const { return m_exportJobRunning; }
    bool exportReady() const { return m_exportResultReady; }
    QString exportStatus() const { return m_exportStatus; }
    qreal exportToleranceMm() const { return m_exportToleranceMm; }
    void setExportToleranceMm(qreal mm);

    // 启动真五轴 S 件仿真(若已有 worker 在跑则忽略)。
    Q_INVOKABLE void runS();
    // 启动 3 轴双直线测试:Φ6 平底刀与 Φ6 球头刀各切一条直线槽。
    Q_INVOKABLE void run3AxisDemo();
    // 启动球头刀转孔(螺旋下刀)测试:Φ6 球头刀沿半径 2 的圆周下刀 3 圈。
    Q_INVOKABLE void runBallHoleDemo();
    // 启动三轴整圆铣削测试:Φ6 平底刀沿半径 15 的整圆走一圈,切深 2 mm。
    Q_INVOKABLE void runFlatCircleDemo();
    // 启动三轴方形环槽铣削测试:Φ6 平底刀沿边长 30 的正方形走一圈,切深 2 mm。
    Q_INVOKABLE void runSquareRingDemo();
    // 启动三轴三角环槽铣削测试:Φ6 平底刀沿边长 30 的等边三角形走一圈,切深 2 mm。
    Q_INVOKABLE void runTriangleRingDemo();
    Q_INVOKABLE void runSLineDemo();
    // 毛坯设定：按参数生成方块 STL（长 X / 宽 Y / 高 Z，顶面中心在原点、Z 轴朝上），
    // 返回临时 STL 文件本地路径；参数无效或写失败返回空串。
    Q_INVOKABLE QString generateBoxStockStl(double length, double width, double height);
    // 启动三轴综合测试:双刀直线、球头下刀、两层圆环、方环、三角环放在同一毛坯中。
    Q_INVOKABLE void runCombinedDemo();
    // 启动 NC 文件仿真:用户在界面上选择 NC 程序、毛坯 STL 与刀具参数 D/L/R;
    // 不限制 NC 行数；R=0 平底刀，R=D/2 球头刀。
    Q_INVOKABLE void runNcMillingDemo(const QUrl& ncUrl, const QUrl& blankUrl,
                                      double toolDiameter = 33.0,
                                      double toolLength = 50.0,
                                      double toolCornerRadius = 0.0,
                                      double tool2Diameter = 2.0,
                                      double tool2Length = 10.0,
                                      double tool2CornerRadius = 0.0);
    // 机床仿真材料去除：由 MachineSimulationController 传入工件坐标系毛坯与
    // 刀具位姿段（经机床运动学 FK 变换到工件坐标系），复用同一套材料去除/分页显示
    // 与回放时间轴管线。工具显示由机床专用对象负责，这里不驱动普通仿真刀具。
    void startMachineCutting(
        std::shared_ptr<const camx::sim::TriMesh> stockMesh,
        std::vector<camx::sim::MachineCutSegment> segments, int totalSamples,
        std::vector<int> segmentSamples, std::vector<camx::sim::ToolPose> samplePoses,
        std::vector<std::shared_ptr<const camx::sim::TriMesh>> sampleToolMeshes,
        bool fitInitial = false);

    // 请求暂停:worker 在当前运动段结束后退出,保留当前网格。
    Q_INVOKABLE void pause();
    // 停止并清空仿真显示/状态。
    Q_INVOKABLE void reset();
    // 跳到已缓存的第 step 帧并同步视口。运行中调用会先暂停当前仿真。
    Q_INVOKABLE void seek(int step);
    // 播放/暂停已缓存时间轴（仿真完成后控制动画回放）。
    Q_INVOKABLE void playTimeline();
    Q_INVOKABLE void pauseTimeline();
    Q_INVOKABLE void toggleTimelinePlayback();
    // 导出当前仿真最终毛坯为二进制 STL（使用后台简化缓存；简化中则挂起待写路径）。
    Q_INVOKABLE void exportStockStl(const QUrl& url);

signals:
    void viewportChanged();
    void secondaryViewportChanged();
    void runningChanged();
    void toolStateChanged();
    void statusChanged();
    void progressChanged();
    void currentStepChanged();
    void totalStepsChanged();
    void displayStepChanged();
    void scrubEnabledChanged();
    void elapsedSecondsChanged();
    void remainingSecondsChanged();
    void ncCutToleranceChanged();
    void collisionChanged();
    void playbackOptionsChanged();
    void machineSampleChanged(double sample);
    void ncPrecisionReportChanged();
    void dexelStepChanged();
    void finalOnlyChanged();
    void showSweptVolumeChanged();
    void showToolChanged();
    void threeAxisModelChanged();
    void timelinePlayingChanged();
    void playbackSpeedChanged();
    void exportBusyChanged();
    void exportReadyChanged();
    void exportStatusChanged();
    void exportToleranceMmChanged();
    void simulationCompleted(const QString& summary);
    void simulationFailed(const QString& message);

private:
    enum class Scenario {
        FiveAxisS,
        ThreeAxisTwoLines,
        BallHole,
        FlatCircle,
        SquareRing,
        TriangleRing,
        SLine,
        ThreeAxisCombined,
        NcMilling
    };

    // 回放缓存:每一步只记录该段重建过的 Chunk(局部网格),seek 时从基线圈中合并,
    // 避免为 60 帧各存一份完整网格(细分辨率下内存会爆炸)。
    struct ScrubChangedChunk {
        camx::sim::ChunkCoord coord;
        std::shared_ptr<const camx::sim::ChunkMesh> mesh;
    };
    struct ScrubFrame {
        // 该帧对应的运动段累计数（帧按时间预算批量推进，一个显示帧可跨多段）。
        int segmentStep = 0;
        std::vector<ScrubChangedChunk> changed;
        camx::sim::ToolPose pose{};
        std::shared_ptr<const camx::sim::TriMesh> toolMesh;
    };
    using ScrubBaseline =
        std::map<camx::sim::ChunkCoord, std::shared_ptr<const camx::sim::ChunkMesh>>;

    // NC 等分页显示场景的时间轴帧：记录页增量（ChunkCoord 为 page key）。
    enum class TimelineMode { None, Chunks, Pages };
    struct PageScrubFrame {
        int segmentStep = 0; // NC 已完成块数
        std::map<camx::sim::ChunkCoord, std::shared_ptr<const camx::sim::TriMesh>> pages;
        std::set<camx::sim::ChunkCoord> removals;
        camx::sim::ToolPose pose{};
        std::shared_ptr<const camx::sim::TriMesh> toolMesh;
    };

    // Tri-Dexel 三轴演示通用执行器（供各演示在用户选择 Tri-Dexel 时调用）。
    struct TriDexelDemoConfig {
        camx::sim::RectangularStockSpec spec;
        std::vector<camx::sim::DemoOperation> ops;
        std::vector<QString> opNames;
        int totalSteps = 0;
        QString statusLabel;
        QString finishLabel;
        double maxLinearStep = 1.0;
        double maxAngularStep = 0.05;
        std::shared_ptr<const camx::sim::TriMesh> sweptMesh;
        std::shared_ptr<const std::vector<std::uint32_t>> sweptSteps;
    };

    void startScenario(Scenario scenario);
    void runWorkerS(std::uint64_t generation, double dexelStep, bool finalOnly);
    void runWorkerTriDexelDemo(std::uint64_t generation, double dexelStep, bool finalOnly,
                               const TriDexelDemoConfig& cfg);
    void runWorker3Axis(std::uint64_t generation, double dexelStep, bool finalOnly,
                        camx::sim::SimulationModelKind modelKind);
    void runWorkerBallHole(std::uint64_t generation, double dexelStep, bool finalOnly,
                           camx::sim::SimulationModelKind modelKind);
    void runWorkerFlatCircle(std::uint64_t generation, double dexelStep, bool finalOnly,
                             camx::sim::SimulationModelKind modelKind);
    void runWorkerSquareRing(std::uint64_t generation, double dexelStep, bool finalOnly,
                             camx::sim::SimulationModelKind modelKind);
    void runWorkerSLine(std::uint64_t generation, double dexelStep, bool finalOnly,
                        camx::sim::SimulationModelKind modelKind);
    void runWorkerTriangleRing(std::uint64_t generation, double dexelStep, bool finalOnly,
                               camx::sim::SimulationModelKind modelKind);
    void runWorkerCombined(std::uint64_t generation, double dexelStep, bool finalOnly,
                           camx::sim::SimulationModelKind modelKind);
    void runWorkerNcMilling(std::uint64_t generation, double dexelStep, double tolerance,
                            bool finalOnly,
                            camx::sim::SimulationModelKind modelKind);
    void runWorkerMachineCutting(
        std::uint64_t generation,
        std::shared_ptr<const camx::sim::TriMesh> stockMesh,
        std::vector<camx::sim::MachineCutSegment> segments, int totalSamples,
        std::vector<int> segmentSamples, std::vector<camx::sim::ToolPose> samplePoses,
        std::vector<std::shared_ptr<const camx::sim::TriMesh>> sampleToolMeshes,
        bool fitInitial, double dexelStep, bool finalOnly,
        camx::sim::SimulationModelKind modelKind);
    // 多视口广播（主视口 + 可选同框普通仿真副视口）。
    void applySimClear();
    camx::sim::CollisionOptions collisionInput(std::uint64_t generation);
    using ToolMeshes = std::map<int, std::shared_ptr<const camx::sim::TriMesh>>;
    void postCollisions(std::uint64_t generation, camx::sim::CollisionReport report,
                        ToolMeshes meshes, double step);
    camx::sim::CollisionOptions m_collisionOptions;
    QString m_fixturePath;
    QString m_collisionSummary;
    QStringList m_collisionItems;
    camx::sim::CollisionReport m_collisions;
    ToolMeshes m_collisionMeshes;
    double m_overlayRadius = 0.5;
    bool m_collisionSelected = false;
    bool m_feedPlayback = false, m_pauseOnContact = false;
    QElapsedTimer m_playClock, m_surfaceClock;
    double m_cursor = 0, m_frameFraction = 0;
    size_t m_shownContacts = 0;
    std::vector<camx::sim::NcMove> m_path;
    std::shared_ptr<camx::playback::Preview> m_preview;
    std::shared_ptr<const camx::sim::TriMesh> m_previewStock;
    bool m_zMapPreview = false, m_checkDuringPlayback = false;
    struct TriFrame;
    std::shared_ptr<camx::playback::TriHistory> m_triHistory;
    std::shared_ptr<camx::playback::TriSurface> m_triSurface;
    std::shared_ptr<TriFrame> m_pendingTri;
    double m_triRequested = 0;
    void resetSurface();
    void advanceTriSurface();
    void collectTriFrame();
    double m_previewPitch = 1.;
    void advanceSurface(double cursor);
    void tickNc(double seconds);
    void tickMachine(double seconds);
    std::vector<camx::sim::ToolPose> m_machinePoses;
    std::vector<std::shared_ptr<const camx::sim::TriMesh>> m_machineTools;
    bool pauseForContact(double through);
    void displayContacts(double cursor, bool reset = false);
    void streamContacts(std::uint64_t generation, const camx::sim::CollisionReport& report,
                        size_t& sent, double pitch);
    struct ToolAppearance {
        int number;
        std::vector<camx::sim::ToolSection> sections;
    };
    std::map<const camx::sim::TriMesh*,ToolAppearance> m_appearance;
    void registerTool(std::uint64_t generation, int id, double diameter, double length,
                      double corner, const camx::sim::CollisionOptions& options,
                      std::shared_ptr<const camx::sim::TriMesh> mesh);
    void applySimPageSet(const camx::sim::Aabb& bounds,
                         const std::vector<camx::sim::ChunkPageMesh>& pages, bool fit);
    void applySimPageUpserts(
        const std::vector<camx::sim::ChunkPageMesh>& pages);
    void applySimPageRemovals(const std::vector<camx::sim::ChunkCoord>& keys);
    void applySimToolMesh(const camx::sim::TriMesh& mesh);
    void applySimToolPose(const camx::sim::ToolPose& pose);
    void applySimToolVisible(bool on);
    void applySimSweptVolume(const camx::sim::TriMesh& mesh);
    void applySimSweptClear();
    void applySimBegin(const camx::sim::TriMesh& mesh, bool initial);
    void applySimStockVisible(bool on);
    void setCurrentToolState(const camx::sim::ToolPose& pose,
                             std::shared_ptr<const camx::sim::TriMesh> mesh);
    void postStatus(std::uint64_t generation, const QString& text);
    void postProgress(std::uint64_t generation, int step, int total);
    void postFrame(std::uint64_t generation, std::shared_ptr<const camx::sim::TriMesh> mesh,
                   bool fit);
    void postToolPose(std::uint64_t generation, const camx::sim::ToolPose& pose);
    void postSweptVolume(std::uint64_t generation,
                         std::shared_ptr<const camx::sim::TriMesh> mesh,
                         std::shared_ptr<const std::vector<std::uint32_t>> triangleSteps);
    // 按当前显示帧截取扫掠体前段并刷新视口(仅 showSweptVolume 为真时)。
    void updateSweptForStep(int step);
    // 回放缓存:初始毛坯(第 0 帧)与逐段变化(第 1..N 帧),经 queued invoke 交给 GUI 线程。
    void postTimelineBegin(std::uint64_t generation, const camx::sim::Aabb& stockBounds,
                           std::shared_ptr<const ScrubBaseline> baseline,
                           std::shared_ptr<const ScrubFrame> first);
    // segmentStep = 该帧结束时累计处理的运动段数（不要求逐段连续，允许一帧跨多段）。
    void postTimelineStep(std::uint64_t generation, int segmentStep,
                          std::shared_ptr<std::vector<ScrubChangedChunk>> changed,
                          const camx::sim::ToolPose& pose,
                          std::shared_ptr<const camx::sim::TriMesh> toolMesh);
    // NC 分页时间轴：初始页集合 + 每帧页增量。
    void postNcTimelineBegin(
        std::uint64_t generation, const camx::sim::Aabb& stockBounds,
        std::map<camx::sim::ChunkCoord, std::shared_ptr<const camx::sim::TriMesh>> pages,
        const camx::sim::ToolPose& pose,
        std::shared_ptr<const camx::sim::TriMesh> toolMesh);
    void postNcTimelineFrame(
        std::uint64_t generation, int segmentStep,
        std::map<camx::sim::ChunkCoord, std::shared_ptr<const camx::sim::TriMesh>> pages,
        std::set<camx::sim::ChunkCoord> removals, const camx::sim::ToolPose& pose,
        std::shared_ptr<const camx::sim::TriMesh> toolMesh);
    // —— 分页显示（阶段 4）——
    // 以页（kChunksPerPage³ 个 chunk）为单位合并/上报网格：
    //   - 帧上报只传内容版本变化的页（按 chunk meshVersion 哈希判断），不再整模型重传；
    //   - 视口为每页建独立 AIS 对象，OCCT 每帧按页剔除，并按 GPU 预算 LRU 换出；
    //   - 不在合并时做依赖相机的剔除/抽稀：合并结果会缓存，相机事后变化会把错误状态
    //     烘焙进去（缺块 / 毛坯表面偏移导致着色错误）。
    struct PageBatch {
        camx::sim::Aabb stockBounds;
        std::vector<camx::sim::ChunkPageMesh> pages;
        std::vector<camx::sim::ChunkCoord> removals;
        bool replaceAll = false;
        bool fit = false;
    };
    // worker 线程调用：构建本帧的页增量（fit/首次帧为整体替换）。
    PageBatch buildPageBatch(
        const std::map<camx::sim::ChunkCoord, camx::sim::ChunkMesh>& visible, bool fit);
    // GUI 线程调用（拖动回放 seek）：从指针表构建整页替换。
    PageBatch buildPageBatchPtrs(
        const std::map<camx::sim::ChunkCoord, const camx::sim::ChunkMesh*>& visible);
    void postPageBatch(std::uint64_t generation, PageBatch batch);
    // 原子提交一帧动画：页增量、可选换刀模板与刀具位姿在同一个 GUI 事件里写入
    // 视口，渲染线程只会在同一同步点看到它们，避免画面领先/落后于刀具。
    void postSimulationFrame(std::uint64_t generation, PageBatch batch,
                             const camx::sim::ToolPose& pose,
                             std::shared_ptr<const camx::sim::TriMesh> toolMesh = nullptr);
    // 仅在 GUI 线程调用：把页增量应用到视口。
    void applyLivePageBatch(PageBatch batch);
    // 等待本段 dirty Chunk 全部重建并发布，返回变化的 Chunk（供回放帧记录）。
    std::vector<ScrubChangedChunk> settleAnimationFrame(
        camx::sim::SegmentRebuildPipeline& rebuild, const camx::sim::TriDexelModel& model,
        camx::sim::ChunkManager& chunks,
        std::map<camx::sim::ChunkCoord, camx::sim::ChunkMesh>& visible);
    std::vector<ScrubChangedChunk> settleAnimationFrame(
        camx::sim::SegmentRebuildPipeline& rebuild, const camx::sim::ZMapModel& model,
        camx::sim::ChunkManager& chunks,
        std::map<camx::sim::ChunkCoord, camx::sim::ChunkMesh>& visible);

    // 回放缓存构造(worker 线程调用):复制基线 Chunk 网格 / 单帧元数据。
    std::shared_ptr<const ScrubBaseline> makeScrubBaseline(
        const std::map<camx::sim::ChunkCoord, camx::sim::ChunkMesh>& visible) const;
    std::shared_ptr<const ScrubFrame> makeScrubFrame(
        const camx::sim::ToolPose& pose,
        std::shared_ptr<const camx::sim::TriMesh> toolMesh) const;
    // 用基线 + 第 1..step 段的变化重建该帧并同步视口。
    void applyScrubFrame(int step);
    void applyPageScrubFrame(int frameIndex);
    // 记录一帧分页回放快照;历史超过内存预算时按帧间隔减半合并(保留首尾),
    // 避免长时间五轴 NC 仿真把每帧整页网格全部常驻内存。
    void recordScrubFrame(ScrubFrame frame);
    void thinScrubHistory();
    void recordPageScrubFrame(PageScrubFrame frame);
    void thinPageScrubHistory();
    int timelineFrameCount() const;
    int timelineFrameStep(int frameIndex) const;
    void applyTimelineFrame(int frameIndex, bool updateDisplayStep);
    void onPlaybackTick();
    void updatePlaybackTimerInterval();
    bool livePresentationThrottled() const;
    void maybeStartAutoPresentation();
    void presentCheckpoint(int frame);
    void postFinished(std::uint64_t generation, bool ok, const QString& summary,
                      bool paused);
    void setStatus(const QString& text);
    // 计时:在 GUI 线程上用 QElapsedTimer + 定时器驱动耗时/剩余时间属性。
    void startTiming();
    void finishTiming();
    void updateTiming();

    // 重建所有 dirty chunk 并更新可见网格表。changed 非空时记录本段重建的 Chunk,
    // 供拖动回放使用。
    void rebuildDirty(const camx::sim::TriDexelModel& model, camx::sim::ChunkManager& chunks,
                      std::map<camx::sim::ChunkCoord, camx::sim::ChunkMesh>& visible,
                      std::vector<ScrubChangedChunk>* changed = nullptr);
    // 初始/最终全量重建:Chunk 快照重建走 AsyncChunkBuilder 并行,publish 仍串行。
    void rebuildDirtyParallel(
        const camx::sim::TriDexelModel& model, camx::sim::ChunkManager& chunks,
        std::map<camx::sim::ChunkCoord, camx::sim::ChunkMesh>& visible);
    void rebuildDirtyParallel(
        const camx::sim::ZMapModel& model, camx::sim::ChunkManager& chunks,
        std::map<camx::sim::ChunkCoord, camx::sim::ChunkMesh>& visible);

    // —— 最终帧块内简化（worker 抓取最终真值整模型表面+Chunk 布局 → GUI 后台任务） ——
    void postChunkSimplify(
        std::uint64_t generation,
        std::shared_ptr<const std::map<camx::sim::ChunkCoord, camx::sim::ChunkMesh>>
            chunks,
        camx::sim::ChunkSimplifyParams params);
    void startChunkJob(
        std::uint64_t generation,
        std::shared_ptr<const std::map<camx::sim::ChunkCoord, camx::sim::ChunkMesh>>
            chunks,
        camx::sim::ChunkSimplifyParams params);
    void onChunkSimplifyFinished(std::uint64_t generation,
                                 camx::sim::ChunkSimplifyResult result);
    void cancelChunkJob();
    void clearChunkResult();
    bool writeExportFile(const QString& path);
    bool currentlyOnFinalFrame() const;

    GraphicsViewport* m_viewport = nullptr;
    GraphicsViewport* m_secondaryViewport = nullptr;
    bool m_simStockVisible = true;
    bool m_machineCutting = false;
    bool m_hasToolPose = false;
    camx::sim::ToolPose m_currentToolPose{};
    std::shared_ptr<const camx::sim::TriMesh> m_currentToolMesh;
    double m_currentToolLength = 0.0;
    // 分页显示状态。m_postedPages / m_stockBoundsWorker 只由 worker 线程访问；
    // m_stockBoundsGui 只由 GUI 线程访问（seek 需要参考毛坯包围盒）。
    std::map<camx::sim::ChunkCoord, std::uint64_t> m_postedPages;
    camx::sim::Aabb m_stockBoundsWorker;
    camx::sim::Aabb m_stockBoundsGui;
    std::atomic<bool> m_pagesNeedFullSet{true};
    bool m_running = false;
    QString m_status;
    qreal m_progress = 0.0;
    int m_currentStep = 0;
    int m_totalSteps = 60;
    qreal m_elapsedSeconds = 0.0;
    qreal m_remainingSeconds = -1.0;
    qreal m_ncCutTolerance = 0.05;
    QString m_ncPrecisionReport;
    qreal m_dexelStep = 1.0;
    // NC 文件仿真选中的输入文件(GUI 线程写入,启动 worker 前固定)。
    QString m_ncFilePath;
    QString m_blankFilePath;
    QString m_generatedBlankPath; // 参数生成方块 STL 的临时文件（下次生成前删除旧文件）
    double m_ncToolDiameter = 33.0;
    double m_ncToolLength = 50.0;
    double m_ncToolCornerRadius = 0.0;
    double m_ncTool2Diameter = 2.0;
    double m_ncTool2Length = 10.0;
    double m_ncTool2CornerRadius = 0.0;
    bool m_finalOnly = false;
    // true：当前为机床材料去除（刀具由机床控制器显示，普通仿真不更新刀具对象）。
    bool m_externalToolDisplay = false;
    bool m_showSweptVolume = false;
    bool m_showTool = true;
    camx::sim::SimulationModelKind m_threeAxisModel =
        camx::sim::SimulationModelKind::ZMap;
    // 最近一次构建的扫掠体网格(完整刀路)+ 每个三角形的出现步序(GUI 线程缓存,
    // 按显示帧截取前段显示)。
    std::shared_ptr<const camx::sim::TriMesh> m_sweptMesh;
    std::shared_ptr<const std::vector<std::uint32_t>> m_sweptTriangleSteps;

    // —— 导出简化状态（GUI 线程独占；m_exportCancel 供后台线程检查） ——
    bool m_exportJobRunning = false;
    bool m_exportResultReady = false;
    QString m_exportStatus;
    QString m_exportFailureReason;
    double m_exportToleranceMm = 0.0;
    QString m_pendingExportPath;
    std::map<camx::sim::ChunkCoord, camx::sim::ChunkMesh> m_simplifiedChunks;
    std::shared_ptr<const camx::sim::TriMesh> m_exportMesh;
    camx::sim::ChunkSimplifyReport m_simplifyReport;
    bool m_simplifiedFinalApplied = false;
    std::thread m_exportThread;
    std::atomic<bool> m_exportCancel{false};

    // —— 拖动回放缓存(GUI 线程独占) ——
    bool m_timelineReady = false;
    TimelineMode m_timelineMode = TimelineMode::None;
    std::shared_ptr<const ScrubBaseline> m_scrubBaseline;
    std::vector<ScrubFrame> m_scrubFrames; // [0]=初始毛坯,[k]=第 k 段之后
    std::size_t m_scrubHistoryBytes = 0;  // Chunk 回放快照占用估算(字节)
    // Chunk 回放顺序播放镜像（与视口页集合对应，用于只增量更新受影响页）。
    std::map<camx::sim::ChunkCoord, std::shared_ptr<const camx::sim::ChunkMesh>>
        m_scrubCurrentChunks;
    bool m_scrubChunkMirrorValid = false;
    camx::sim::Aabb m_pageScrubStockBounds;
    std::map<camx::sim::ChunkCoord, std::shared_ptr<const camx::sim::TriMesh>>
        m_pageScrubBaseline;
    // 当前视口已显示的页集合镜像（用于回放时只应用变化的页，避免整模型重建）。
    std::map<camx::sim::ChunkCoord, std::shared_ptr<const camx::sim::TriMesh>>
        m_pageScrubCurrent;
    bool m_pageScrubMirrorValid = false;
    std::vector<PageScrubFrame> m_pageScrubFrames;
    std::size_t m_pageScrubHistoryBytes = 0; // 回放快照页网格占用估算(字节)
    bool m_timelinePlaying = false;
    qreal m_playbackSpeed = 1.0;
    QTimer* m_playTimer = nullptr;
    int m_displayStep = 0;                 // 当前显示帧
    int m_scrubAppliedStep = -1;           // 最近一次 seek 实际重建的帧(避免同帧重复重建)
    bool m_seeking = false;                // 用户已接管画面:忽略 worker 的实时帧
    std::shared_ptr<const camx::sim::TriMesh> m_seekTool; // seek 时当前已上传的刀具

    QElapsedTimer m_clock;
    QTimer* m_tickTimer = nullptr;

    std::thread m_thread;
    std::atomic<bool> m_cancel{false};
    std::atomic<std::uint64_t> m_generation{0};
};
