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
// 每窗口一个实例。worker 线程构造实心 Tri-Dexel 毛坯、逐段调用内核
// MotionSegmentProcessor(事务布尔),随后对 dirty Chunk 做 Halo 快照重建并把可见
// chunk 网格合并为 TriMesh,经 queued invoke 交给 GraphicsViewport 显示。
//
// 线程模型:GUI 线程只读写 Q_PROPERTY 与 GraphicsViewport(通过 queued lambda);
// worker 独占 TriDexelModel / ChunkManager / 可见网格表。析构先置取消再 join。

#include <QElapsedTimer>
#include <QObject>
#include <QString>

#include <atomic>
#include <cstdint>
#include <map>
#include <memory>
#include <thread>

#include "Sim/Chunk/chunk.h"
#include "Sim/Chunk/chunk_coord.h"
#include "Sim/Common/sim_types.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Render/chunk_page.h"

namespace camx::sim {
class ChunkManager;
struct TriDexelModel;
} // namespace camx::sim

class GraphicsViewport;
class QTimer;

class SimulationController : public QObject {
    Q_OBJECT
    Q_PROPERTY(GraphicsViewport* viewport READ viewport WRITE setViewport NOTIFY viewportChanged)
    Q_PROPERTY(bool running READ running NOTIFY runningChanged)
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

public:
    explicit SimulationController(QObject* parent = nullptr);
    ~SimulationController() override;

    GraphicsViewport* viewport() const { return m_viewport; }
    void setViewport(GraphicsViewport* viewport);

    bool running() const { return m_running; }
    QString status() const { return m_status; }
    qreal progress() const { return m_progress; }
    int currentStep() const { return m_currentStep; }
    int totalSteps() const { return m_totalSteps; }
    int displayStep() const { return m_displayStep; }
    bool scrubEnabled() const { return m_timelineReady && m_scrubFrames.size() > 1; }
    qreal elapsedSeconds() const { return m_elapsedSeconds; }
    qreal remainingSeconds() const { return m_remainingSeconds; }
    qreal dexelStep() const { return m_dexelStep; }
    void setDexelStep(qreal step);
    bool finalOnly() const { return m_finalOnly; }
    void setFinalOnly(bool on);
    bool showSweptVolume() const { return m_showSweptVolume; }
    void setShowSweptVolume(bool on);
    bool showTool() const { return m_showTool; }
    void setShowTool(bool on);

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
    // 启动模具镶块实测 NC 案例:Φ33×50 平底刀,blank.stl 毛坯,
    // O001_ucut_original.nc 前 6000 行,全量材料去除（最终结果式预览）。
    Q_INVOKABLE void runMoldInsertNcDemo();
    // 请求暂停:worker 在当前运动段结束后退出,保留当前网格。
    Q_INVOKABLE void pause();
    // 停止并清空仿真显示/状态。
    Q_INVOKABLE void reset();
    // 跳到已缓存的第 step 帧并同步视口。运行中调用会先暂停当前仿真。
    Q_INVOKABLE void seek(int step);

signals:
    void viewportChanged();
    void runningChanged();
    void statusChanged();
    void progressChanged();
    void currentStepChanged();
    void totalStepsChanged();
    void displayStepChanged();
    void scrubEnabledChanged();
    void elapsedSecondsChanged();
    void remainingSecondsChanged();
    void dexelStepChanged();
    void finalOnlyChanged();
    void showSweptVolumeChanged();
    void showToolChanged();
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
        MoldInsertNc
    };

    // 回放缓存:每一步只记录该段重建过的 Chunk(局部网格),seek 时从基线圈中合并,
    // 避免为 60 帧各存一份完整网格(细分辨率下内存会爆炸)。
    struct ScrubChangedChunk {
        camx::sim::ChunkCoord coord;
        std::shared_ptr<const camx::sim::ChunkMesh> mesh;
    };
    struct ScrubFrame {
        std::vector<ScrubChangedChunk> changed;
        camx::sim::ToolPose pose{};
        std::shared_ptr<const camx::sim::TriMesh> toolMesh;
    };
    using ScrubBaseline =
        std::map<camx::sim::ChunkCoord, std::shared_ptr<const camx::sim::ChunkMesh>>;

    void startScenario(Scenario scenario);
    void runWorkerS(std::uint64_t generation, double dexelStep, bool finalOnly);
    void runWorker3Axis(std::uint64_t generation, double dexelStep, bool finalOnly);
    void runWorkerBallHole(std::uint64_t generation, double dexelStep, bool finalOnly);
    void runWorkerFlatCircle(std::uint64_t generation, double dexelStep, bool finalOnly);
    void runWorkerSquareRing(std::uint64_t generation, double dexelStep, bool finalOnly);
    void runWorkerTriangleRing(std::uint64_t generation, double dexelStep, bool finalOnly);
    void runWorkerMoldInsertNc(std::uint64_t generation, double dexelStep, bool finalOnly);
    void postStatus(std::uint64_t generation, const QString& text);
    void postProgress(std::uint64_t generation, int step, int total);
    void postFrame(std::uint64_t generation, std::shared_ptr<const camx::sim::TriMesh> mesh,
                   bool fit);
    void postToolMesh(std::uint64_t generation,
                      std::shared_ptr<const camx::sim::TriMesh> mesh);
    void postToolPose(std::uint64_t generation, const camx::sim::ToolPose& pose);
    void postSweptVolume(std::uint64_t generation,
                         std::shared_ptr<const camx::sim::TriMesh> mesh,
                         std::shared_ptr<const std::vector<std::uint32_t>> triangleSteps);
    // 按当前显示帧截取扫掠体前段并刷新视口(仅 showSweptVolume 为真时)。
    void updateSweptForStep(int step);
    // 回放缓存:初始毛坯(第 0 帧)与逐段变化(第 1..N 帧),经 queued invoke 交给 GUI 线程。
    void postTimelineBegin(std::uint64_t generation,
                           std::shared_ptr<const ScrubBaseline> baseline,
                           std::shared_ptr<const ScrubFrame> first);
    void postTimelineStep(std::uint64_t generation, int step,
                          std::shared_ptr<std::vector<ScrubChangedChunk>> changed,
                          const camx::sim::ToolPose& pose,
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

    // 回放缓存构造(worker 线程调用):复制基线 Chunk 网格 / 单帧元数据。
    std::shared_ptr<const ScrubBaseline> makeScrubBaseline(
        const std::map<camx::sim::ChunkCoord, camx::sim::ChunkMesh>& visible) const;
    std::shared_ptr<const ScrubFrame> makeScrubFrame(
        const camx::sim::ToolPose& pose,
        std::shared_ptr<const camx::sim::TriMesh> toolMesh) const;
    // 用基线 + 第 1..step 段的变化重建该帧并同步视口。
    void applyScrubFrame(int step);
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

    GraphicsViewport* m_viewport = nullptr;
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
    qreal m_dexelStep = 1.0;
    bool m_finalOnly = false;
    bool m_showSweptVolume = false;
    bool m_showTool = true;
    // 最近一次构建的扫掠体网格(完整刀路)+ 每个三角形的出现步序(GUI 线程缓存,
    // 按显示帧截取前段显示)。
    std::shared_ptr<const camx::sim::TriMesh> m_sweptMesh;
    std::shared_ptr<const std::vector<std::uint32_t>> m_sweptTriangleSteps;

    // —— 拖动回放缓存(GUI 线程独占) ——
    bool m_timelineReady = false;
    std::shared_ptr<const ScrubBaseline> m_scrubBaseline;
    std::vector<ScrubFrame> m_scrubFrames; // [0]=初始毛坯,[k]=第 k 段之后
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
