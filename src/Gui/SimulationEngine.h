#pragma once

// 仿真引擎(D4 worker):独占八叉树与全部仿真状态,在后台线程上跑「逐段布尔 + marching
// cubes 重建 + 静态细分」等重活。GUI 线程的 SimulationController 只通过队列化槽命令驱动它,
// 并通过互斥保护的「最新帧」槽读取结果(网格 shared_ptr + 刀具位姿 + 步号),再做节流后的
// 视口上传。这样布尔/MC 不再阻塞 GUI 线程,播放时界面保持响应。
//
// 线程模型:本对象在 GUI 线程构造并 handoff 数据,随后 moveToThread 到专用 QThread;
// 之后所有公有槽只在该线程上执行(QueuedConnection 投递)。m_stopPlay 是 atomic,允许
// GUI 线程直接 requestStop() 打断播放循环而无需排队。

#include <QObject>

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <vector>

#include "Sim/instruction.h"    // Posture
#include "Sim/octree_stock.h"   // OctreeStock
#include "Sim/simulation.h"     // SimOptions / SweptCut
#include "Sim/sim_types.h"      // TriMesh

class SimulationEngine : public QObject {
    Q_OBJECT

public:
    // 发布给 GUI 的最新一帧(worker 写 / GUI 读,互斥保护)。
    struct Frame {
        std::shared_ptr<const camx::sim::TriMesh> mesh;  // 重建好的工件表面(粗模或高模)
        camx::sim::Posture pose;                   // 当前步刀具位姿(刀尖 + 刀轴)
        int step = 0;                              // 当前已应用切削段数
        double lodCluster = 0.0;                   // >0:渲染线程按此尺寸顶点聚类抽稀(优化 #4);0:全模
    };

    explicit SimulationEngine(QObject* parent = nullptr);

    // 在 moveToThread 之前于 GUI 线程调用一次:拷贝只读状态,接管已初始化的八叉树。
    void handoff(const camx::sim::TriMesh& stock,
                 const std::vector<camx::sim::SweptCut>& cuts,
                 const camx::sim::SimOptions& opt,
                 camx::sim::OctreeStock octree,
                 int displaySubdivN);

    // —— 跨线程直接调用(atomic,免排队) ——
    void startPlay() { m_stopPlay.store(false, std::memory_order_release); }
    void requestStop() { m_stopPlay.store(true, std::memory_order_release); }
    // 播放中静态细分选项(默认关):开启后 cmdPlay 每步都做 Bricks 细分并发布高模。
    // 直接 atomic 写,播放循环逐段读取,无需排队即可在播放途中切换。
    void setPlaySubdivide(bool on) { m_playSubdivide.store(on, std::memory_order_release); }

    // —— GUI 线程安全读取最新帧 ——
    Frame latestFrame() const;

public slots:
    void cmdPlay();                  // 从头播放循环(若已到终点则先重置到起点)
    void cmdStep(int delta);         // 相对当前步前进/后退 delta,停驻高模
    void cmdSeekTo(int step);        // 绝对跳转(粗模,不停驻,供进度条拖动)
    void cmdReset();                 // 回起点 + 停驻
    void cmdShowFine();              // 仅对当前步做静态细分 + 发布高模

signals:
    void framePublished();   // 有新帧就绪(queued → controller 去 latestFrame 取)
    void playFinished();     // cmdPlay 的播放循环结束(自然播完 / 被 requestStop 打断)
    void commandDone();      // cmdStep/cmdSeekTo/cmdReset/cmdShowFine 完成

private:
    void advanceTo(int target);      // 八叉树推进到 target(回退重建重放,前进增量)
    void showFine();                 // 静态细分 + 发布高模(幂等)
    // MC 重建 + 写入最新帧 + 发 framePublished。lowLod=true 时把帧标记为 LOD 聚类尺寸
    // (优化 #4),由渲染线程抽稀;停驻(单步/暂停/重置)传 false 发全模。
    void publish(bool lowLod = false);
    camx::sim::Posture currentToolPose() const;

    camx::sim::TriMesh m_stock;                    // 毛坯(回退重建八叉树用)
    std::vector<camx::sim::SweptCut> m_cuts;       // 切削段(布尔重放用)
    camx::sim::SimOptions m_opt;
    camx::sim::OctreeStock m_octree;               // 独占:仅本线程访问
    int m_displaySubdivN = 4;                      // 停驻高模细分 nBrick
    double m_lodFactor = 2.0;                      // 播放低模聚类尺寸 = m_lodFactor × voxelSize
    int m_currentStep = 0;
    int m_totalSteps = 0;
    bool m_fineShown = false;                      // 当前步是否已处于停驻高模
    std::atomic<bool> m_stopPlay{false};           // 打断播放循环(跨线程)
    std::atomic<bool> m_playSubdivide{false};      // 播放中也做静态细分(选项,跨线程)

    mutable std::mutex m_frameMutex;
    Frame m_frame;
};
