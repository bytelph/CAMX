#pragma once

// 仿真控制器(D4 视口切削动画):把仿真内核(Sim)的「逐段切除 + 重建」包装成 QML 可驱动的
// 播放/暂停/单步/重置时间轴。仿真内核(camx::sim)本身 Qt-free / 无 OCCT,本类只负责把它接到
// 视口与 QML 上。
//
// 线程模型(worker 线程优化):布尔 + marching cubes 重建 + 静态细分等重活全部在专用 worker
// 线程(SimulationEngine)上执行;GUI 线程只负责 (a) 下发队列化命令 (b) 节流上传 worker 发布的
// 「最新帧」到视口。这样播放时逐段布尔/MC 不再阻塞 GUI,界面保持响应。详见 SimulationEngine.h。

#include <QObject>
#include <QThread>

#include <chrono>
#include <memory>
#include <vector>

#include "Gui/GraphicsViewport.h"   // GraphicsViewport* 成员(Q_PROPERTY 需完整类型)
#include "Sim/simulation.h"         // OctreeStock / buildCutPath / SweptCut / SimOptions

class SimulationEngine;

class SimulationController : public QObject {
    Q_OBJECT
    // 绑定要显示动画的 OCCT 视口(QML 中设为 Viewport 的 gfxViewport,见 CamxWindow.qml)
    Q_PROPERTY(GraphicsViewport* viewport READ viewport WRITE setViewport NOTIFY viewportChanged)
    // 切削段总数(= buildCutPath 结果条数)
    Q_PROPERTY(int totalSteps READ totalSteps NOTIFY totalStepsChanged)
    // 当前已应用的切削段数(0..totalSteps)
    Q_PROPERTY(int currentStep READ currentStep NOTIFY currentStepChanged)
    // 是否正在播放(定时器驱动逐段切除)
    Q_PROPERTY(bool playing READ playing NOTIFY playingChanged)
    // 是否已就绪(已 setup 且视口已绑定)
    Q_PROPERTY(bool ready READ ready NOTIFY readyChanged)
    // 状态文本(供 UI / 状态栏显示)
    Q_PROPERTY(QString status READ status NOTIFY statusChanged)
    // 播放中也生效的静态细分(高模)选项(默认关闭):开启后播放逐段做 Bricks 细分
    Q_PROPERTY(bool playSubdivide READ playSubdivide WRITE setPlaySubdivide NOTIFY playSubdivideChanged)

public:
    explicit SimulationController(QObject* parent = nullptr);
    ~SimulationController() override;

    GraphicsViewport* viewport() const { return m_viewport; }
    void setViewport(GraphicsViewport* viewport);

    int totalSteps() const { return m_totalSteps; }
    int currentStep() const { return m_currentStep; }
    bool playing() const { return m_playing; }
    bool ready() const { return m_ready; }
    QString status() const { return m_status; }
    bool playSubdivide() const { return m_playSubdivide; }
    void setPlaySubdivide(bool on);

    // 用内置演示刀路(毛坯 + 平底刀 + 两道槽)初始化仿真。真实刀路后续由 App/Cam 层
    // 调用 setupScenario() 注入。
    Q_INVOKABLE void setup();

    // 内置经典 S 试件(S 件)五轴演示刀路:200x80x40 毛坯 + Φ6 球头刀,沿 S 形中心线
    // 铣曲面槽,刀轴随曲线斜率连续摆动(真正五轴连续变轴)。
    Q_INVOKABLE void setupS();

    // 用指定场景初始化仿真(供 App / MCP / 无头复用;Qt-free 内核类型)。
    bool setupScenario(const camx::sim::TriMesh& stock,
                       const std::vector<camx::sim::Tool>& tools,
                       const std::vector<camx::sim::Instruction>& program,
                       const camx::sim::SimOptions& opt = {});

    Q_INVOKABLE void play();
    Q_INVOKABLE void pause();
    Q_INVOKABLE void stepForward();
    Q_INVOKABLE void stepBackward();
    Q_INVOKABLE void reset();
    Q_INVOKABLE void seekTo(int step);

signals:
    void viewportChanged();
    void totalStepsChanged();
    void currentStepChanged();
    void playingChanged();
    void readyChanged();
    void statusChanged();
    void playSubdivideChanged();

private slots:
    void onWorkerFrame();   // worker 发布新帧 → 更新 currentStep + 节流上传网格到视口
    void onPlayFinished();  // worker 播放循环结束(自然播完 / 被暂停打断)
    void onCommandDone();   // worker 单步/跳转/重置/停驻命令完成

private:
    bool initializeSimulation(const camx::sim::TriMesh& stock,
                              const std::vector<camx::sim::Tool>& tools,
                              const std::vector<camx::sim::Instruction>& program,
                              const camx::sim::SimOptions& opt);
    void shutdownEngine();   // 停止并销毁 worker 线程 + 引擎(重建 setup 前调用)
    void setStatus(const QString& s);
    const camx::sim::Tool& activeTool() const;

    GraphicsViewport* m_viewport = nullptr;

    camx::sim::TriMesh m_stock;                 // 毛坯(自包含,回退时重建八叉树用)
    std::vector<camx::sim::Tool> m_tools;
    std::vector<camx::sim::Instruction> m_program;
    camx::sim::SimOptions m_opt;
    std::vector<camx::sim::SweptCut> m_cuts;    // buildCutPath 结果

    // worker 线程 + 引擎(独占八叉树;每 setup 重建一次,线程只启动一次)
    SimulationEngine* m_engine = nullptr;
    std::unique_ptr<QThread> m_workerThread;

    int m_currentStep = 0;                      // 镜像 worker 发布的最新步号
    int m_totalSteps = 0;
    bool m_playing = false;
    bool m_ready = false;
    bool m_playSubdivide = false;                // 播放中静态细分选项(镜像给 worker 引擎)
    QString m_status;

    // worker 命令记账:每下发一条命令 +1,每收到完成信号 -1;>0 时禁止 play()(防重入竞态)。
    int m_pendingCommands = 0;

    // 网格上传节流:播放中最多每 kUploadInterval 上传一帧(否则不限制,单步/停驻立即上传)。
    std::chrono::steady_clock::time_point m_lastUpload;
};
