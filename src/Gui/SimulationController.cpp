#include "Gui/SimulationController.h"

#include "Gui/SimulationEngine.h"

#include "Sim/rotary.h"  // rotaryToDirection(五轴刀轴姿态)

#include <algorithm>
#include <cstdint>

namespace {

constexpr double kPi = 3.14159265358979323846;

// 停驻态高模分辨率:停驻时窄带叶子细分为 kDisplaySubdivN³ 微体素(播放中不用,保持粗模流畅)。
// S 件 maxDepth=9(体素 0.39mm)→ 2 细分后微体素 0.195mm;再高会令 brick 数指数级膨胀(OOM/卡顿)。
constexpr int kDisplaySubdivN = 2;

// 播放中的网格上传节流:worker 每步发布一帧,但布尔/MC 变快后帧率可能远超视口需要,
// 这里把视口上传压到 ~30fps 上限(GUI 线程只做节流上传,不阻塞);单步/停驻/seek 不节流。
constexpr auto kUploadInterval = std::chrono::milliseconds(33);

using camx::sim::Instruction;
using camx::sim::InstructionType;
using camx::sim::TriMesh;
using camx::sim::Vec3;
using camx::sim::rotaryToDirection;

// 立方体毛坯(mn 角 → mx 角),12 个三角形,绕向与 benchmark 一致。
TriMesh makeBox(const Vec3& mn, const Vec3& mx) {
    TriMesh m;
    for (int i = 0; i < 8; ++i)
        m.vertices.push_back({(i & 1) ? mx.x : mn.x, (i & 2) ? mx.y : mn.y,
                              (i & 4) ? mx.z : mn.z});
    auto face = [&](int a, int b, int c, int d) {
        m.triangles.push_back({uint32_t(a), uint32_t(b), uint32_t(c)});
        m.triangles.push_back({uint32_t(a), uint32_t(c), uint32_t(d)});
    };
    face(0, 1, 3, 2);  // z=mn
    face(4, 6, 7, 5);  // z=mx
    face(0, 4, 5, 1);  // y=mn
    face(2, 3, 7, 6);  // y=mx
    face(0, 2, 6, 4);  // x=mn
    face(1, 5, 7, 3);  // x=mx
    return m;
}

// 五轴刀路:Φ6 球头刀沿 +X 斜置(B 摆角 0→40°)铣一条斜槽(毛坯 116×102×46,切深到 z=40)。
// 与 benchmark 的 make5AxisSweep(60, 40.0) 一致:刀轴在每段内按式 3-20(LERP)插值。
std::vector<Instruction> make5AxisProgram() {
    const double x0 = 10.0, x1 = 106.0;
    const double y = 51.0;
    const double zcut = 40.0;
    const double tiltMax = 40.0 * kPi / 180.0;
    const Vec3 dir0 = rotaryToDirection(0.0, 0.0, 0.0);  // +Z

    std::vector<Instruction> prog;
    prog.push_back({InstructionType::ChangeTool, {}, 0.0, 0});
    prog.push_back({InstructionType::RapidMove, {{x0, y, 50.0}, dir0}, 0.0, -1});
    prog.push_back({InstructionType::LinearInterp, {{x0, y, zcut}, dir0}, 0.0, -1});

    const int nSeg = 60;
    for (int i = 1; i <= nSeg; ++i) {
        const double t = double(i) / double(nSeg);
        const double x = x0 + (x1 - x0) * t;
        const double b = tiltMax * t;
        const Vec3 dir = rotaryToDirection(0.0, b, 0.0);
        prog.push_back({InstructionType::LinearInterp, {{x, y, zcut}, dir}, 0.0, -1});
    }

    prog.push_back({InstructionType::RapidMove, {{x1, y, 50.0}, dir0}, 0.0, -1});
    return prog;
}

// 经典 S 试件(S 件)五轴刀路:Φ6 球头刀沿 S 形中心线(一个完整正弦周期)铣曲面槽,
// 刀轴随曲线斜率连续摆动(A 绕 X / B 绕 Y 各 ±20°)。毛坯 200x80x40,槽底 z=35。
// 与 benchmark 的 make5AxisS(60) 一致,但为 GUI 流畅性用 maxDepth=7(体素 1.56mm)。
std::vector<Instruction> makeSProgram() {
    const double x0 = 20.0, x1 = 180.0;
    const double L = x1 - x0;
    const double Yc = 40.0, Amp = 18.0;
    const double zcut = 35.0;                       // 槽底(毛坯顶面 40)
    const double k = 2.0 * kPi / L;                 // 一个完整 S
    const Vec3 dir0 = rotaryToDirection(0.0, 0.0, 0.0);  // +Z

    std::vector<Instruction> prog;
    prog.push_back({InstructionType::ChangeTool, {}, 0.0, 0});
    prog.push_back({InstructionType::RapidMove, {{x0, Yc, 46.0}, dir0}, 0.0, -1});
    prog.push_back({InstructionType::LinearInterp, {{x0, Yc, zcut}, dir0}, 0.0, -1});

    const int nSeg = 60;
    for (int i = 1; i <= nSeg; ++i) {
        const double t = double(i) / double(nSeg);
        const double x = x0 + L * t;
        const double y = Yc + Amp * std::sin(k * (x - x0));
        const double a = -0.35 * std::cos(k * (x - x0));  // A 绕 X(Y 向倾角)
        const double b =  0.35 * std::sin(k * (x - x0));  // B 绕 Y(X 向倾角)
        const Vec3 dir = rotaryToDirection(a, b, 0.0);
        prog.push_back({InstructionType::LinearInterp, {{x, y, zcut}, dir}, 0.0, -1});
    }

    prog.push_back({InstructionType::RapidMove, {{x1, Yc, 46.0}, dir0}, 0.0, -1});
    return prog;
}

} // namespace

SimulationController::SimulationController(QObject* parent)
    : QObject(parent)
{
}

SimulationController::~SimulationController()
{
    shutdownEngine();
}

void SimulationController::setViewport(GraphicsViewport* viewport)
{
    if (m_viewport == viewport)
        return;
    m_viewport = viewport;
    emit viewportChanged();
}

void SimulationController::setStatus(const QString& s)
{
    if (m_status == s)
        return;
    m_status = s;
    emit statusChanged();
}

void SimulationController::setPlaySubdivide(bool on)
{
    if (m_playSubdivide == on)
        return;
    m_playSubdivide = on;
    // 直接 atomic 写引擎,worker 播放循环逐段读取,无需排队即可在播放途中切换。
    if (m_engine)
        m_engine->setPlaySubdivide(on);
    emit playSubdivideChanged();
}

const camx::sim::Tool& SimulationController::activeTool() const
{
    // 演示/单刀场景:所有切削段用同一把刀。真实多刀场景后续按 cuts[i].tool 逐段取。
    return m_cuts.front().tool;
}

void SimulationController::setup()
{
    using namespace camx::sim;
    SimOptions opt;
    // 五轴演示:116×102×46 毛坯 + Φ6 球头刀(FL10),刀轴 B 摆角 0→40° 沿 +X 铣斜槽。
    // 低分辨率 maxDepth=6(体素 116/64≈1.81mm)保证逐段「布尔 + marching cubes 重建」流畅。
    // 刀轴插值用式 3-20 LERP(slerpDirections=false,论文默认)。
    opt.maxDepth = 6;
    opt.stepSize = 0.5;
    opt.subdivN = 0;
    opt.slerpDirections = false;
    setupScenario(makeBox({0, 0, 0}, {116, 102, 46}),
                  {makeTool(6.0, 3.0, 0.0, 10.0, 20.0)},
                  make5AxisProgram(), opt);
}

void SimulationController::setupS()
{
    using namespace camx::sim;
    SimOptions opt;
    // 经典 S 试件五轴演示:200x80x40 毛坯 + Φ6 球头刀,沿 S 形中心线铣曲面槽,
    // 刀轴 A/B 连续摆动(±20°)。maxDepth=9(体素 200/512≈0.39mm,幂次级最接近 0.5mm)
    // 提分辨率以放大布尔/MC 负载,便于观察 CPU/GPU 占用(代价是逐段播放变慢)。
    opt.maxDepth = 9;
    opt.stepSize = 0.5;
    opt.subdivN = 0;
    opt.slerpDirections = false;
    setupScenario(makeBox({0, 0, 0}, {200, 80, 40}),
                  {makeTool(6.0, 3.0, 0.0, 10.0, 20.0)},
                  makeSProgram(), opt);
}

bool SimulationController::setupScenario(const camx::sim::TriMesh& stock,
                                         const std::vector<camx::sim::Tool>& tools,
                                         const std::vector<camx::sim::Instruction>& program,
                                         const camx::sim::SimOptions& opt)
{
    return initializeSimulation(stock, tools, program, opt);
}

bool SimulationController::initializeSimulation(const camx::sim::TriMesh& stock,
                                                const std::vector<camx::sim::Tool>& tools,
                                                const std::vector<camx::sim::Instruction>& program,
                                                const camx::sim::SimOptions& opt)
{
    if (!m_viewport) {
        setStatus(QStringLiteral("未绑定视口"));
        m_ready = false;
        emit readyChanged();
        return false;
    }

    m_stock = stock;
    m_tools = tools;
    m_program = program;
    m_opt = opt;

    m_cuts = camx::sim::buildCutPath(m_tools, m_program, m_opt);
    m_totalSteps = int(m_cuts.size());
    if (m_totalSteps == 0) {
        m_ready = false;
        setStatus(QStringLiteral("刀路无切削段"));
        emit totalStepsChanged();
        emit readyChanged();
        return false;
    }

    // 重建 setup 场景前先停掉旧 worker(worker 独占八叉树,不能跨场景复用)。
    shutdownEngine();

    // 初始化八叉树(GUI 线程一次性,~50ms),然后移交给 worker 线程独占。
    camx::sim::OctreeStock octree;
    octree.initialize(m_stock, m_opt.maxDepth, m_opt.errorK);

    m_currentStep = 0;
    m_playing = false;
    m_pendingCommands = 0;
    m_lastUpload = std::chrono::steady_clock::time_point{};  // epoch → 首帧必上传

    m_engine = new SimulationEngine();
    m_engine->handoff(m_stock, m_cuts, m_opt, std::move(octree), kDisplaySubdivN);
    m_engine->setPlaySubdivide(m_playSubdivide);  // 重建引擎后恢复「播放中细分」选项状态

    m_workerThread = std::make_unique<QThread>();
    m_engine->moveToThread(m_workerThread.get());
    QObject::connect(m_engine, &SimulationEngine::framePublished,
                     this, &SimulationController::onWorkerFrame, Qt::QueuedConnection);
    QObject::connect(m_engine, &SimulationEngine::playFinished,
                     this, &SimulationController::onPlayFinished, Qt::QueuedConnection);
    QObject::connect(m_engine, &SimulationEngine::commandDone,
                     this, &SimulationController::onCommandDone, Qt::QueuedConnection);
    QObject::connect(m_workerThread.get(), &QThread::finished,
                     m_engine, &QObject::deleteLater);
    m_workerThread->start();

    // 初始帧:显示毛坯 + 刀具置于首个切削段起点。
    m_viewport->simulationBegin(activeTool(), m_stock);
    m_viewport->simulationMoveTool(m_cuts.front().from);

    m_ready = true;
    setStatus(QStringLiteral("就绪：%1 个切削段").arg(m_totalSteps));
    emit totalStepsChanged();
    emit currentStepChanged();
    emit playingChanged();
    emit readyChanged();
    return true;
}

void SimulationController::shutdownEngine()
{
    if (!m_workerThread)
        return;
    if (m_engine)
        m_engine->requestStop();   // 打断可能仍在跑的播放循环
    m_workerThread->quit();
    m_workerThread->wait();        // 等 worker 事件循环退出;engine 由 finished→deleteLater 删除
    m_engine = nullptr;
    m_workerThread.reset();
}

void SimulationController::play()
{
    if (!m_ready) {
        setup();
        if (!m_ready)
            return;
    }
    if (m_playing || m_pendingCommands > 0)
        return;   // 已有命令在飞(含上一轮播放收尾),防重入竞态

    m_playing = true;
    emit playingChanged();
    setStatus(QStringLiteral("播放中"));
    ++m_pendingCommands;
    m_engine->startPlay();   // 复位停止标志(直接 atomic,免排队)
    QMetaObject::invokeMethod(m_engine, "cmdPlay", Qt::QueuedConnection);
}

void SimulationController::pause()
{
    if (!m_playing)
        return;
    m_playing = false;
    emit playingChanged();
    setStatus(QStringLiteral("已暂停"));
    m_engine->requestStop();  // 打断播放循环(直接 atomic,免排队,否则排队命令会死锁)
    ++m_pendingCommands;
    QMetaObject::invokeMethod(m_engine, "cmdShowFine", Qt::QueuedConnection);  // 停驻高模
}

void SimulationController::stepForward()
{
    if (!m_ready) {
        setup();
        if (!m_ready)
            return;
    }
    m_playing = false;
    emit playingChanged();
    m_engine->requestStop();  // 若正在播放,先打断
    ++m_pendingCommands;
    QMetaObject::invokeMethod(m_engine, "cmdStep", Qt::QueuedConnection, Q_ARG(int, 1));
}

void SimulationController::stepBackward()
{
    if (!m_ready)
        return;
    m_playing = false;
    emit playingChanged();
    m_engine->requestStop();
    ++m_pendingCommands;
    QMetaObject::invokeMethod(m_engine, "cmdStep", Qt::QueuedConnection, Q_ARG(int, -1));
}

void SimulationController::reset()
{
    m_playing = false;
    emit playingChanged();
    if (!m_ready)
        return;
    m_engine->requestStop();
    ++m_pendingCommands;
    QMetaObject::invokeMethod(m_engine, "cmdReset", Qt::QueuedConnection);
    setStatus(QStringLiteral("已重置"));
}

void SimulationController::seekTo(int step)
{
    if (!m_ready)
        return;
    // 进度条拖动会高频触发 onMoved:这里只做粗模快进(布尔重建),不叠加静态细分,
    // 保持拖动流畅;真正「停驻」后(暂停/单步/播放结束)才显示高模。
    m_playing = false;
    emit playingChanged();
    m_engine->requestStop();
    ++m_pendingCommands;
    QMetaObject::invokeMethod(m_engine, "cmdSeekTo", Qt::QueuedConnection, Q_ARG(int, step));
}

void SimulationController::onWorkerFrame()
{
    if (!m_engine)
        return;
    const SimulationEngine::Frame f = m_engine->latestFrame();

    if (f.step != m_currentStep) {
        m_currentStep = f.step;
        emit currentStepChanged();
    }

    if (!m_viewport || !f.mesh)
        return;

    // 播放中节流上传;单步/停驻/seek 时 m_playing=false,立即上传(最终帧必达)。
    const auto now = std::chrono::steady_clock::now();
    const bool throttled = m_playing && (now - m_lastUpload) < kUploadInterval;
    if (!throttled) {
        m_viewport->simulationShowWorkpiece(*f.mesh, f.lodCluster);
        m_viewport->simulationMoveTool(f.pose);
        m_lastUpload = now;
    }
}

void SimulationController::onPlayFinished()
{
    --m_pendingCommands;
    if (m_playing) {
        // 自然播完(非手动暂停/单步/seek/reset):停驻高模。
        m_playing = false;
        emit playingChanged();
        setStatus(QStringLiteral("仿真完成"));
        ++m_pendingCommands;
        QMetaObject::invokeMethod(m_engine, "cmdShowFine", Qt::QueuedConnection);
    }
    // 手动打断时 m_playing 已 false,对应方法已自行排队后续命令(如 cmdShowFine/cmdStep)。
}

void SimulationController::onCommandDone()
{
    --m_pendingCommands;
}
