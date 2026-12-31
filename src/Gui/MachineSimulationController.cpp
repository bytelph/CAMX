#include "Gui/MachineSimulationController.h"

#include "Gui/GraphicsViewport.h"
#include "Gui/SimulationController.h"

#include "Nc/nc_dialect.h"
#include "Sim/Demo/three_axis_demo.h"
#include "Sim/Machine/machine_cutting.h"
#include "Sim/Machine/machine_ik.h"
#include "Sim/Machine/machine_nc.h"
#include "Sim/Stock/stl_reader.h"
#include "Sim/Tool/revolved_profile.h"
#include "Sim/Tool/tool_display_mesh.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"

#include <QByteArray>
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QMetaObject>
#include <QTimer>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <exception>
#include <filesystem>
#include <string>
#include <utility>

namespace {

using camx::sim::kPi;

// 从目录收集 .qmch:直接子文件 + 一级子目录(*/*.qmch)。
QStringList scanMachineDir(const QString& dirPath)
{
    QStringList found;
    QDir dir(dirPath);
    if (!dir.exists()) return found;
    const auto addFrom = [&found](const QDir& d) {
        const QFileInfoList infos =
            d.entryInfoList(QStringList{QStringLiteral("*.qmch")}, QDir::Files, QDir::Name);
        for (const QFileInfo& fi : infos) found.append(fi.absoluteFilePath());
    };
    addFrom(dir);
    const QFileInfoList subs =
        dir.entryInfoList(QDir::Dirs | QDir::NoDotAndDotDot, QDir::Name);
    for (const QFileInfo& sub : subs) addFrom(QDir(sub.absoluteFilePath()));
    return found;
}

// QML 可能传 file:// URL,也可能把 "E:/..." 裸路径字符串隐式转成 QUrl(scheme="e")。
QString localPathFromUrl(const QUrl& url)
{
    if (url.isLocalFile()) {
        const QString local = url.toLocalFile();
        if (!local.isEmpty()) return QDir::fromNativeSeparators(local);
    }
    QString s = url.toString(QUrl::FullyDecoded);
    if (s.isEmpty()) return {};
    s = QDir::fromNativeSeparators(s);
    if (QDir::isAbsolutePath(s)) return s;
    // 额外容忍 Windows 盘符绝对路径(防止平台差异导致 isAbsolutePath 判定变化)。
    if (s.size() >= 3 && s.at(0).isLetter() && s.at(1) == QLatin1Char(':') &&
        s.at(2) == QLatin1Char('/')) {
        return s;
    }
    return {};
}

// 刀尖在原点、刀轴 +Z 的切削圆柱(z ∈ [0, length],半径 diameter/2,两端封口)。
// 之后由 buildToolDisplayMesh 追加刀杆/刀柄,再整体平移到主轴基准系(刀尖 z=-toolLength)。
camx::sim::TriMesh makeToolCylinderMesh(double diameter, double length, int seg = 24)
{
    using namespace camx::sim;
    const int n = std::max(3, seg);
    const double radius = diameter * 0.5;
    const double zBottom = 0.0;
    const double zTop = length;

    TriMesh mesh;
    mesh.vertices.reserve(static_cast<std::size_t>(2 * n + 2));
    for (int i = 0; i < n; ++i) {
        const double a = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(n);
        mesh.vertices.push_back({radius * std::cos(a), radius * std::sin(a), zBottom});
    }
    for (int i = 0; i < n; ++i) {
        const double a = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(n);
        mesh.vertices.push_back({radius * std::cos(a), radius * std::sin(a), zTop});
    }
    const std::uint32_t centerBottom = static_cast<std::uint32_t>(mesh.vertices.size());
    mesh.vertices.push_back({0.0, 0.0, zBottom});
    const std::uint32_t centerTop = static_cast<std::uint32_t>(mesh.vertices.size());
    mesh.vertices.push_back({0.0, 0.0, zTop});

    mesh.triangles.reserve(static_cast<std::size_t>(4 * n));
    for (int i = 0; i < n; ++i) {
        const int i1 = (i + 1) % n;
        const std::uint32_t b0 = static_cast<std::uint32_t>(i);
        const std::uint32_t b1 = static_cast<std::uint32_t>(i1);
        const std::uint32_t t0 = static_cast<std::uint32_t>(n + i);
        const std::uint32_t t1 = static_cast<std::uint32_t>(n + i1);
        // 侧壁(外法线径向向外)。
        mesh.triangles.push_back({b0, b1, t1});
        mesh.triangles.push_back({b0, t1, t0});
        // 底盖(-Z)/顶盖(+Z)。
        mesh.triangles.push_back({centerBottom, b1, b0});
        mesh.triangles.push_back({centerTop, t0, t1});
    }
    return mesh;
}

// 工件坐标系内的轴对齐毛坯盒网格(12 三角形,外法线朝外)。
camx::sim::TriMesh makeStockBoxMesh(double x0, double y0, double z0, double x1, double y1,
                                    double z1)
{
    using namespace camx::sim;
    TriMesh mesh;
    mesh.vertices = {{x0, y0, z0}, {x1, y0, z0}, {x1, y1, z0}, {x0, y1, z0},
                     {x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}};
    mesh.triangles = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7},
                      {0, 1, 5}, {0, 5, 4}, {2, 3, 7}, {2, 7, 6},
                      {0, 4, 7}, {0, 7, 3}, {1, 2, 6}, {1, 6, 5}};
    return mesh;
}

// 内置示例位姿流 + 每个输入位姿对应刀具（圆角半径）与工序起始标记。
// 工序起始位姿用于跳过工序之间的空行程切削（与普通仿真各工序独立扫掠一致）。
struct BuiltinDemoPlan {
    std::vector<camx::sim::ToolpathPoseSample> poses;
    std::vector<double> poseCornerRadius; // 0=平底刀，D/2=球头刀
    std::vector<bool> poseStartsOp;
};

void appendOpPoses(BuiltinDemoPlan& plan, const camx::sim::DemoOperation& op,
                   double cornerRadius)
{
    for (std::size_t i = 0; i < op.poses.size(); ++i) {
        camx::sim::ToolpathPoseSample s;
        s.pose = op.poses[i];
        plan.poses.push_back(s);
        plan.poseCornerRadius.push_back(cornerRadius);
        plan.poseStartsOp.push_back(i == 0);
    }
}

void appendPoseVector(BuiltinDemoPlan& plan, const std::vector<camx::sim::ToolPose>& poses,
                      double cornerRadius)
{
    for (std::size_t i = 0; i < poses.size(); ++i) {
        camx::sim::ToolpathPoseSample s;
        s.pose = poses[i];
        plan.poses.push_back(s);
        plan.poseCornerRadius.push_back(cornerRadius);
        plan.poseStartsOp.push_back(i == 0);
    }
}

// 按内置示例编号生成位姿流(与普通仿真的既有演示场景一致)。
BuiltinDemoPlan makeBuiltinDemoPlan(int kind, double toolDiameter)
{
    using namespace camx::sim;
    BuiltinDemoPlan plan;
    const double ballR = toolDiameter * 0.5;
    const auto cornerOf = [ballR](DemoOperation::ToolKind t) {
        return t == DemoOperation::ToolKind::BallEndMill ? ballR : 0.0;
    };
    switch (kind) {
    case 0: {
        const std::vector<ToolpathPoseSample> poses = makeDemoToolpathPoses(60);
        plan.poses = poses;
        plan.poseCornerRadius.assign(poses.size(), ballR);
        plan.poseStartsOp.assign(poses.size(), false);
        if (!plan.poseStartsOp.empty()) plan.poseStartsOp[0] = true;
        return plan;
    }
    case 1: {
        const ThreeAxisCombinedDemo demo = buildThreeAxisCombinedDemo(1.0);
        const DemoOperation* ops[] = {&demo.circleOp,   &demo.squareOp,  &demo.triangleOp,
                                      &demo.flatLineOp, &demo.ballLineOp, &demo.ballHoleOp};
        for (const DemoOperation* op : ops)
            appendOpPoses(plan, *op, cornerOf(op->tool));
        return plan;
    }
    case 2: {
        const ThreeAxisTwoLineDemo demo = buildThreeAxisTwoLineDemo(1.0, 10);
        appendOpPoses(plan, demo.flatOp, cornerOf(demo.flatOp.tool));
        appendOpPoses(plan, demo.ballOp, cornerOf(demo.ballOp.tool));
        return plan;
    }
    case 3: {
        const BallHoleDemo demo = buildBallHoleDemo(1.0, 12);
        appendOpPoses(plan, demo.op, cornerOf(demo.op.tool));
        return plan;
    }
    case 4: {
        const FlatCircleDemo demo = buildFlatCircleDemo(1.0, 48);
        appendOpPoses(plan, demo.op, cornerOf(demo.op.tool));
        return plan;
    }
    case 5: {
        const SquareRingDemo demo = buildSquareRingDemo(1.0, 12);
        appendOpPoses(plan, demo.op, cornerOf(demo.op.tool));
        return plan;
    }
    case 6: {
        const TriangleRingDemo demo = buildTriangleRingDemo(1.0, 12);
        appendOpPoses(plan, demo.op, cornerOf(demo.op.tool));
        return plan;
    }
    case 7:
        appendPoseVector(plan, makeFiveAxisSPoses(60), ballR);
        return plan;
    case 8: {
        const SLineDemo demo = buildSLineDemo(1.0, 12);
        appendOpPoses(plan, demo.op, 0.0);
        return plan;
    }
    default:
        return plan;
    }
}

void builtinDemoStockBox(int kind, double& xMax, double& yMax, double& zMax)
{
    switch (kind) {
    case 0: xMax = 200; yMax = 80; zMax = 40; return;
    case 1: xMax = 150; yMax = 80; zMax = 20; return;
    case 2: xMax = 100; yMax = 60; zMax = 20; return;
    case 3: xMax = 40; yMax = 40; zMax = 20; return;
    case 4:
    case 5:
    case 6: xMax = 100; yMax = 60; zMax = 20; return;
    case 7: xMax = 200; yMax = 80; zMax = 40; return;
    case 8: xMax = 100; yMax = 60; zMax = 20; return;
    default: xMax = 0; yMax = 0; zMax = 0; return;
    }
}

constexpr double kHolderLength = 60.0; // 刀柄长度(mm)
constexpr double kHolderRadius = 22.5; // 刀柄直径 45mm
constexpr double kShankLength = 50.0;  // 刀杆长度(mm，与切削部分同径)

// 刀具切削部分长度：直接使用输入 L（与普通 NC 实测案例一致的刀具有效切削长度）；
// 若圆角半径大于 L（球头刀半径），至少取半径以保证半球完整。
double machineCuttingLength(double toolDiameter, double toolLength, double cornerRadius)
{
    (void)toolDiameter;
    return std::max({0.1, toolLength, cornerRadius});
}

struct MachinePaint {
    float r = 0.45f, g = 0.55f, b = 0.65f;
    double transparency = 0.0;
    float ambient = 0.20f, diffuse = 0.80f, specular = 0.55f, shininess = 0.50f;
};

std::string lowerCopy(std::string s)
{
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

bool containsLower(const std::string& text, const std::string& needle)
{
    return text.find(needle) != std::string::npos;
}

bool isHermleMachine(const camx::sim::MachineDefinition& def)
{
    const std::string name = lowerCopy(def.name);
    const std::string src = lowerCopy(def.sourcePath);
    return containsLower(name, "hermle") || containsLower(name, "c42") ||
           containsLower(src, "hermle");
}

// 机床部件配色/材质：参考 Hermle C42 实机（深灰机身、蓝灰钣金、银色工作台、
// 红色标识）并整体提高与浅灰视口背景的对比度；其他机床按 qmch 颜色映射并
// 自动避开近背景色。
MachinePaint machinePaintFor(const camx::sim::MachineDefinition& def,
                             const camx::sim::MachineComponent& comp)
{
    using camx::sim::MachineComponentType;
    MachinePaint paint;
    const std::string name = lowerCopy(comp.name);

    if (isHermleMachine(def)) {
        paint.transparency = 0.0;
        // 补充加载的外壳/门/标识 STL（名称由文件名派生）。
        if (containsLower(name, "interior")) {
            paint = {0.30f, 0.37f, 0.46f, 0.0, 0.20f, 0.78f, 0.42f, 0.40f};
            return paint;
        }
        if (containsLower(name, "red")) {
            paint = {0.80f, 0.26f, 0.22f, 0.0, 0.22f, 0.80f, 0.55f, 0.50f};
            return paint;
        }
        if (containsLower(name, "grey")) {
            paint = {0.32f, 0.38f, 0.44f, 0.0, 0.20f, 0.78f, 0.45f, 0.40f};
            return paint;
        }
        if (containsLower(name, "fluid") || containsLower(name, "powerunit")) {
            paint = {0.42f, 0.50f, 0.59f, 0.0, 0.22f, 0.80f, 0.55f, 0.45f};
            return paint;
        }
        if (containsLower(name, "door")) {
            paint = {0.60f, 0.68f, 0.75f, 0.0, 0.24f, 0.80f, 0.60f, 0.52f};
            return paint;
        }
        if (containsLower(name, "enclosure")) {
            paint = {0.66f, 0.73f, 0.80f, 0.0, 0.24f, 0.80f, 0.55f, 0.48f};
            return paint;
        }
        if (name == "base") {
            paint = {0.40f, 0.49f, 0.59f, 0.0, 0.24f, 0.80f, 0.55f, 0.42f};
        } else if (name == "y") {
            paint = {0.62f, 0.70f, 0.79f, 0.0, 0.26f, 0.80f, 0.72f, 0.58f};
        } else if (name == "x") {
            paint = {0.32f, 0.54f, 0.74f, 0.0f, 0.24f, 0.80f, 0.68f, 0.55f};
        } else if (name == "z") {
            paint = {0.52f, 0.68f, 0.78f, 0.0f, 0.26f, 0.80f, 0.80f, 0.68f};
        } else if (containsLower(name, "spindle")) {
            paint = {0.38f, 0.44f, 0.52f, 0.0f, 0.22f, 0.76f, 0.86f, 0.82f};
        } else if (name == "a") {
            paint = {0.36f, 0.56f, 0.66f, 0.0f, 0.24f, 0.80f, 0.72f, 0.60f};
        } else if (name == "c") {
            paint = {0.70f, 0.78f, 0.86f, 0.0f, 0.28f, 0.84f, 0.92f, 0.82f};
        } else if (name == "attachment" || name == "tool") {
            paint = {0.24f, 0.58f, 0.76f, 0.0f, 0.24f, 0.80f, 0.62f, 0.58f};
        } else if (containsLower(name, "turret")) {
            paint = {0.46f, 0.56f, 0.66f, 0.0f, 0.24f, 0.80f, 0.66f, 0.56f};
        } else {
            paint = {0.44f, 0.55f, 0.66f, 0.0f, 0.24f, 0.80f, 0.62f, 0.52f};
        }
        return paint;
    }

    // 通用机床：沿用 qmch 颜色，但压低与背景接近的浅灰/白色并区分材质。
    float r = comp.appearance.r, g = comp.appearance.g, b = comp.appearance.b;
    const float lum = 0.2126f * r + 0.7152f * g + 0.0722f * b;
    const float mx = std::max({r, g, b}), mn = std::min({r, g, b});
    const float sat = mx > 1e-6f ? (mx - mn) / mx : 0.0f;
    if (lum > 0.62f && sat < 0.20f) {
        // 近白/浅灰：改为冷调工业蓝灰，避免与视口浅灰背景混在一起。
        r = 0.45f; g = 0.56f; b = 0.67f;
    } else if (lum > 0.78f) {
        r *= 0.85f; g *= 0.85f; b *= 0.85f;
    }
    paint.r = r; paint.g = g; paint.b = b;
    const bool outer = comp.type == MachineComponentType::Enclosure ||
                       comp.type == MachineComponentType::Door;
    paint.transparency =
        (comp.draw == camx::sim::DrawStyle::Translucent && outer) ? 0.55 : 0.0;

    switch (comp.type) {
    case MachineComponentType::Base:
        paint.ambient = 0.20f; paint.diffuse = 0.78f; paint.specular = 0.48f;
        paint.shininess = 0.38f;
        break;
    case MachineComponentType::Linear:
        paint.ambient = 0.18f; paint.diffuse = 0.78f; paint.specular = 0.62f;
        paint.shininess = 0.55f;
        break;
    case MachineComponentType::Rotary:
        paint.ambient = 0.22f; paint.diffuse = 0.80f; paint.specular = 0.80f;
        paint.shininess = 0.72f;
        break;
    case MachineComponentType::Spindle:
        paint.ambient = 0.16f; paint.diffuse = 0.70f; paint.specular = 0.80f;
        paint.shininess = 0.75f;
        break;
    default:
        paint.ambient = 0.22f; paint.diffuse = 0.80f; paint.specular = 0.45f;
        paint.shininess = 0.42f;
        break;
    }
    return paint;
}

QString builtinDemoLabel(int kind)
{
    switch (kind) {
    case 0: return QStringLiteral("五轴位姿示例");
    case 1: return QStringLiteral("三轴综合");
    case 2: return QStringLiteral("三轴双刀");
    case 3: return QStringLiteral("球头下刀");
    case 4: return QStringLiteral("平底刀铣圆");
    case 5: return QStringLiteral("平底刀铣方");
    case 6: return QStringLiteral("平底刀铣三角");
    case 7: return QStringLiteral("五轴 S 件");
    case 8: return QStringLiteral("平底刀铣S线");
    default: return QStringLiteral("内置示例");
    }
}

} // namespace

MachineSimulationController::MachineSimulationController(QObject* parent) : QObject(parent)
{
    m_timer = new QTimer(this);
    m_timer->setInterval(16);
    connect(m_timer, &QTimer::timeout, this, &MachineSimulationController::onPlaybackTick);

    m_doorTimer = new QTimer(this);
    m_doorTimer->setInterval(16);
    connect(m_doorTimer, &QTimer::timeout, this, &MachineSimulationController::onDoorTick);
}

MachineSimulationController::~MachineSimulationController()
{
    m_cancel.store(true);
    ++m_generation;
    if (m_timer) m_timer->stop();
    if (m_doorTimer) m_doorTimer->stop();
    if (m_thread.joinable()) m_thread.join();
}

void MachineSimulationController::setViewport(GraphicsViewport* viewport)
{
    if (m_viewport == viewport) return;
    m_viewport = viewport;
    if (m_viewport) {
        m_viewport->machineSetToolVisible(m_showTool);
        m_viewport->machineSetStockVisible(m_showStock);
        if (m_workpieceMesh && !m_workpieceMesh->triangles.empty())
            m_viewport->machineSetWorkpieceMesh(*m_workpieceMesh);
        updateWorkpieceDisplay();
    }
    emit viewportChanged();
}

void MachineSimulationController::setSecondaryViewport(GraphicsViewport* viewport)
{
    if (m_secondaryViewport == viewport) return;
    m_secondaryViewport = viewport;
    if (m_secondaryViewport) {
        if (m_workpieceMesh && !m_workpieceMesh->triangles.empty()) {
            m_secondaryViewport->machineSetWorkpieceMesh(*m_workpieceMesh);
            m_secondaryViewport->machineSetWorkpiecePose(camx::sim::Mat4::identity());
        }
        updateWorkpieceDisplay();
    }
    emit secondaryViewportChanged();
}

void MachineSimulationController::setStatus(const QString& text)
{
    if (m_status == text) return;
    m_status = text;
    emit statusChanged();
}

void MachineSimulationController::setMachineName(const QString& text)
{
    if (m_machineName == text) return;
    m_machineName = text;
    emit machineNameChanged();
}

void MachineSimulationController::setMachineInfo(const QString& text)
{
    if (m_machineInfo == text) return;
    m_machineInfo = text;
    emit machineInfoChanged();
}

void MachineSimulationController::setBusy(bool on)
{
    if (m_busy == on) return;
    m_busy = on;
    emit busyChanged();
}

void MachineSimulationController::setTimelinePlaying(bool on)
{
    if (m_timelinePlaying == on) return;
    m_timelinePlaying = on;
    emit timelinePlayingChanged();
}

void MachineSimulationController::reportError(const QString& message)
{
    setStatus(message);
    emit errorOccurred(message);
}

int MachineSimulationController::displayStep() const
{
    if (m_useCuttingTimeline && m_cutting) return m_cutting->displayStep();
    return m_displayStep;
}

int MachineSimulationController::totalSteps() const
{
    if (m_useCuttingTimeline && m_cutting) return m_cutting->totalSteps();
    return m_totalSteps;
}

bool MachineSimulationController::scrubEnabled() const
{
    if (m_useCuttingTimeline && m_cutting) return m_cutting->scrubEnabled();
    return m_samples.size() > 1;
}

bool MachineSimulationController::timelinePlaying() const
{
    if (m_useCuttingTimeline && m_cutting) return m_cutting->timelinePlaying();
    return m_timelinePlaying;
}

qreal MachineSimulationController::playbackSpeed() const
{
    if (m_useCuttingTimeline && m_cutting) return m_cutting->playbackSpeed();
    return m_playbackSpeed;
}

void MachineSimulationController::setPlaybackSpeed(qreal speed)
{
    qreal v = speed;
    if (!(v > 0.0)) v = 0.02; // NaN / <=0 → 最小速度
    v = std::clamp(v, qreal(0.02), qreal(1.0));
    if (m_useCuttingTimeline && m_cutting) {
        m_cutting->setPlaybackSpeed(v);
        emit playbackSpeedChanged();
        return;
    }
    if (qFuzzyCompare(m_playbackSpeed, v)) return;
    m_playbackSpeed = v;
    emit playbackSpeedChanged();
}

void MachineSimulationController::setCuttingController(QObject* controller)
{
    if (controller == m_cuttingObject) return;
    if (m_cutting) {
        QObject::disconnect(m_cutting, nullptr, this, nullptr);
    }
    m_cuttingObject = controller;
    m_cutting = qobject_cast<SimulationController*>(controller);
    if (m_cutting) {
        connect(m_cutting,&SimulationController::machineSampleChanged,this,[this](double index) {
            if (m_machineVisible && m_cutting && m_cutting->machineCutting())
                applyFractionalSample(index);
        });
        connect(m_cutting,&SimulationController::toolStateChanged,this,[this] {
            if (m_machineVisible && m_cutting && !m_cutting->machineCutting())
                followSimulationPose();
        });
        connect(m_cutting, &SimulationController::displayStepChanged, this, [this]() {
            if (!m_cutting) return;
            if (m_machineVisible) {
                if (m_cutting->machineCutting())
                    applyDisplayStep(m_cutting->displayStep());
                else
                    followSimulationPose();
            }
            m_displayStep = m_cutting->displayStep();
            m_totalSteps = m_cutting->totalSteps();
            emit displayStepChanged();
        });
        connect(m_cutting, &SimulationController::totalStepsChanged, this, [this]() {
            if (!m_cutting) return;
            m_totalSteps = m_cutting->totalSteps();
            emit totalStepsChanged();
        });
        connect(m_cutting, &SimulationController::scrubEnabledChanged, this, [this]() {
            if (m_useCuttingTimeline) emit scrubEnabledChanged();
        });
        connect(m_cutting, &SimulationController::timelinePlayingChanged, this, [this]() {
            if (m_useCuttingTimeline) emit timelinePlayingChanged();
        });
        connect(m_cutting, &SimulationController::playbackSpeedChanged, this, [this]() {
            if (m_useCuttingTimeline) emit playbackSpeedChanged();
        });
        connect(m_cutting, &SimulationController::statusChanged, this, [this]() {
            if (!m_useCuttingTimeline || !m_cutting) return;
            if (!m_cutting->status().isEmpty()) setStatus(m_cutting->status());
        });
        connect(m_cutting, &SimulationController::showToolChanged, this, [this]() {
            if (!m_cutting) return;
            if (m_showTool != m_cutting->showTool()) {
                m_showTool = m_cutting->showTool();
                emit showToolChanged();
            }
        });
    }
    emit cuttingControllerChanged();
}

void MachineSimulationController::setShowEnclosure(bool show)
{
    if (m_showEnclosure == show) return;
    m_showEnclosure = show;
    emit showEnclosureChanged();
    applyEnclosureVisibility();
}

void MachineSimulationController::setShowTool(bool show)
{
    if (m_showTool == show) return;
    m_showTool = show;
    // 刀具显示与普通仿真共用同一状态（仿真控制器持有刀具对象）。
    if (m_cutting)
        m_cutting->setShowTool(show);
    else if (m_viewport)
        m_viewport->machineSetToolVisible(show);
    emit showToolChanged();
}

void MachineSimulationController::setShowStock(bool show)
{
    if (m_showStock == show) return;
    m_showStock = show;
    if (m_cutting) m_cutting->setStockVisible(show);
    if (m_viewport) {
        // 静态毛坯仅用于无共享分页时的回退路径。
        m_viewport->machineSetStockVisible(show && m_machineVisible && m_staticStockActive);
    }
    emit showStockChanged();
}

void MachineSimulationController::setShowWorkpiece(bool show)
{
    if (m_showWorkpiece == show) return;
    m_showWorkpiece = show;
    updateWorkpieceDisplay();
    emit showWorkpieceChanged();
}

void MachineSimulationController::setWorkpieceModel(const QUrl& url)
{
    const QString path = localPathFromUrl(url);
    if (path.isEmpty()) {
        m_workpieceMesh.reset();
        m_workpiecePath.clear();
        if (m_viewport) {
            m_viewport->machineSetWorkpieceMesh(camx::sim::TriMesh{});
            m_viewport->machineSetWorkpieceVisible(false);
        }
        if (m_secondaryViewport) {
            m_secondaryViewport->machineSetWorkpieceMesh(camx::sim::TriMesh{});
            m_secondaryViewport->machineSetWorkpieceVisible(false);
        }
        return;
    }
    const camx::sim::StlReadResult stl =
        camx::sim::readStlFile(std::filesystem::path(path.toStdWString()));
    if (!stl.ok || stl.mesh.triangles.empty()) {
        reportError(QStringLiteral("工件模型 STL 读取失败：%1")
                        .arg(stl.error.empty()
                                 ? QStringLiteral("无有效三角形")
                                 : QString::fromStdString(stl.error)));
        return;
    }
    m_workpieceMesh = std::make_shared<camx::sim::TriMesh>(stl.mesh);
    m_workpiecePath = path;
    if (m_viewport) m_viewport->machineSetWorkpieceMesh(*m_workpieceMesh);
    if (m_secondaryViewport) {
        m_secondaryViewport->machineSetWorkpieceMesh(*m_workpieceMesh);
        m_secondaryViewport->machineSetWorkpiecePose(camx::sim::Mat4::identity());
    }
    updateWorkpieceDisplay();
}

void MachineSimulationController::updateWorkpieceDisplay()
{
    camx::sim::Mat4 pose = camx::sim::Mat4::identity();
    if (m_import && m_import->ok && !m_import->definition.components.empty() &&
        m_machineVisible) {
        const camx::sim::AxisValues axes =
            m_hasLastAxes ? m_lastAxes
                          : camx::sim::initialAxisValues(m_import->definition);
        const camx::sim::KinematicsState state = camx::sim::evaluateKinematics(
            m_import->definition, axes,
            camx::sim::KinematicsOptions{m_activeToolLength, m_workpieceOffset});
        pose = state.workpieceWorld;
    }
    // 理论工件在机床视图与普通仿真视图中都显示（普通视图为工件坐标系单位矩阵）。
    const bool visible = m_showWorkpiece && m_workpieceMesh &&
                         !m_workpieceMesh->triangles.empty();
    if (m_viewport) {
        m_viewport->machineSetWorkpiecePose(pose);
        m_viewport->machineSetWorkpieceVisible(visible);
    }
    if (m_secondaryViewport) {
        m_secondaryViewport->machineSetWorkpiecePose(camx::sim::Mat4::identity());
        m_secondaryViewport->machineSetWorkpieceVisible(visible);
    }
}

void MachineSimulationController::setMachineVisible(bool visible)
{
    if (m_machineVisible == visible) return;
    m_machineVisible = visible;
    applyEnclosureVisibility();
    applyStaticStockVisibility();
    updateWorkpieceDisplay();
    if (m_viewport) {
        if (!m_machineVisible) {
            // 普通仿真视图：只把机床拿掉，毛坯/刀具回到工件坐标系（状态保留）。
            m_viewport->machineSetStockVisible(false);
            m_viewport->simulationSetStockPose(camx::sim::Mat4::identity());
        }
    }
    if (m_machineVisible) {
        if (m_cutting && m_cutting->machineCutting())
            applyDisplayStep(m_cutting->displayStep());
        else
            followSimulationPose();
    }
    emit machineVisibleChanged();
}

void MachineSimulationController::setDoorOpen(bool open)
{
    if (m_doorOpen == open) return;
    m_doorOpen = open;
    if (m_doorSwings.empty()) {
        m_doorProgress = open ? 1.0 : 0.0;
        emit doorOpenChanged();
        return;
    }
    m_doorClock.restart();
    if (m_doorTimer) m_doorTimer->start();
    emit doorOpenChanged();
}

void MachineSimulationController::onDoorTick()
{
    const double dt =
        m_doorClock.isValid() ? static_cast<double>(m_doorClock.restart()) / 1000.0
                              : 0.016;
    const double target = m_doorOpen ? 1.0 : 0.0;
    const double step = std::clamp(dt, 0.0, 0.1) / 0.45; // 约 0.45 s 完成开/关门
    if (m_doorProgress < target)
        m_doorProgress = std::min(target, m_doorProgress + step);
    else
        m_doorProgress = std::max(target, m_doorProgress - step);
    if (m_viewport && m_import) {
        if (m_hasLastAxes)
            applyAxes(m_lastAxes);
        else
            applyAxes(camx::sim::initialAxisValues(m_import->definition));
    }
    if (std::fabs(m_doorProgress - target) <= 1e-6) {
        m_doorProgress = target;
        if (m_doorTimer) m_doorTimer->stop();
    }
}

camx::sim::Mat4 MachineSimulationController::doorTransformForComponent(
    int componentIndex) const
{
    if (m_doorProgress <= 1e-9 || m_doorSwings.empty() || !m_import)
        return camx::sim::Mat4::identity();
    const auto& comps = m_import->definition.components;
    const int n = static_cast<int>(comps.size());
    int cur = componentIndex;
    int guard = 0;
    while (cur >= 0 && cur < n && guard++ <= n) {
        for (const DoorSwing& swing : m_doorSwings) {
            if (swing.componentIndex != cur) continue;
            const double t = m_doorProgress * m_doorProgress * (3.0 - 2.0 * m_doorProgress);
            return camx::sim::Mat4::translation(swing.translation * t);
        }
        cur = comps[static_cast<std::size_t>(cur)].parent;
    }
    return camx::sim::Mat4::identity();
}

void MachineSimulationController::applyStaticStockVisibility()
{
    if (!m_viewport) return;
    m_viewport->machineSetStockVisible(m_showStock && m_machineVisible && m_staticStockActive);
}

QStringList MachineSimulationController::discoverMachineFiles() const
{
    QStringList files;

    const QString envPath = qEnvironmentVariable("CAMX_MACHINE_LIBRARY").trimmed();
    if (!envPath.isEmpty()) files = scanMachineDir(envPath);

    if (files.isEmpty()) {
        const QStringList roots{QCoreApplication::applicationDirPath(), QDir::currentPath()};
        for (const QString& root : roots) {
            QDir dir(root);
            for (int level = 0; level <= 6; ++level) {
                const QString candidate = dir.absoluteFilePath(QStringLiteral("library/machine"));
                if (QDir(candidate).exists()) {
                    files.append(scanMachineDir(candidate));
                    break;
                }
                if (!dir.cdUp()) break;
            }
        }
    }

    files.removeDuplicates();
    files.sort();
    return files;
}

void MachineSimulationController::loadMachine(const QUrl& qmchUrl)
{
    const QString path = localPathFromUrl(qmchUrl);
    if (path.isEmpty()) {
        reportError(QStringLiteral("无法获取机床文件路径"));
        return;
    }
    if (m_busy) {
        reportError(QStringLiteral("正在处理中，请稍候"));
        return;
    }

    // 切换机床前停止正在运行的机床切削仿真，避免旧轨迹继续驱动新机床。
    const bool hadCutting = m_useCuttingTimeline;
    m_useCuttingTimeline = false;
    m_sampleToolCorner.clear();
    m_currentToolCorner = -1.0;
    if (m_cutting && (hadCutting || m_cutting->running())) m_cutting->reset();

    m_cancel.store(true);
    if (m_thread.joinable()) m_thread.join();
    m_cancel.store(false);

    const std::uint64_t gen = ++m_generation;
    setBusy(true);
    setStatus(QStringLiteral("正在加载机床：%1 …").arg(QFileInfo(path).fileName()));

    const std::wstring wpath = path.toStdWString();
    m_thread = std::thread([this, gen, wpath]() {
        camx::sim::QmchImportResult res;
        try {
            res = camx::sim::importQmch(std::filesystem::path(wpath));
        } catch (const std::exception& e) {
            res.ok = false;
            res.error = std::string("导入异常：") + e.what();
        } catch (...) {
            res.ok = false;
            res.error = "导入异常：未知错误";
        }
        if (m_cancel.load()) return;
        auto resPtr = std::make_shared<camx::sim::QmchImportResult>(std::move(res));
        QMetaObject::invokeMethod(
            this,
            [this, gen, resPtr]() {
                if (gen != m_generation.load()) return;
                onMachineImported(gen, std::move(*resPtr));
            },
            Qt::QueuedConnection);
    });
}

void MachineSimulationController::onMachineImported(std::uint64_t generation,
                                                    camx::sim::QmchImportResult result)
{
    if (generation != m_generation.load()) return;
    if (!result.ok) {
        const QString message =
            QStringLiteral("机床加载失败：%1")
                .arg(result.error.empty() ? QStringLiteral("未知错误")
                                          : QString::fromStdString(result.error));
        reportError(message);
        setBusy(false);
        return;
    }

    auto imported = std::make_shared<camx::sim::QmchImportResult>(std::move(result));
    const camx::sim::MachineDefinition& def = imported->definition;

    std::vector<MachinePartMesh> parts;
    std::vector<int> partIndices;
    parts.reserve(def.components.size());
    partIndices.reserve(def.components.size());
    for (std::size_t i = 0; i < def.components.size(); ++i) {
        if (i >= imported->componentMeshes.size()) continue;
        const camx::sim::TriMesh& mesh = imported->componentMeshes[i];
        if (mesh.vertices.empty() || mesh.triangles.empty()) continue;
        const camx::sim::MachineComponent& comp = def.components[i];

        MachinePartMesh part;
        part.id = static_cast<int>(i);
        part.mesh = mesh;
        const MachinePaint paint = machinePaintFor(def, comp);
        part.r = paint.r;
        part.g = paint.g;
        part.b = paint.b;
        part.transparency = paint.transparency;
        part.ambient = paint.ambient;
        part.diffuse = paint.diffuse;
        part.specular = paint.specular;
        part.shininess = paint.shininess;
        part.visible = false; // 由 applyEnclosureVisibility 统一设置
        parts.push_back(std::move(part));
        partIndices.push_back(static_cast<int>(i));
    }
    // 显示使用按 ModelMatrix 预变换合并后的 componentMeshes;定义内原始 STL
    // 仅解析时用于诊断,清空以免与显示网格重复驻留内存。
    for (camx::sim::MachineComponent& comp : imported->definition.components)
        comp.meshes.clear();

    m_import = imported;
    m_partComponentIndex = std::move(partIndices);
    m_topology = camx::sim::classifyTopology(def);
    m_toolLength = 0.0;
    m_activeToolLength = 0.0;
    m_toolDiameter = 12.0;
    m_workpieceOffset = camx::sim::Vec3{0, 0, 0};
    m_pendingStock.reset();
    m_staticStockActive = false;
    m_hasLastAxes = false;

    // 计算可开启的主门（Hermle 双开门为左右平移门：左门左移、右门右移）。
    m_doorSwings.clear();
    if (m_doorTimer) m_doorTimer->stop();
    m_doorProgress = 0.0;
    if (m_doorOpen) {
        m_doorOpen = false;
        emit doorOpenChanged();
    }
    if (isHermleMachine(def)) {
        for (int i = 0; i < static_cast<int>(def.components.size()); ++i) {
            if (i >= static_cast<int>(imported->componentMeshes.size())) continue;
            const std::string lower = lowerCopy(def.components[static_cast<std::size_t>(i)].name);
            if (lower.find("red") != std::string::npos ||
                lower.find("toolchange") != std::string::npos)
                continue;
            const bool left = lower.find("door_left") != std::string::npos;
            const bool right = lower.find("door_right") != std::string::npos;
            if (!left && !right) continue;
            const camx::sim::TriMesh& mesh =
                imported->componentMeshes[static_cast<std::size_t>(i)];
            if (mesh.vertices.empty() || mesh.triangles.empty()) continue;
            const camx::sim::Aabb b = mesh.boundingBox();
            if (b.empty()) continue;
            const double width = b.max.x - b.min.x;
            DoorSwing swing;
            swing.componentIndex = i;
            // 平移门：左门向 -X、右门向 +X 滑开约 90% 门宽。
            swing.translation = camx::sim::Vec3{
                (left ? -1.0 : 1.0) * width * 0.9, 0.0, 0.0};
            m_doorSwings.push_back(swing);
        }
    }

    if (m_viewport) {
        m_viewport->machineClear();
        m_viewport->machineSetParts(std::move(parts));
        if (m_workpieceMesh && !m_workpieceMesh->triangles.empty()) {
            m_viewport->machineSetWorkpieceMesh(*m_workpieceMesh);
            if (m_secondaryViewport)
                m_secondaryViewport->machineSetWorkpieceMesh(*m_workpieceMesh);
        }
        applyEnclosureVisibility();
        // 应用部件初始姿态(Position/Rotation/InitValue 正向运动学)；
        // 若已有普通仿真刀具位姿则逆解对齐到该位姿（模式切换/共享状态）。
        applyAxes(camx::sim::initialAxisValues(def));
        updateWorkpieceDisplay();
        if (m_machineVisible && m_cutting && m_cutting->hasToolPose() &&
            !m_cutting->machineCutting()) {
            followSimulationPose();
        }
        if (m_machineVisible) m_viewport->machineFitAll();
    }

    // 清空旧轨迹。
    m_timer->stop();
    setTimelinePlaying(false);
    m_samples.clear();
    m_displayStep = 0;
    m_totalSteps = 0;
    emit displayStepChanged();
    emit totalStepsChanged();
    emit scrubEnabledChanged();

    setMachineName(QString::fromStdString(def.name));
    QString info = QStringLiteral("%1 · %2 · %3 部件")
                       .arg(QString::fromStdString(camx::sim::toString(m_topology)))
                       .arg(QString::fromStdString(def.machineType))
                       .arg(static_cast<int>(def.components.size()));
    if (!imported->warnings.empty()) {
        info += QStringLiteral(" · %1 条警告")
                    .arg(static_cast<int>(imported->warnings.size()));
    }
    setMachineInfo(info);

    setBusy(false);
    setStatus(QStringLiteral("机床已加载：%1").arg(m_machineName));
    emit machineLoaded();
}

void MachineSimulationController::startNc(const QUrl& ncUrl, double toolLength,
                                          double toolDiameter, double offsetX, double offsetY,
                                          double offsetZ)
{
    startNcWithBlank(ncUrl, QUrl(), toolLength, toolDiameter, 0.0, offsetX, offsetY, offsetZ);
}

void MachineSimulationController::startNcWithBlank(const QUrl& ncUrl, const QUrl& blankUrl,
                                                   double toolLength, double toolDiameter,
                                                   double toolCornerRadius, double offsetX,
                                                   double offsetY, double offsetZ)
{
    if (!m_import || !m_import->ok || m_import->definition.components.empty()) {
        reportError(QStringLiteral("请先加载机床"));
        return;
    }
    if (m_busy) {
        reportError(QStringLiteral("正在处理中，请稍候"));
        return;
    }
    const QString path = localPathFromUrl(ncUrl);
    if (path.isEmpty()) {
        reportError(QStringLiteral("请选择 NC 程序文件"));
        return;
    }
    const QString blankPath = localPathFromUrl(blankUrl);
    startTrajectory(-1, path, blankPath, toolLength, toolDiameter, toolCornerRadius,
                    camx::sim::Vec3{offsetX, offsetY, offsetZ});
}

void MachineSimulationController::startDemoPoses(double toolLength, double toolDiameter,
                                                 double offsetX, double offsetY, double offsetZ)
{
    startBuiltinDemo(0, toolLength, toolDiameter, offsetX, offsetY, offsetZ);
}

void MachineSimulationController::startThreeAxisDemoPoses(double toolLength,
                                                          double toolDiameter,
                                                          double offsetX, double offsetY,
                                                          double offsetZ)
{
    startBuiltinDemo(1, toolLength, toolDiameter, offsetX, offsetY, offsetZ);
}

void MachineSimulationController::startBuiltinDemo(int kind, double toolLength,
                                                   double toolDiameter, double offsetX,
                                                   double offsetY, double offsetZ)
{
    if (!m_import || !m_import->ok || m_import->definition.components.empty()) {
        reportError(QStringLiteral("请先加载机床"));
        return;
    }
    if (m_busy) {
        reportError(QStringLiteral("正在处理中，请稍候"));
        return;
    }
    if (kind < 0 || kind > 8) {
        reportError(QStringLiteral("未知的内置示例"));
        return;
    }
    startTrajectory(kind, QString(), QString(), toolLength, toolDiameter, 0.0,
                    camx::sim::Vec3{offsetX, offsetY, offsetZ});
}

void MachineSimulationController::startTrajectory(int demoSource, const QString& ncPath,
                                                  const QString& blankPath,
                                                  double toolLength, double toolDiameter,
                                                  double toolCornerRadius,
                                                  const camx::sim::Vec3& offset)
{
    if (!m_import || !m_import->ok || m_import->definition.components.empty()) {
        reportError(QStringLiteral("请先加载机床"));
        return;
    }
    if (m_busy) {
        reportError(QStringLiteral("正在处理中，请稍候"));
        return;
    }
    if (!(toolLength > 0.0) || !std::isfinite(toolLength) || !(toolDiameter > 0.0) ||
        !std::isfinite(toolDiameter) || !std::isfinite(toolCornerRadius) ||
        toolCornerRadius < 0.0 ||
        toolCornerRadius > toolDiameter * 0.5 + 1e-6 || !std::isfinite(offset.x) ||
        !std::isfinite(offset.y) || !std::isfinite(offset.z)) {
        reportError(QStringLiteral(
            "刀具参数非法：需满足 L>0、D>0、0≤R≤D/2，且偏置为有限数"));
        return;
    }
    if (demoSource < 0 && ncPath.isEmpty()) {
        reportError(QStringLiteral("请选择 NC 程序文件"));
        return;
    }

    // 主轴到刀尖总长 = 刀柄(60) + 刀杆(50) + 切削部分长度。
    const double cuttingLen = machineCuttingLength(toolDiameter, toolLength, toolCornerRadius);
    const double effectiveToolLength = kHolderLength + kShankLength + cuttingLen;

    // 毛坯:内置示例使用与既有案例一致的毛坯盒;NC 模式可选加载毛坯 STL。
    std::shared_ptr<const camx::sim::TriMesh> stock;
    if (demoSource >= 0) {
        double xMax = 0.0, yMax = 0.0, zMax = 0.0;
        builtinDemoStockBox(demoSource, xMax, yMax, zMax);
        if (xMax > 0.0 && yMax > 0.0 && zMax > 0.0) {
            stock = std::make_shared<camx::sim::TriMesh>(
                makeStockBoxMesh(0, 0, 0, xMax, yMax, zMax));
        }
    } else if (!blankPath.isEmpty()) {
        const camx::sim::StlReadResult stl =
            camx::sim::readStlFile(std::filesystem::path(blankPath.toStdWString()));
        if (!stl.ok || stl.mesh.triangles.empty()) {
            reportError(QStringLiteral("毛坯 STL 读取失败：%1")
                            .arg(stl.error.empty()
                                     ? QStringLiteral("无有效三角形")
                                     : QString::fromStdString(stl.error)));
            return;
        }
        stock = std::make_shared<camx::sim::TriMesh>(stl.mesh);
    }
    m_pendingStock = stock;

    // 停止上一轮机床切削/轨迹并清理其毛坯页显示。
    m_useCuttingTimeline = false;
    m_sampleToolCorner.clear();
    m_currentToolCorner = -1.0;
    if (m_cutting) m_cutting->reset();

    m_cancel.store(true);
    if (m_thread.joinable()) m_thread.join();
    m_cancel.store(false);

    const std::uint64_t gen = ++m_generation;
    setBusy(true);
    clearTrajectory();
    if (m_viewport) m_viewport->simulationClear();
    m_toolDiameter = toolDiameter;
    m_workpieceOffset = offset;
    setStatus(demoSource >= 0
                  ? QStringLiteral("正在准备内置%1刀路示例…").arg(builtinDemoLabel(demoSource))
                  : QStringLiteral("正在解析 NC 并构建轨迹：%1 …")
                        .arg(QFileInfo(ncPath).fileName()));

    std::shared_ptr<const camx::sim::MachineDefinition> def(
        m_import, &m_import->definition);

    std::map<int, double> lengths;
    if (demoSource < 0 && m_cutting) {
        for (const auto& entry : m_cutting->collisionOptions().assemblies)
            lengths[entry.first] = entry.second.empty() ? cuttingLen : entry.second.back().top;
    }
    m_thread = std::thread([this, gen, demoSource, ncPath, def, effectiveToolLength, lengths,
                            toolDiameter, toolCornerRadius, offset]() {
        camx::sim::MachineTrajectory traj;
        auto poseCorner = std::make_shared<std::vector<double>>();
        auto poseStartsOp = std::make_shared<std::vector<bool>>();
        try {
            camx::sim::MachineTrajectoryOptions opts;
            opts.toolLength = effectiveToolLength;
            opts.assemblyLengths = lengths;
            opts.workpieceOffset = offset;
            opts.checkLimits = true;
            if (demoSource >= 0) {
                if (!m_cancel.load()) {
                    BuiltinDemoPlan plan = makeBuiltinDemoPlan(demoSource, toolDiameter);
                    *poseCorner = std::move(plan.poseCornerRadius);
                    *poseStartsOp = std::move(plan.poseStartsOp);
                    traj = camx::sim::buildTrajectoryFromPoses(*def, plan.poses, opts);
                }
            } else {
                QFile file(ncPath);
                if (!file.open(QIODevice::ReadOnly)) {
                    traj.ok = false;
                    traj.error =
                        QStringLiteral("无法打开 NC 文件：%1").arg(ncPath).toStdString();
                } else {
                    const QByteArray bytes = file.readAll();
                    file.close();
                    if (!m_cancel.load()) {
                        const std::string text(bytes.constData(),
                                               static_cast<std::size_t>(bytes.size()));
                        // 多方言自动识别(标准 G 代码 / 海德汉，可经注册表扩展)。
                        const std::string pathHint =
                            QFileInfo(ncPath).fileName().toStdString();
                        const camx::nc::Program ncProgram =
                            camx::nc::DialectRegistry::instance().parseText(text, pathHint);
                        if (!ncProgram.ok) {
                            traj.ok = false;
                            traj.error = ncProgram.error.empty()
                                             ? std::string("NC 解析失败")
                                             : ncProgram.error;
                        } else {
                            const camx::sim::MachineNcProgram program =
                                camx::sim::machineNcFromNc(ncProgram, *def);
                            traj = camx::sim::buildTrajectoryFromNc(*def, program, opts);
                        }
                    }
                }
            }
        } catch (const std::exception& e) {
            traj.ok = false;
            traj.error = std::string("异常：") + e.what();
        } catch (...) {
            traj.ok = false;
            traj.error = "异常：未知错误";
        }
        if (m_cancel.load()) return;
        auto trajPtr = std::make_shared<camx::sim::MachineTrajectory>(std::move(traj));
        QMetaObject::invokeMethod(
            this,
            [this, gen, trajPtr, effectiveToolLength, toolDiameter, toolCornerRadius,
             offset, poseCorner, poseStartsOp]() {
                if (gen != m_generation.load()) return;
                onTrajectoryFinished(gen, std::move(*trajPtr), effectiveToolLength,
                                     toolDiameter, toolCornerRadius, offset, poseCorner,
                                     poseStartsOp);
            },
            Qt::QueuedConnection);
    });
}

void MachineSimulationController::refreshToolMesh(double cornerRadius)
{
    if (!m_viewport) return;
    const double cuttingLen =
        std::max(0.1, m_toolLength - kHolderLength - kShankLength);
    camx::sim::TriMesh cutting;
    const double radius = m_toolDiameter * 0.5;
    if (cornerRadius <= 1e-9) {
        cutting = makeToolCylinderMesh(m_toolDiameter, cuttingLen, 24);
    } else {
        const double r = std::min(cornerRadius, radius);
        camx::sim::ToolProfile profile;
        if (r >= radius - 1e-9)
            profile = camx::sim::makeBallEndProfile(m_toolDiameter, cuttingLen);
        else
            profile = camx::sim::makeCornerRadiusProfile(m_toolDiameter, r, cuttingLen);
        cutting = camx::sim::revolveProfileWithTolerance(profile, 0.01).mesh;
    }
    camx::sim::TriMesh mesh = camx::sim::buildToolDisplayMesh(
        cutting, kShankLength, kHolderLength, kHolderRadius, 0.0);
    // 平移后刀柄顶端位于主轴坐标 z=0，刀尖位于 z = -m_toolLength。
    for (camx::sim::Vec3& v : mesh.vertices) v.z -= m_toolLength;
    m_viewport->machineSetToolMesh(mesh);
    m_viewport->machineSetToolVisible(m_showTool);
    m_currentToolCorner = cornerRadius;
}

void MachineSimulationController::onTrajectoryFinished(
    std::uint64_t generation, camx::sim::MachineTrajectory trajectory, double toolLength,
    double toolDiameter, double toolCornerRadius, const camx::sim::Vec3& offset,
    std::shared_ptr<std::vector<double>> poseCornerRadius,
    std::shared_ptr<std::vector<bool>> poseStartsOp)
{
    if (generation != m_generation.load()) return;

    if (!trajectory.ok || trajectory.samples.empty()) {
        const QString reason =
            !trajectory.error.empty()
                ? QString::fromStdString(trajectory.error)
                : (trajectory.ok ? QStringLiteral("轨迹为空") : QStringLiteral("未知错误"));
        const QString message = QStringLiteral("机床仿真失败：%1").arg(reason);
        reportError(message);
        setBusy(false);
        return;
    }

    m_samples = std::move(trajectory.samples);
    m_topology = trajectory.topology;
    m_toolLength = toolLength;
    m_activeToolLength = toolLength;
    m_toolDiameter = toolDiameter;
    m_workpieceOffset = offset;
    m_displayStep = 0;
    m_totalSteps = std::max(1, static_cast<int>(m_samples.size()) - 1);
    emit displayStepChanged();
    emit totalStepsChanged();
    emit scrubEnabledChanged();

    // 每个轨迹采样对应的刀具圆角（平底 0 / 球头 D/2）；NC 实测案例统一使用输入 R。
    m_sampleToolCorner.assign(m_samples.size(),
                              std::clamp(toolCornerRadius, 0.0, toolDiameter * 0.5));
    if (poseCornerRadius && !poseCornerRadius->empty()) {
        const int nPose = static_cast<int>(poseCornerRadius->size());
        for (std::size_t i = 0; i < m_samples.size(); ++i) {
            const int pi = std::clamp(static_cast<int>(m_samples[i].sourceBlock) - 1, 0,
                                      nPose - 1);
            m_sampleToolCorner[i] = (*poseCornerRadius)[static_cast<std::size_t>(pi)];
        }
    }
    m_currentToolCorner = -1.0;

    // 各采样在工件坐标系下的刀具位姿（与普通仿真 ToolPose 语义一致）。
    std::vector<camx::sim::ToolPose> samplePoses(m_samples.size());
    if (m_import) {
        const camx::sim::MachineDefinition& def = m_import->definition;
        camx::sim::KinematicsOptions kopts{m_activeToolLength, m_workpieceOffset};
        for (std::size_t i = 0; i < m_samples.size(); ++i) {
            kopts.toolLength = m_activeToolLength;
            if (m_cutting && m_samples[i].line) {
                const auto& parts = m_cutting->collisionOptions().assemblies;
                const auto it = parts.find(m_samples[i].tool);
                if (it != parts.end())
                    kopts.toolLength = it->second.empty() ? m_toolLength - kHolderLength - kShankLength
                                                         : it->second.back().top;
            }
            const camx::sim::KinematicsState s =
                camx::sim::evaluateKinematics(def, m_samples[i].axes, kopts);
            const camx::sim::Mat4 w = s.worldToWorkpiece();
            const camx::sim::Vec3 tip = w.transformPoint(s.toolTip);
            camx::sim::Vec3 axis = w.transformDirection(s.toolAxis).normalized();
            if (!(axis.lengthSq() > 1e-12)) axis = camx::sim::Vec3{0.0, 0.0, 1.0};
            samplePoses[i] = camx::sim::makeToolPose(tip, axis);
        }
    }

    // 每个采样的完整显示刀具网格（刀尖在原点、+Z 指向主轴；含刀杆/刀柄）。
    std::vector<std::shared_ptr<const camx::sim::TriMesh>> sampleToolMeshes(
        m_samples.size());
    {
        std::map<double, std::shared_ptr<const camx::sim::TriMesh>> cache;
        for (std::size_t i = 0; i < m_samples.size(); ++i) {
            const double corner = m_sampleToolCorner[i];
            auto it = cache.find(corner);
            if (it == cache.end())
                it = cache.emplace(corner, makeTipToolMesh(corner)).first;
            sampleToolMeshes[i] = it->second;
        }
    }

    const double cuttingLen = std::max(0.1, m_toolLength - kHolderLength - kShankLength);

    // 构建工件坐标系切削段（跳过工序之间的空行程，与普通仿真各工序独立切削一致）。
    std::vector<camx::sim::MachineCutSegment> cutSegments;
    std::vector<int> cutSegmentSamples;
    if (m_import && m_pendingStock && !m_pendingStock->triangles.empty()) {
        for (std::size_t i = 1; i < m_samples.size(); ++i) {
            const int pi = static_cast<int>(m_samples[i].sourceBlock) - 1;
            if (poseStartsOp && !poseStartsOp->empty() && pi >= 0 &&
                pi < static_cast<int>(poseStartsOp->size()) &&
                (*poseStartsOp)[static_cast<std::size_t>(pi)]) {
                continue; // 新工序首点：上一工序末点 → 本点的空行程不切削
            }
            const camx::sim::ToolPose& a = samplePoses[i - 1];
            const camx::sim::ToolPose& b = samplePoses[i];
            if (!(a.toolAxis.lengthSq() > 1e-12) || !(b.toolAxis.lengthSq() > 1e-12))
                continue;
            const double corner =
                i < m_sampleToolCorner.size() ? m_sampleToolCorner[i] : 0.0;
            camx::sim::MachineCutToolSpec spec;
            spec.diameter = m_toolDiameter;
            spec.length = cuttingLen;
            spec.cornerRadius = std::min(corner, m_toolDiameter * 0.5);
            camx::sim::ToolPose start = a;
            if (m_cutting && m_samples[i].line && m_samples[i-1].tool != m_samples[i].tool) {
                // Evaluate the previous axes with the new assembly. Do not
                // sweep the jump in gauge length as a programmed movement.
                const auto& tools = m_cutting->collisionOptions().assemblies;
                const auto it = tools.find(m_samples[i].tool);
                const double gauge = it == tools.end() ? m_toolLength :
                    it->second.empty() ? cuttingLen : it->second.back().top;
                const auto state = camx::sim::evaluateKinematics(m_import->definition,
                    m_samples[i-1].axes, {gauge,m_workpieceOffset});
                const auto w = state.worldToWorkpiece();
                start = camx::sim::makeToolPose(w.transformPoint(state.toolTip),
                                               w.transformDirection(state.toolAxis));
            }
            cutSegments.push_back({start, b, spec, m_samples[i].cutting, m_samples[i].tool,
                                   m_samples[i].line});
            cutSegmentSamples.push_back(static_cast<int>(i));
        }
    }

    const bool useSharedTimeline = m_cutting != nullptr && !samplePoses.empty();

    if (m_viewport) {
        if (useSharedTimeline) {
            // 毛坯/刀具均走共享仿真状态显示；静态毛坯停用。
            m_staticStockActive = false;
            m_viewport->machineSetStockVisible(false);
            // 机床刀具对象不再使用（共享仿真刀具已按运动学摆放到主轴）。
            m_viewport->machineSetToolVisible(false);
        } else {
            m_staticStockActive = m_pendingStock != nullptr;
            if (m_pendingStock) {
                m_viewport->machineSetStockMesh(*m_pendingStock);
                applyStaticStockVisibility();
            } else {
                m_viewport->machineSetStockVisible(false);
            }
            const double corner0 =
                m_sampleToolCorner.empty() ? 0.0 : m_sampleToolCorner.front();
            refreshToolMesh(corner0);
            m_viewport->machineSetToolVisible(m_showTool);
        }
    }

    QString summary = QStringLiteral("轨迹就绪：%1 · %2 步")
                          .arg(QString::fromStdString(camx::sim::toString(m_topology)))
                          .arg(m_totalSteps);
    if (!trajectory.warnings.empty()) {
        summary += QStringLiteral(" · %1 条警告（%2）")
                       .arg(static_cast<int>(trajectory.warnings.size()))
                       .arg(QString::fromStdString(trajectory.warnings.front()));
    }
    setStatus(summary);
    emit trajectoryReady();
    setBusy(false);

    if (useSharedTimeline) {
        m_useCuttingTimeline = true;
        const int totalSamples = static_cast<int>(m_samples.size());
        // startMachineCutting 同步发出 displayStepChanged(0)，联动应用初始轴位姿。
        m_cutting->startMachineCutting(m_pendingStock, std::move(cutSegments),
                                       totalSamples, std::move(cutSegmentSamples),
                                       std::move(samplePoses), std::move(sampleToolMeshes),
                                       false);
        emit scrubEnabledChanged();
    } else {
        applySample(0);
        play();
    }
}

void MachineSimulationController::applyEnclosureVisibility()
{
    if (!m_viewport || !m_import) return;
    if (m_partComponentIndex.empty()) return;

    const camx::sim::MachineDefinition& def = m_import->definition;
    const int n = static_cast<int>(def.components.size());
    std::vector<bool> visible;
    visible.reserve(m_partComponentIndex.size());
    for (int ci : m_partComponentIndex) {
        bool hiddenByEnclosure = false;
        int cur = ci;
        int guard = 0;
        while (cur >= 0 && cur < n && guard++ <= n) {
            const camx::sim::MachineComponentType type =
                def.components[static_cast<std::size_t>(cur)].type;
            if (type == camx::sim::MachineComponentType::Enclosure ||
                type == camx::sim::MachineComponentType::Door) {
                hiddenByEnclosure = true;
                break;
            }
            cur = def.components[static_cast<std::size_t>(cur)].parent;
        }
        visible.push_back(m_machineVisible && (m_showEnclosure || !hiddenByEnclosure));
    }
    m_viewport->machineSetVisibility(visible);
}

void MachineSimulationController::applyAxes(const camx::sim::AxisValues& axes)
{
    if (!m_viewport || !m_import) return;
    const camx::sim::MachineDefinition& def = m_import->definition;
    const camx::sim::KinematicsState state = camx::sim::evaluateKinematics(
        def, axes, camx::sim::KinematicsOptions{m_activeToolLength, m_workpieceOffset});

    std::vector<camx::sim::Mat4> worlds;
    worlds.reserve(m_partComponentIndex.size());
    for (int ci : m_partComponentIndex) {
        camx::sim::Mat4 w = (ci >= 0 && ci < static_cast<int>(state.componentWorld.size()))
                                ? state.componentWorld[static_cast<std::size_t>(ci)]
                                : camx::sim::Mat4::identity();
        if (m_doorProgress > 1e-9) w = doorTransformForComponent(ci) * w;
        worlds.push_back(w);
    }
    m_viewport->machineSetPartTransforms(worlds);
    m_viewport->machineSetToolPose(state.toolFrame);
    m_viewport->machineSetStockPose(state.workpieceWorld);
    // 理论工件模型与毛坯共用同一装夹/转台世界矩阵（严格同坐标系）。
    m_viewport->machineSetWorkpiecePose(m_machineVisible
                                            ? state.workpieceWorld
                                            : camx::sim::Mat4::identity());
    // 机床视图下：共享毛坯/刀具位于工件坐标系，随装夹/转台世界矩阵运动。
    if (m_machineVisible) m_viewport->simulationSetStockPose(state.workpieceWorld);
}

void MachineSimulationController::applySample(int index)
{
    if (!m_viewport || !m_import) return;
    if (index < 0 || index >= static_cast<int>(m_samples.size())) return;
    applyAxes(m_samples[static_cast<std::size_t>(index)].axes);
    m_lastAxes = m_samples[static_cast<std::size_t>(index)].axes;
    m_hasLastAxes = true;
}

void MachineSimulationController::applyFractionalSample(double sample)
{
    if (m_samples.empty()) return;
    const int i=std::clamp(int(sample),0,int(m_samples.size())-1);
    if (i+1>=int(m_samples.size()) || sample<=i) {
        applySample(i);
        return;
    }
    const auto& a=m_samples[i].axes;
    const auto& b=m_samples[i+1].axes;
    const auto mix=[t=sample-i](double x,double y){return x+(y-x)*t;};
    m_lastAxes={mix(a.x,b.x),mix(a.y,b.y),mix(a.z,b.z),
                mix(a.a,b.a),mix(a.b,b.b),mix(a.c,b.c)};
    m_hasLastAxes=true;
    applyAxes(m_lastAxes);
}

void MachineSimulationController::applyDisplayStep(int step)
{
    if (m_samples.empty()) return;
    const int n = std::clamp(step, 0, static_cast<int>(m_samples.size()) - 1);
    m_displayStep = n;
    applySample(n);
}

std::shared_ptr<const camx::sim::TriMesh>
MachineSimulationController::makeTipToolMesh(double cornerRadius) const
{
    using namespace camx::sim;
    const double cuttingLen =
        std::max(0.1, m_toolLength - kHolderLength - kShankLength);
    const double radius = m_toolDiameter * 0.5;
    TriMesh cutting;
    if (cornerRadius <= 1e-9) {
        cutting = makeToolCylinderMesh(m_toolDiameter, cuttingLen, 24);
    } else {
        const double r = std::min(cornerRadius, radius);
        ToolProfile profile;
        if (r >= radius - 1e-9)
            profile = makeBallEndProfile(m_toolDiameter, cuttingLen);
        else
            profile = makeCornerRadiusProfile(m_toolDiameter, r, cuttingLen);
        cutting = revolveProfileWithTolerance(profile, 0.01).mesh;
    }
    TriMesh mesh = buildToolDisplayMesh(cutting, kShankLength, kHolderLength,
                                        kHolderRadius, 0.0);
    return std::make_shared<const TriMesh>(std::move(mesh));
}

bool MachineSimulationController::followSimulationPose()
{
    if (!m_import || !m_cutting) return false;
    if (!m_cutting->hasToolPose()) return false;
    const camx::sim::MachineDefinition& def = m_import->definition;
    const camx::sim::ToolPose pose = m_cutting->currentToolPose();

    double L = m_cutting->currentToolLength();
    if (!(L > 1e-6)) L = m_activeToolLength > 1e-6 ? m_activeToolLength : 118.0;

    camx::sim::WorkpiecePose wp;
    wp.tip = pose.tipPosition;
    wp.toolAxis = pose.toolAxis.normalized();
    if (!(wp.toolAxis.lengthSq() > 1e-12)) wp.toolAxis = camx::sim::Vec3{0.0, 0.0, 1.0};

    camx::sim::SolveOptions so;
    so.toolLength = L;
    so.workpieceOffset = m_workpieceOffset;
    so.previous = m_hasLastAxes ? m_lastAxes : camx::sim::initialAxisValues(def);
    so.checkLimits = false;
    const camx::sim::SolveResult sr = camx::sim::solveWorkpiecePose(def, wp, so);
    if (!sr.ok) return false;
    m_activeToolLength = L;
    m_lastAxes = sr.axes;
    m_hasLastAxes = true;
    applyAxes(sr.axes);
    return true;
}

void MachineSimulationController::clearTrajectory()
{
    if (m_timer) m_timer->stop();
    setTimelinePlaying(false);
    m_samples.clear();
    m_displayStep = 0;
    m_totalSteps = 0;
    emit displayStepChanged();
    emit totalStepsChanged();
    emit scrubEnabledChanged();
}

void MachineSimulationController::play()
{
    if (m_useCuttingTimeline && m_cutting) {
        m_cutting->playTimeline();
        return;
    }
    if (m_samples.empty()) return;
    const int last = static_cast<int>(m_samples.size()) - 1;
    if (last <= 0) return;
    if (m_timelinePlaying) return;
    if (m_displayStep >= last) {
        m_displayStep = 0;
        emit displayStepChanged();
        applySample(0);
    }
    if (int(m_sampleCursor)!=m_displayStep) m_sampleCursor=m_displayStep;
    m_motionClock.start();
    m_timer->start();
    setTimelinePlaying(true);
}

void MachineSimulationController::pause()
{
    if (m_useCuttingTimeline && m_cutting) {
        if (m_cutting->running())
            m_cutting->pause();
        else
            m_cutting->pauseTimeline();
        return;
    }
    if (m_timer) m_timer->stop();
    setTimelinePlaying(false);
}

void MachineSimulationController::togglePlayback()
{
    if (m_useCuttingTimeline && m_cutting) {
        m_cutting->toggleTimelinePlayback();
        return;
    }
    if (m_timelinePlaying)
        pause();
    else
        play();
}

void MachineSimulationController::seek(int step)
{
    if (m_useCuttingTimeline && m_cutting) {
        m_cutting->seek(step);
        return;
    }
    pause();
    if (m_samples.empty()) return;
    const int n = std::clamp(step, 0, static_cast<int>(m_samples.size()) - 1);
    m_sampleCursor=n;
    if (m_displayStep != n) {
        m_displayStep = n;
        emit displayStepChanged();
    }
    applySample(n);
}

void MachineSimulationController::reset()
{
    m_cancel.store(true);
    ++m_generation;
    if (m_timer) m_timer->stop();
    if (m_thread.joinable()) m_thread.join();
    m_cancel.store(false);

    setTimelinePlaying(false);
    const bool hadCutting = m_useCuttingTimeline;
    m_useCuttingTimeline = false;
    if (hadCutting && m_cutting) m_cutting->reset();
    m_samples.clear();
    m_sampleToolCorner.clear();
    m_currentToolCorner = -1.0;
    if (m_doorTimer) m_doorTimer->stop();
    m_doorSwings.clear();
    m_doorProgress = 0.0;
    if (m_doorOpen) {
        m_doorOpen = false;
        emit doorOpenChanged();
    }
    m_import.reset();
    m_partComponentIndex.clear();
    m_topology = camx::sim::MachineTopology::Unsupported;
    m_pendingStock.reset();
    m_staticStockActive = false;
    m_toolLength = 0.0;
    m_activeToolLength = 0.0;
    m_toolDiameter = 12.0;
    m_workpieceOffset = camx::sim::Vec3{0, 0, 0};
    m_hasLastAxes = false;
    m_displayStep = 0;
    m_totalSteps = 0;
    emit displayStepChanged();
    emit totalStepsChanged();
    emit scrubEnabledChanged();
    emit timelinePlayingChanged();
    emit playbackSpeedChanged();

    setBusy(false);
    setStatus(QString());
    setMachineName(QString());
    setMachineInfo(QString());
    if (m_viewport) {
        m_viewport->machineClear();
        m_viewport->simulationSetStockPose(camx::sim::Mat4::identity());
        // 理论工件 reset 不丢弃：在普通/机床视图中保留显示。
        if (m_workpieceMesh && !m_workpieceMesh->triangles.empty()) {
            m_viewport->machineSetWorkpieceMesh(*m_workpieceMesh);
            if (m_secondaryViewport)
                m_secondaryViewport->machineSetWorkpieceMesh(*m_workpieceMesh);
            updateWorkpieceDisplay();
        }
    }
}

void MachineSimulationController::fitView()
{
    if (m_viewport) m_viewport->machineFitAll();
}

void MachineSimulationController::onPlaybackTick()
{
    if (!m_timelinePlaying) return;
    if (m_samples.empty()) {
        pause();
        return;
    }
    const int last = static_cast<int>(m_samples.size()) - 1;
    if (m_displayStep >= last) {
        pause();
        return;
    }
    const double dt=std::clamp(m_motionClock.nsecsElapsed()*1e-9,0.,.05);
    m_motionClock.restart();
    m_sampleCursor=std::min(double(last),m_sampleCursor+dt*m_playbackSpeed*std::max(60.,last/10.));
    if (m_displayStep!=int(m_sampleCursor)) {
        m_displayStep=int(m_sampleCursor);
        emit displayStepChanged();
    }
    applyFractionalSample(m_sampleCursor);
    if (m_displayStep>=last) pause();
}
