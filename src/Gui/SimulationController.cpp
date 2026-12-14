#include "Gui/SimulationController.h"

#include "Gui/GraphicsViewport.h"

#include "Sim/Chunk/async_chunk_builder.h"
#include "Sim/Chunk/chunk_manager.h"
#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Chunk/chunk_snapshot.h"
#include "Sim/Chunk/segment_rebuild_pipeline.h"
#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Common/task_pool.h"
#include "Sim/Demo/nc_milling_demo.h"
#include "Sim/Demo/three_axis_demo.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/NC/tool_pose_interpolator.h"
#include "Sim/Pipeline/batch_sweep_processor.h"
#include "Sim/Pipeline/motion_segment_processor.h"
#include "Sim/Sweep/swept_volume_builder.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"

#include <QTimer>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <exception>
#include <memory>
#include <thread>
#include <utility>
#include <vector>

namespace {

using namespace camx::sim;

constexpr int kSegments = 60;
constexpr int kThreeAxisSegmentsPerLine = 10;
constexpr int kThreeAxisSegments = 2 * kThreeAxisSegmentsPerLine;
constexpr int kBallHoleSegments = 12;
constexpr int kFlatCircleSegments = 48;
constexpr int kSquareRingSegmentsPerSide = 12;
constexpr int kSquareRingSegments = 4 * kSquareRingSegmentsPerSide;
constexpr int kTriangleRingSegmentsPerSide = 12;
constexpr int kTriangleRingSegments = 3 * kTriangleRingSegmentsPerSide;
constexpr double kChunkSize = 10.0; // mm
constexpr double kPi = 3.14159265358979323846;

unsigned workerBudget() {
    const unsigned hc = std::max(1u, std::thread::hardware_concurrency());
    return hc > 1 ? hc - 1 : 1;
}

// 五轴 S 件演示的毛坯尺寸(mm)。
constexpr RectangularStockSpec kSStock{200.0, 80.0, 40.0};

// 真五轴 S 件中心线(一个完整正弦周期):刀尖沿 S 曲线,刀轴随斜率连续摆动。
std::vector<ToolPose> makeSPoses(int segments) {
    const double x0 = 20.0, x1 = 180.0;
    const double yCenter = 40.0, amp = 18.0;
    const double zCut = 35.0;
    const double L = x1 - x0;
    const double k = 2.0 * kPi / L;

    std::vector<ToolPose> poses;
    poses.reserve(static_cast<std::size_t>(segments) + 1);
    for (int i = 0; i <= segments; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(segments);
        const double x = x0 + L * t;
        const double y = yCenter + amp * std::sin(k * (x - x0));
        const double a = -0.35 * std::cos(k * (x - x0)); // 绕 X 倾角
        const double b = 0.35 * std::sin(k * (x - x0));  // 绕 Y 倾角
        const Vec3 dir{std::sin(b) * std::cos(a), -std::sin(a),
                       std::cos(a) * std::cos(b)};
        poses.push_back(makeToolPose({x, y, zCut}, dir));
    }
    return poses;
}

// 把选定的 chunk 网格合并为一个 TriMesh(世界坐标,索引平移)。
TriMesh mergeChunkList(const std::vector<const ChunkMesh*>& chunks) {
    TriMesh out;
    std::size_t verts = 0, tris = 0;
    for (const ChunkMesh* cm : chunks) {
        if (!cm || cm->empty() || cm->indices.size() % 3 != 0) continue;
        verts += cm->vertices.size();
        tris += cm->indices.size() / 3;
    }
    out.vertices.reserve(verts);
    out.triangles.reserve(tris);

    for (const ChunkMesh* cm : chunks) {
        if (!cm || cm->empty() || cm->indices.size() % 3 != 0) continue;
        const std::uint32_t base = static_cast<std::uint32_t>(out.vertices.size());
        for (const MeshVertex& v : cm->vertices)
            out.vertices.push_back(Vec3{v.px, v.py, v.pz});
        for (std::size_t k = 0; k + 2 < cm->indices.size(); k += 3) {
            out.triangles.push_back({base + cm->indices[k], base + cm->indices[k + 1],
                                     base + cm->indices[k + 2]});
        }
    }
    return out;
}

// 预构建每段连续扫掠网格（并行），供 MotionSegmentProcessor 复用，避免逐段在
// 仿真线程串行 builder。
std::shared_ptr<const std::map<std::uint64_t, SweptVolumeMesh>> prebuildSweptCache(
    const ToolProfile& profile, const std::vector<ToolPose>& poses,
    const MotionSegmentOptions& opts, TaskPool& pool) {
    const int n = static_cast<int>(poses.size()) - 1;
    if (n <= 0) return std::make_shared<const std::map<std::uint64_t, SweptVolumeMesh>>();
    std::vector<SweptVolumeMesh> meshes(static_cast<std::size_t>(n));
    pool.parallelFor(0, n, [&](int b, int e) {
        for (int i = b; i < e; ++i) {
            const ToolPoseSet set = ToolPoseInterpolator::interpolate(
                poses[static_cast<std::size_t>(i)],
                poses[static_cast<std::size_t>(i) + 1], opts.interpolation);
            meshes[static_cast<std::size_t>(i)] =
                SweptVolumeBuilder(opts.sweptVolume).build(profile, set.poses);
        }
    });
    auto cache = std::make_shared<std::map<std::uint64_t, SweptVolumeMesh>>();
    for (int i = 0; i < n; ++i) {
        const SweptVolumeMesh& m = meshes[static_cast<std::size_t>(i)];
        if (!m.fallbackRecommended && !m.mesh.triangles.empty())
            cache->emplace(static_cast<std::uint64_t>(i + 1), m);
    }
    return cache;
}

// 一页内容的版本哈希:任一 chunk 重建(meshVersion 变化)或网格规模变化都会改变它,
// 用于帧上报时只重传变化的页。
std::uint64_t pageContentHash(const std::vector<const ChunkMesh*>& chunks) {
    std::uint64_t h = 1469598103934665603ull;
    const auto mix = [&h](std::uint64_t v) {
        h ^= v;
        h *= 1099511628211ull;
    };
    for (const ChunkMesh* cm : chunks) {
        if (!cm) continue;
        mix(cm->meshVersion);
        mix(static_cast<std::uint64_t>(cm->vertices.size()));
        mix(static_cast<std::uint64_t>(cm->indices.size()));
    }
    return h;
}

// 按三角形质心到刀尖折线的最近段号,给扫掠体每个三角形标注「第几步出现」,
// 供动画/拖动回放时按帧截取扫掠体前段。
std::vector<std::uint32_t> sweptTriangleSteps(const TriMesh& mesh,
                                              const std::vector<ToolPose>& poses,
                                              std::uint32_t stepOffset)
{
    std::vector<std::uint32_t> steps(mesh.triangles.size(), stepOffset + 1);
    if (poses.size() < 2) return steps;

    auto distSqToSegment = [](const Vec3& p, const Vec3& a, const Vec3& b) {
        const double abx = b.x - a.x, aby = b.y - a.y, abz = b.z - a.z;
        const double apx = p.x - a.x, apy = p.y - a.y, apz = p.z - a.z;
        const double len2 = abx * abx + aby * aby + abz * abz;
        double t = 0.0;
        if (len2 > 1e-18) {
            t = (apx * abx + apy * aby + apz * abz) / len2;
            t = std::clamp(t, 0.0, 1.0);
        }
        const double dx = a.x + abx * t - p.x;
        const double dy = a.y + aby * t - p.y;
        const double dz = a.z + abz * t - p.z;
        return dx * dx + dy * dy + dz * dz;
    };

    for (std::size_t ti = 0; ti < mesh.triangles.size(); ++ti) {
        const auto& tri = mesh.triangles[ti];
        const Vec3& v0 = mesh.vertices[tri[0]];
        const Vec3& v1 = mesh.vertices[tri[1]];
        const Vec3& v2 = mesh.vertices[tri[2]];
        const Vec3 centroid{(v0.x + v1.x + v2.x) / 3.0,
                            (v0.y + v1.y + v2.y) / 3.0,
                            (v0.z + v1.z + v2.z) / 3.0};

        double best = 1e300;
        std::size_t bestSeg = 0;
        for (std::size_t i = 0; i + 1 < poses.size(); ++i) {
            const double d = distSqToSegment(centroid, poses[i].tipPosition,
                                             poses[i + 1].tipPosition);
            if (d < best) {
                best = d;
                bestSeg = i;
            }
        }
        steps[ti] = stepOffset + static_cast<std::uint32_t>(bestSeg + 1);
    }
    return steps;
}

// 把一把刀在一条刀路上的离散扫掠包络追加到 out(用于多刀场景合并显示)。
void appendSweptEnvelope(TriMesh& out, const TriMesh& toolMesh,
                         const std::vector<ToolPose>& poses) {
    out.vertices.reserve(out.vertices.size() + toolMesh.vertices.size() * poses.size());
    out.triangles.reserve(out.triangles.size() +
                          toolMesh.triangles.size() * poses.size());
    for (const ToolPose& pose : poses) {
        const std::uint32_t base = static_cast<std::uint32_t>(out.vertices.size());
        for (const Vec3& v : toolMesh.vertices)
            out.vertices.push_back(pose.toolToWorld.transformPoint(v));
        for (const auto& t : toolMesh.triangles)
            out.triangles.push_back({base + t[0], base + t[1], base + t[2]});
    }
}

void appendMesh(TriMesh& out, const TriMesh& in) {
    const std::uint32_t base = static_cast<std::uint32_t>(out.vertices.size());
    out.vertices.insert(out.vertices.end(), in.vertices.begin(), in.vertices.end());
    out.triangles.reserve(out.triangles.size() + in.triangles.size());
    for (const auto& t : in.triangles) {
        out.triangles.push_back({base + t[0], base + t[1], base + t[2]});
    }
}

// 连续扫掠网格;构建失败时回退 61 个控制位姿的离散刀具拼接。
TriMesh makeSweptEnvelope(const ToolProfile& profile, const ToolMesh& tool, double chordTol,
                          const std::vector<ToolPose>& poses) {
    SweptVolumeConfig cfg;
    cfg.ringsPerSegment = 8;
    cfg.angularSubdiv = 48;
    cfg.chordTolerance = chordTol;
    const SweptVolumeMesh sv = SweptVolumeBuilder(cfg).build(profile, poses);
    if (!sv.fallbackRecommended && !sv.mesh.triangles.empty()) return sv.mesh;

    TriMesh out;
    appendSweptEnvelope(out, tool.mesh, poses);
    return out;
}

} // namespace

SimulationController::PageBatch SimulationController::buildPageBatch(
    const std::map<camx::sim::ChunkCoord, camx::sim::ChunkMesh>& visible, bool fit)
{
    PageBatch batch;
    batch.stockBounds = m_stockBoundsWorker;
    batch.fit = fit;
    const bool resetPending = m_pagesNeedFullSet.exchange(false);
    batch.replaceAll = fit || resetPending;

    std::map<camx::sim::ChunkCoord, std::vector<const camx::sim::ChunkMesh*>> groups;
    for (const auto& kv : visible) {
        if (kv.second.empty()) continue;
        groups[camx::sim::pageOfChunk(kv.first)].push_back(&kv.second);
    }

    if (batch.replaceAll) {
        m_postedPages.clear();
        for (const auto& kv : groups) {
            batch.pages.push_back(
                {kv.first, std::make_shared<const camx::sim::TriMesh>(
                               mergeChunkList(kv.second))});
            m_postedPages[kv.first] = pageContentHash(kv.second);
        }
        return batch;
    }

    // 增量:只合并内容版本变化的页。
    for (const auto& kv : groups) {
        const std::uint64_t hash = pageContentHash(kv.second);
        const auto it = m_postedPages.find(kv.first);
        if (it == m_postedPages.end() || it->second != hash) {
            batch.pages.push_back(
                {kv.first, std::make_shared<const camx::sim::TriMesh>(
                               mergeChunkList(kv.second))});
            m_postedPages[kv.first] = hash;
        }
    }
    // 页面变空(该页所有 chunk 都无材料)→ 通知视口移除。
    for (auto it = m_postedPages.begin(); it != m_postedPages.end();) {
        if (groups.find(it->first) == groups.end()) {
            batch.removals.push_back(it->first);
            it = m_postedPages.erase(it);
        } else {
            ++it;
        }
    }
    return batch;
}

SimulationController::PageBatch SimulationController::buildPageBatchPtrs(
    const std::map<camx::sim::ChunkCoord, const camx::sim::ChunkMesh*>& visible)
{
    PageBatch batch;
    batch.stockBounds = m_stockBoundsGui; // seek 在 GUI 线程运行
    batch.replaceAll = true;
    batch.fit = false;

    std::map<camx::sim::ChunkCoord, std::vector<const camx::sim::ChunkMesh*>> groups;
    for (const auto& kv : visible) {
        if (!kv.second || kv.second->empty()) continue;
        groups[camx::sim::pageOfChunk(kv.first)].push_back(kv.second);
    }
    for (const auto& kv : groups) {
        batch.pages.push_back(
            {kv.first,
             std::make_shared<const camx::sim::TriMesh>(mergeChunkList(kv.second))});
    }
    // 回放画面与实时画面是两套页集合,下一次实时帧必须整体替换。
    m_pagesNeedFullSet.store(true);
    return batch;
}

void SimulationController::postPageBatch(std::uint64_t generation, PageBatch batch)
{
    QMetaObject::invokeMethod(
        this,
        [this, generation, batch = std::move(batch)] {
            if (generation != m_generation.load()) return;
            if (!m_viewport) return;
            if (m_seeking) return; // 用户正在拖动回放,忽略实时帧
            m_scrubAppliedStep = -1; // 实时帧覆盖了画面,下次 seek 必须重建
            if (batch.replaceAll) {
                m_stockBoundsGui = batch.stockBounds;
                m_viewport->simulationSetPages(batch.stockBounds, std::move(batch.pages),
                                               batch.fit);
            } else {
                if (!batch.pages.empty())
                    m_viewport->simulationShowPages(std::move(batch.pages));
                if (!batch.removals.empty())
                    m_viewport->simulationRemovePages(std::move(batch.removals));
            }
        },
        Qt::QueuedConnection);
}

SimulationController::SimulationController(QObject* parent) : QObject(parent)
{
    m_tickTimer = new QTimer(this);
    m_tickTimer->setInterval(200);
    connect(m_tickTimer, &QTimer::timeout, this, &SimulationController::updateTiming);
}

SimulationController::~SimulationController()
{
    m_cancel.store(true);
    if (m_thread.joinable()) m_thread.join();
}

void SimulationController::setViewport(GraphicsViewport* viewport)
{
    if (m_viewport == viewport) return;
    m_viewport = viewport;
    if (m_viewport) m_viewport->simulationSetToolVisible(m_showTool);
    emit viewportChanged();
}

void SimulationController::setStatus(const QString& text)
{
    if (m_status == text) return;
    m_status = text;
    emit statusChanged();
}

void SimulationController::startTiming()
{
    m_clock.start();
    m_elapsedSeconds = 0.0;
    m_remainingSeconds = -1.0;
    emit elapsedSecondsChanged();
    emit remainingSecondsChanged();
    m_tickTimer->start();
}

void SimulationController::finishTiming()
{
    m_tickTimer->stop();
    if (m_clock.isValid())
        m_elapsedSeconds = static_cast<qreal>(m_clock.elapsed()) / 1000.0;
    m_remainingSeconds = -1.0;
    emit elapsedSecondsChanged();
    emit remainingSecondsChanged();
}

void SimulationController::updateTiming()
{
    if (!m_clock.isValid()) return;

    const qreal elapsed = static_cast<qreal>(m_clock.elapsed()) / 1000.0;
    if (!qFuzzyCompare(elapsed + 1.0, m_elapsedSeconds + 1.0)) {
        m_elapsedSeconds = elapsed;
        emit elapsedSecondsChanged();
    }

    // 进度过小时直线外推会剧烈跳动,2% 以上才给出估算。
    qreal remaining = -1.0;
    if (m_running && m_progress >= 0.02 && m_progress < 1.0)
        remaining = elapsed * (1.0 - m_progress) / m_progress;

    const bool wasKnown = m_remainingSeconds >= 0.0;
    const bool isKnown = remaining >= 0.0;
    if (wasKnown != isKnown ||
        (isKnown && !qFuzzyCompare(remaining + 1.0, m_remainingSeconds + 1.0))) {
        m_remainingSeconds = remaining;
        emit remainingSecondsChanged();
    }
}

void SimulationController::setDexelStep(qreal step)
{
    const qreal clamped = std::clamp(step, qreal(0.1), qreal(5.0));
    if (qFuzzyCompare(m_dexelStep, clamped)) return;
    m_dexelStep = clamped;
    emit dexelStepChanged();
}

void SimulationController::setFinalOnly(bool on)
{
    if (m_finalOnly == on) return;
    m_finalOnly = on;
    emit finalOnlyChanged();
}

void SimulationController::setShowSweptVolume(bool on)
{
    if (m_showSweptVolume == on) return;
    m_showSweptVolume = on;
    if (on)
        updateSweptForStep(m_displayStep);
    else if (m_viewport)
        m_viewport->simulationClearSweptVolume();
    emit showSweptVolumeChanged();
}

void SimulationController::setShowTool(bool on)
{
    if (m_showTool == on) return;
    m_showTool = on;
    if (m_viewport) m_viewport->simulationSetToolVisible(on);
    emit showToolChanged();
}

void SimulationController::runS()
{
    startScenario(Scenario::FiveAxisS);
}

void SimulationController::run3AxisDemo()
{
    startScenario(Scenario::ThreeAxisTwoLines);
}

void SimulationController::runBallHoleDemo()
{
    startScenario(Scenario::BallHole);
}

void SimulationController::runFlatCircleDemo()
{
    startScenario(Scenario::FlatCircle);
}

void SimulationController::runSquareRingDemo()
{
    startScenario(Scenario::SquareRing);
}

void SimulationController::runTriangleRingDemo()
{
    startScenario(Scenario::TriangleRing);
}

void SimulationController::runMoldInsertNcDemo()
{
    startScenario(Scenario::MoldInsertNc);
}

void SimulationController::startScenario(Scenario scenario)
{
    if (m_running) return;
    if (m_thread.joinable()) m_thread.join();

    m_cancel.store(false);
    m_running = true;
    m_currentStep = 0;
    m_progress = 0.0;
    switch (scenario) {
    case Scenario::ThreeAxisTwoLines: m_totalSteps = kThreeAxisSegments; break;
    case Scenario::BallHole:          m_totalSteps = kBallHoleSegments; break;
    case Scenario::FlatCircle:        m_totalSteps = kFlatCircleSegments; break;
    case Scenario::SquareRing:        m_totalSteps = kSquareRingSegments; break;
    case Scenario::TriangleRing:      m_totalSteps = kTriangleRingSegments; break;
    case Scenario::MoldInsertNc:      m_totalSteps = 0; break; // 解析后由 worker 回填
    case Scenario::FiveAxisS:         m_totalSteps = kSegments; break;
    }
    startTiming();
    emit runningChanged();
    emit currentStepChanged();
    emit progressChanged();
    emit totalStepsChanged();
    switch (scenario) {
    case Scenario::ThreeAxisTwoLines:
        setStatus(QStringLiteral("准备 3 轴双刀仿真…"));
        break;
    case Scenario::BallHole:
        setStatus(QStringLiteral("准备球头刀竖直下刀仿真…"));
        break;
    case Scenario::FlatCircle:
        setStatus(QStringLiteral("准备三轴铣圆仿真…"));
        break;
    case Scenario::SquareRing:
        setStatus(QStringLiteral("准备三轴铣方仿真…"));
        break;
    case Scenario::TriangleRing:
        setStatus(QStringLiteral("准备三轴铣三角仿真…"));
        break;
    case Scenario::FiveAxisS:
        setStatus(QStringLiteral("准备五轴 S 件仿真…"));
        break;
    case Scenario::MoldInsertNc:
        setStatus(QStringLiteral("准备模具镶块 NC 仿真（前 6000 行）…"));
        break;
    }
    m_sweptMesh.reset();
    m_sweptTriangleSteps.reset();
    // 新一轮仿真:丢弃上一轮的回放缓存。
    m_seeking = false;
    m_displayStep = 0;
    m_timelineReady = false;
    m_scrubBaseline.reset();
    m_scrubFrames.clear();
    m_seekTool.reset();
    m_scrubAppliedStep = -1;
    emit displayStepChanged();
    emit scrubEnabledChanged();
    if (m_viewport) m_viewport->simulationClear();

    const std::uint64_t gen = ++m_generation;
    const double step = static_cast<double>(m_dexelStep);
    const bool finalOnly = m_finalOnly;
    m_thread = std::thread([this, gen, step, finalOnly, scenario] {
        switch (scenario) {
        case Scenario::ThreeAxisTwoLines: this->runWorker3Axis(gen, step, finalOnly); break;
        case Scenario::BallHole:          this->runWorkerBallHole(gen, step, finalOnly); break;
        case Scenario::FlatCircle:        this->runWorkerFlatCircle(gen, step, finalOnly); break;
        case Scenario::SquareRing:        this->runWorkerSquareRing(gen, step, finalOnly); break;
        case Scenario::TriangleRing:      this->runWorkerTriangleRing(gen, step, finalOnly); break;
        case Scenario::MoldInsertNc:      this->runWorkerMoldInsertNc(gen, step, finalOnly); break;
        case Scenario::FiveAxisS:         this->runWorkerS(gen, step, finalOnly); break;
        }
    });
}

void SimulationController::pause()
{
    if (!m_running) return;
    m_cancel.store(true);
    setStatus(QStringLiteral("暂停中…（当前运动段结束后停止）"));
}

void SimulationController::reset()
{
    m_cancel.store(true);
    if (m_thread.joinable()) m_thread.join();
    ++m_generation; // 丢弃任何仍在队列中的旧帧/状态

    m_cancel.store(false);
    m_running = false;
    m_currentStep = 0;
    m_progress = 0.0;
    m_tickTimer->stop();
    m_clock.invalidate();
    m_elapsedSeconds = 0.0;
    m_remainingSeconds = -1.0;
    m_sweptMesh.reset();
    m_sweptTriangleSteps.reset();
    m_seeking = false;
    m_displayStep = 0;
    m_timelineReady = false;
    m_scrubBaseline.reset();
    m_scrubFrames.clear();
    m_seekTool.reset();
    m_scrubAppliedStep = -1;
    setStatus(QString());
    emit runningChanged();
    emit currentStepChanged();
    emit progressChanged();
    emit elapsedSecondsChanged();
    emit remainingSecondsChanged();
    emit displayStepChanged();
    emit scrubEnabledChanged();
    if (m_viewport) m_viewport->simulationClear();
}

void SimulationController::postStatus(std::uint64_t generation, const QString& text)
{
    QMetaObject::invokeMethod(
        this,
        [this, generation, text] {
            if (generation != m_generation.load()) return;
            this->setStatus(text);
        },
        Qt::QueuedConnection);
}

void SimulationController::postProgress(std::uint64_t generation, int step, int total)
{
    QMetaObject::invokeMethod(
        this,
        [this, generation, step, total] {
            if (generation != m_generation.load()) return;
            m_currentStep = step;
            m_totalSteps = total;
            m_progress = total > 0 ? qreal(step) / qreal(total) : 0.0;
            // 用户拖动回放后,不再让进度回写显示帧。
            if (!m_seeking && m_displayStep != step) {
                m_displayStep = step;
                emit displayStepChanged();
            }
            if (!m_seeking && m_showSweptVolume)
                updateSweptForStep(m_displayStep);
            emit currentStepChanged();
            emit totalStepsChanged();
            emit progressChanged();
        },
        Qt::QueuedConnection);
}

void SimulationController::postFrame(std::uint64_t generation,
                                     std::shared_ptr<const camx::sim::TriMesh> mesh,
                                     bool fit)
{
    QMetaObject::invokeMethod(
        this,
        [this, generation, mesh = std::move(mesh), fit] {
            if (generation != m_generation.load()) return;
            if (!m_viewport || !mesh) return;
            if (m_seeking) return; // 用户正在拖动回放,忽略实时帧
            m_scrubAppliedStep = -1; // 实时帧覆盖了画面,下次 seek 必须重建
            if (fit)
                m_viewport->simulationBegin(*mesh);
            else
                m_viewport->simulationShowWorkpiece(*mesh);
        },
        Qt::QueuedConnection);
}

void SimulationController::postFinished(std::uint64_t generation, bool ok,
                                        const QString& summary, bool paused)
{
    QMetaObject::invokeMethod(
        this,
        [this, generation, ok, summary, paused] {
            if (generation != m_generation.load()) return;
            m_running = false;
            this->finishTiming();
            emit runningChanged();
            this->setStatus(summary);
            if (paused) return;
            if (ok)
                emit simulationCompleted(summary);
            else
                emit simulationFailed(summary);
        },
        Qt::QueuedConnection);
}

void SimulationController::postToolMesh(
    std::uint64_t generation, std::shared_ptr<const camx::sim::TriMesh> mesh)
{
    QMetaObject::invokeMethod(
        this,
        [this, generation, mesh = std::move(mesh)] {
            if (generation != m_generation.load() || !m_viewport || !mesh) return;
            if (m_seeking) return;
            m_viewport->simulationSetToolMesh(*mesh);
        },
        Qt::QueuedConnection);
}

void SimulationController::postToolPose(std::uint64_t generation,
                                        const camx::sim::ToolPose& pose)
{
    QMetaObject::invokeMethod(
        this,
        [this, generation, pose] {
            if (generation != m_generation.load() || !m_viewport) return;
            if (m_seeking) return;
            m_viewport->simulationShowTool(pose);
        },
        Qt::QueuedConnection);
}

void SimulationController::postSweptVolume(
    std::uint64_t generation, std::shared_ptr<const camx::sim::TriMesh> mesh,
    std::shared_ptr<const std::vector<std::uint32_t>> triangleSteps)
{
    QMetaObject::invokeMethod(
        this,
        [this, generation, mesh = std::move(mesh),
         triangleSteps = std::move(triangleSteps)] {
            if (generation != m_generation.load() || !mesh) return;
            m_sweptMesh = mesh;
            m_sweptTriangleSteps = triangleSteps;
            if (m_showSweptVolume)
                updateSweptForStep(m_displayStep);
        },
        Qt::QueuedConnection);
}

void SimulationController::updateSweptForStep(int step)
{
    if (!m_showSweptVolume || !m_viewport) return;
    if (!m_sweptMesh || !m_sweptTriangleSteps ||
        m_sweptTriangleSteps->size() != m_sweptMesh->triangles.size()) {
        // 没有缓存时保持为空;元数据不匹配则退回完整包络,避免画面空白。
        if (m_sweptMesh && m_viewport)
            m_viewport->simulationSetSweptVolume(*m_sweptMesh);
        return;
    }

    const camx::sim::TriMesh& full = *m_sweptMesh;
    const std::vector<std::uint32_t>& tags = *m_sweptTriangleSteps;
    const std::uint32_t shown =
        static_cast<std::uint32_t>(std::max(0, step));

    camx::sim::TriMesh partial;
    partial.vertices = full.vertices;
    partial.triangles.reserve(full.triangles.size());
    for (std::size_t i = 0; i < full.triangles.size(); ++i) {
        if (tags[i] <= shown) partial.triangles.push_back(full.triangles[i]);
    }

    if (partial.triangles.empty())
        m_viewport->simulationClearSweptVolume();
    else
        m_viewport->simulationSetSweptVolume(partial);
}

void SimulationController::postTimelineBegin(
    std::uint64_t generation, std::shared_ptr<const ScrubBaseline> baseline,
    std::shared_ptr<const ScrubFrame> first)
{
    QMetaObject::invokeMethod(
        this,
        [this, generation, baseline = std::move(baseline), first = std::move(first)] {
            if (generation != m_generation.load() || !baseline || !first) return;
            m_scrubBaseline = baseline;
            m_scrubFrames.clear();
            m_scrubFrames.push_back(*first);
            m_timelineReady = true;
            emit scrubEnabledChanged();
        },
        Qt::QueuedConnection);
}

void SimulationController::postTimelineStep(
    std::uint64_t generation, int step,
    std::shared_ptr<std::vector<ScrubChangedChunk>> changed,
    const camx::sim::ToolPose& pose,
    std::shared_ptr<const camx::sim::TriMesh> toolMesh)
{
    QMetaObject::invokeMethod(
        this,
        [this, generation, step, changed = std::move(changed), pose,
         toolMesh = std::move(toolMesh)] {
            if (generation != m_generation.load() || !m_timelineReady || !changed) return;
            // 帧必须严格按 1,2,3… 到达(同一 worker 线程按序投递);乱序则丢弃。
            if (step <= 0 || static_cast<std::size_t>(step) != m_scrubFrames.size()) return;
            ScrubFrame f;
            f.changed = std::move(*changed);
            f.pose = pose;
            f.toolMesh = toolMesh;
            m_scrubFrames.push_back(std::move(f));
            emit scrubEnabledChanged();
        },
        Qt::QueuedConnection);
}

std::shared_ptr<const SimulationController::ScrubBaseline>
SimulationController::makeScrubBaseline(
    const std::map<camx::sim::ChunkCoord, camx::sim::ChunkMesh>& visible) const
{
    auto baseline = std::make_shared<ScrubBaseline>();
    for (const auto& kv : visible)
        baseline->emplace(kv.first, std::make_shared<const ChunkMesh>(kv.second));
    return baseline;
}

std::shared_ptr<const SimulationController::ScrubFrame>
SimulationController::makeScrubFrame(
    const camx::sim::ToolPose& pose,
    std::shared_ptr<const camx::sim::TriMesh> toolMesh) const
{
    auto frame = std::make_shared<ScrubFrame>();
    frame->pose = pose;
    frame->toolMesh = std::move(toolMesh);
    return frame;
}

void SimulationController::seek(int step)
{
    if (!scrubEnabled()) return;

    const int maxStep = static_cast<int>(m_scrubFrames.size()) - 1;
    const int target = std::clamp(step, 0, maxStep);
    if (target == m_scrubAppliedStep) return; // 同一帧不重复重建

    // 用户接管画面:后续 worker 实时帧不再覆盖;若仍在运行则请求暂停。
    m_seeking = true;
    if (m_running) pause();

    if (target != m_displayStep) {
        m_displayStep = target;
        emit displayStepChanged();
    }
    applyScrubFrame(target);
}

void SimulationController::applyScrubFrame(int step)
{
    if (!m_timelineReady || !m_scrubBaseline || !m_viewport) return;

    const int maxStep = static_cast<int>(m_scrubFrames.size()) - 1;
    const int n = std::clamp(step, 0, maxStep);

    // 基线 + 第 1..n 段的变化,得到该帧的可见 Chunk 集合(只存指针,不复制网格)。
    std::map<ChunkCoord, const ChunkMesh*> visible;
    for (const auto& kv : *m_scrubBaseline) visible.emplace(kv.first, kv.second.get());
    for (int i = 1; i <= n; ++i) {
        for (const ScrubChangedChunk& c : m_scrubFrames[static_cast<std::size_t>(i)].changed)
            visible[c.coord] = c.mesh.get();
    }

    const ScrubFrame& frame = m_scrubFrames[static_cast<std::size_t>(n)];
    // 3 轴双刀场景会换刀:只有刀具模板真的变了才重新上传。
    if (frame.toolMesh && frame.toolMesh != m_seekTool) {
        m_viewport->simulationSetToolMesh(*frame.toolMesh);
        m_seekTool = frame.toolMesh;
    }

    {
        PageBatch batch = buildPageBatchPtrs(visible);
        m_viewport->simulationSetPages(batch.stockBounds, std::move(batch.pages),
                                       false);
    }
    m_viewport->simulationShowTool(frame.pose);
    updateSweptForStep(n);
    m_scrubAppliedStep = n;
}

void SimulationController::rebuildDirty(
    const TriDexelModel& model, ChunkManager& chunks,
    std::map<ChunkCoord, ChunkMesh>& visible,
    std::vector<ScrubChangedChunk>* changed)
{
    const std::vector<ChunkRebuildRequest> reqs = chunks.consumeDirtyChunks();
    for (const ChunkRebuildRequest& req : reqs) {
        // 高分辨率(0.1/0.2 mm)下单个 Chunk 也可能较慢:允许暂停尽快生效。
        if (m_cancel.load()) return;
        const ChunkSnapshot snap = chunks.createSnapshot(model, req.coord);
        const ChunkMesh mesh = chunks.rebuild(snap);
        const PublishResult pr = chunks.publish(req.coord, mesh, snap.sourceVersion);
        if (pr == PublishResult::Accepted) {
            visible[req.coord] = mesh;
            if (changed) {
                changed->push_back(ScrubChangedChunk{
                    req.coord, std::make_shared<const ChunkMesh>(mesh)});
            }
        }
        chunks.markUploaded(req.coord, snap.sourceVersion);
    }
}

void SimulationController::rebuildDirtyParallel(
    const TriDexelModel& model, ChunkManager& chunks,
    std::map<ChunkCoord, ChunkMesh>& visible)
{
    const std::vector<ChunkRebuildRequest> reqs = chunks.consumeDirtyChunks();
    if (reqs.empty()) return;

    const int workers = static_cast<int>(workerBudget());
    // 有界队列:细分辨率快照较大,限制在途数量,避免内存按 Chunk 数线性膨胀。
    const std::size_t pending =
        std::min<std::size_t>(32, std::max<std::size_t>(1, reqs.size()));

    AsyncChunkBuilder builder(
        [&chunks](const ChunkSnapshot& snap) { return chunks.rebuild(snap); },
        AsyncChunkConfig{workers, pending});

    std::size_t collected = 0;
    auto publishOne = [&](ChunkBuildOutput& out) {
        ++collected;
        if (!out.ok) {
            chunks.markFailed(out.coord);
            return;
        }
        const PublishResult pr = chunks.publish(out.coord, out.mesh, out.sourceVersion);
        if (pr == PublishResult::Accepted) visible[out.coord] = std::move(out.mesh);
        chunks.markUploaded(out.coord, out.sourceVersion);
    };

    // 生产者-消费者:快照按需创建,队列满时 submit 阻塞,内存只保留有界在途任务。
    for (const ChunkRebuildRequest& req : reqs) {
        if (m_cancel.load()) {
            builder.stop();
            return;
        }
        if (!builder.submit(chunks.createSnapshot(model, req.coord))) {
            builder.stop();
            return;
        }
        for (ChunkBuildOutput& out : builder.tryCollect()) publishOne(out);
    }
    while (collected < reqs.size()) {
        for (ChunkBuildOutput& out : builder.waitCollect(50)) publishOne(out);
        if (m_cancel.load()) {
            builder.stop();
            return;
        }
    }
}

void SimulationController::runWorkerS(std::uint64_t generation, double dexelStep,
                                      bool finalOnly)
{
    try {
        postStatus(generation, QStringLiteral("准备毛坯（Tri-Dexel %1 mm）…")
                                   .arg(dexelStep));
        TriDexelModel model = makeSolidStock(kSStock, dexelStep);
        m_stockBoundsWorker = triDexelModelAabb(model);
        ChunkManager chunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, kChunkSize, 1},
                            GeometryTolerance{});

        std::map<ChunkCoord, ChunkMesh> visible;
        // 所有 Chunk 先标记为待重建(最终结果模式也必须在结束时重建整个毛坯表面)。
        chunks.markDirtyRegion(triDexelModelAabb(model), model.version);
        if (!finalOnly) {
            rebuildDirtyParallel(model, chunks, visible);
            if (m_cancel.load()) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：0/%1 段").arg(kSegments), true);
                return;
            }
        }

        const ToolProfile profile = makeBallEndProfile(6.0, 20.0);
        const ToolMesh tool = revolveProfileWithTolerance(profile, 0.005);
        const auto toolPtr = std::make_shared<const TriMesh>(tool.mesh);
        const std::vector<ToolPose> poses = makeSPoses(kSegments);

        // 扫掠包络只与控制位姿有关,构建一次并缓存;开关决定是否显示。
        const std::shared_ptr<const TriMesh> swept = std::make_shared<const TriMesh>(
            makeSweptEnvelope(profile, tool, std::clamp(dexelStep / 50.0, 0.002, 0.008),
                              poses));
        const auto sweptSteps = std::make_shared<const std::vector<std::uint32_t>>(
            sweptTriangleSteps(*swept, poses, 0));

        if (finalOnly) {
            TaskPool pool(workerBudget(), 64);
            BatchOperation op;
            op.profile = profile;
            op.tool = tool;
            op.poses = poses;
            BatchSweepOptions bopts;
            bopts.tryWholePath = false;
            bopts.continuous = true;
            bopts.useGpu = false;
            bopts.sampleBatchSegments = 256;
            bopts.progress = [this, generation](int done, int total) {
                postProgress(generation, done, total);
                return !m_cancel.load();
            };
            BatchSweepProcessor batch(GeometryTolerance{}, bopts);
            const BatchSweepResult br = batch.apply(model, {op}, pool, &chunks);
            if (!br.ok) {
                const bool paused = m_cancel.load() && br.message == "cancelled";
                if (paused) {
                    postFinished(generation, true, QStringLiteral("已暂停：批量仿真"),
                                 true);
                } else {
                    postFinished(generation, false,
                                 QStringLiteral("批量仿真失败：%1")
                                     .arg(QString::fromStdString(br.message)),
                                 false);
                }
                return;
            }
            // 最终结果仍需重建整个毛坯表面（含未切削区域）。
            chunks.markDirtyRegion(triDexelModelAabb(model), model.version);
            rebuildDirtyParallel(model, chunks, visible);
            postToolMesh(generation, toolPtr);
            postPageBatch(generation, buildPageBatch(visible, true));
            postToolPose(generation, poses.back());
            postSweptVolume(generation, swept, sweptSteps);
            postProgress(generation, kSegments, kSegments);
            postFinished(generation, true,
                         QStringLiteral("S 件仿真完成（批量）：%1 段，最终版本 v%2")
                             .arg(kSegments)
                             .arg(static_cast<qulonglong>(model.version)),
                         false);
            return;
        }

        if (!finalOnly) {
            // 刀具模板只上传一次;之后每段只更新位姿。首帧与毛坯一起显示。
            postToolMesh(generation, toolPtr);
            postPageBatch(generation, buildPageBatch(visible, true));
            postToolPose(generation, poses.front());
            postSweptVolume(generation, swept, sweptSteps);
            // 回放缓存:第 0 帧 = 未加工的毛坯。
            postTimelineBegin(generation, makeScrubBaseline(visible),
                              makeScrubFrame(poses.front(), toolPtr));
        }
        postProgress(generation, 0, kSegments);

        MotionSegmentOptions opts;
        opts.interpolation.maxLinearStep = 1.0;
        opts.interpolation.maxAngularStep = 0.05;
        opts.useGpu = true;
        // 连续扫掠网格精度跟随 Dexel 步长(2–8 μm 弦高)。
        opts.sweptVolume.chordTolerance = std::clamp(dexelStep / 50.0, 0.002, 0.008);

        TaskPool pool(workerBudget(), 64);
        SegmentRebuildPipeline rebuild(
            pool,
            [&chunks](const ChunkSnapshot& snap) { return chunks.rebuild(snap); },
            std::max<std::size_t>(2, workerBudget()));
        MotionSegmentProcessor proc(GeometryTolerance{}, opts, &pool);
        proc.setSweptMeshCache(prebuildSweptCache(profile, poses, opts, pool));

        for (int i = 0; i < kSegments; ++i) {
            if (m_cancel.load()) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：%1/%2 段").arg(i).arg(kSegments),
                             true);
                return;
            }
            postStatus(generation, QStringLiteral("S 件加工中：第 %1/%2 段…")
                                       .arg(i + 1)
                                       .arg(kSegments));

            const MotionSegmentResult r =
                proc.process(model, profile, tool, poses[static_cast<std::size_t>(i)],
                             poses[static_cast<std::size_t>(i) + 1],
                             static_cast<std::uint64_t>(i + 1), &chunks);
            if (r.status != MotionSegmentStatus::Applied) {
                postFinished(generation, false,
                             QStringLiteral("第 %1 段失败：%2")
                                 .arg(i + 1)
                                 .arg(QString::fromStdString(r.message)),
                             false);
                return;
            }

            if (!finalOnly) {
                rebuild.submitDirty(model, chunks);
                std::vector<ScrubChangedChunk> changed;
                for (const RebuiltChunk& rc : rebuild.collect(chunks, visible)) {
                    changed.push_back(
                        {rc.coord, std::make_shared<const ChunkMesh>(visible[rc.coord])});
                }
                postPageBatch(generation, buildPageBatch(visible, false));
                postToolPose(generation, poses[static_cast<std::size_t>(i) + 1]);
                postTimelineStep(
                    generation, i + 1,
                    std::make_shared<std::vector<ScrubChangedChunk>>(std::move(changed)),
                    poses[static_cast<std::size_t>(i) + 1], toolPtr);
            }
            postProgress(generation, i + 1, kSegments);
            if (m_cancel.load()) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：%1/%2 段")
                                 .arg(i + 1)
                                 .arg(kSegments),
                             true);
                return;
            }
        }

        // 收尾排空：同一 Chunk 连续变化时旧结果可能 Stale，需要再次提交。
        for (;;) {
            rebuild.submitDirty(model, chunks);
            rebuild.waitAll();
            rebuild.collect(chunks, visible);
            if (rebuild.idle() && chunks.dirtyCount() == 0) break;
        }
        postPageBatch(generation, buildPageBatch(visible, false));

        if (finalOnly) {
            // 运行期间不刷新中间帧;结束时一次重建全部待更新 Chunk 并显示最终结果。
            rebuildDirtyParallel(model, chunks, visible);
            postToolMesh(generation, std::make_shared<const TriMesh>(tool.mesh));
            postPageBatch(generation, buildPageBatch(visible, true));
            postToolPose(generation, poses.back());
            postSweptVolume(generation, swept, sweptSteps);
        }

        postFinished(generation, true,
                     QStringLiteral("S 件仿真完成：%1 段，最终版本 v%2")
                         .arg(kSegments)
                         .arg(static_cast<qulonglong>(model.version)),
                     false);
    } catch (const std::exception& e) {
        postFinished(generation, false,
                     QStringLiteral("仿真异常：%1").arg(QString::fromUtf8(e.what())),
                     false);
    } catch (...) {
        postFinished(generation, false, QStringLiteral("仿真异常：未知错误"), false);
    }
}

void SimulationController::runWorker3Axis(std::uint64_t generation, double dexelStep,
                                          bool finalOnly)
{
    try {
        postStatus(generation, QStringLiteral("准备毛坯（Tri-Dexel %1 mm）…")
                                   .arg(dexelStep));

        ThreeAxisTwoLineDemo demo =
            buildThreeAxisTwoLineDemo(dexelStep, kThreeAxisSegmentsPerLine);
        TriDexelModel& model = demo.stock;
        // 分页显示用原始毛坯包围盒区分毛坯面/切削面(必须来自仿真真值)。
        m_stockBoundsWorker = triDexelModelAabb(model);

        ChunkManager chunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, kChunkSize, 1},
                            GeometryTolerance{});
        std::map<ChunkCoord, ChunkMesh> visible;
        chunks.markDirtyRegion(triDexelModelAabb(model), model.version);
        if (!finalOnly) {
            rebuildDirtyParallel(model, chunks, visible);
            if (m_cancel.load()) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：0/%1 段").arg(kThreeAxisSegments),
                             true);
                return;
            }
        }

        const ToolMesh flatTool = revolveProfileWithTolerance(demo.flatOp.profile, 0.005);
        const ToolMesh ballTool = revolveProfileWithTolerance(demo.ballOp.profile, 0.005);
        const auto flatToolPtr = std::make_shared<const TriMesh>(flatTool.mesh);
        const auto ballToolPtr = std::make_shared<const TriMesh>(ballTool.mesh);

        // 两把刀的扫掠包络合并为一个网格,并记录每个三角形的出现步序(平底刀 1..10,
        // 球头刀 11..20),供动画/回放按帧截取前段。
        TriMesh sweptMesh;
        std::vector<std::uint32_t> sweptStepTags;
        {
            SweptVolumeConfig cfg;
            cfg.ringsPerSegment = 8;
            cfg.angularSubdiv = 48;
            SweptVolumeBuilder builder(cfg);

            TriMesh flatMesh;
            const SweptVolumeMesh flatSwept =
                builder.build(demo.flatOp.profile, demo.flatOp.poses);
            if (!flatSwept.fallbackRecommended && !flatSwept.mesh.triangles.empty())
                flatMesh = flatSwept.mesh;
            else
                appendSweptEnvelope(flatMesh, flatTool.mesh, demo.flatOp.poses);
            const std::vector<std::uint32_t> flatSteps =
                sweptTriangleSteps(flatMesh, demo.flatOp.poses, 0);
            appendMesh(sweptMesh, flatMesh);
            sweptStepTags.insert(sweptStepTags.end(), flatSteps.begin(), flatSteps.end());

            TriMesh ballMesh;
            const SweptVolumeMesh ballSwept =
                builder.build(demo.ballOp.profile, demo.ballOp.poses);
            if (!ballSwept.fallbackRecommended && !ballSwept.mesh.triangles.empty())
                ballMesh = ballSwept.mesh;
            else
                appendSweptEnvelope(ballMesh, ballTool.mesh, demo.ballOp.poses);
            const std::vector<std::uint32_t> ballSteps = sweptTriangleSteps(
                ballMesh, demo.ballOp.poses, kThreeAxisSegmentsPerLine);
            appendMesh(sweptMesh, ballMesh);
            sweptStepTags.insert(sweptStepTags.end(), ballSteps.begin(), ballSteps.end());
        }
        const auto swept = std::make_shared<const TriMesh>(std::move(sweptMesh));
        const auto sweptSteps = std::make_shared<const std::vector<std::uint32_t>>(
            std::move(sweptStepTags));

        if (!finalOnly) {
            postToolMesh(generation, flatToolPtr);
            postPageBatch(generation, buildPageBatch(visible, true));
            postToolPose(generation, demo.flatOp.poses.front());
            postSweptVolume(generation, swept, sweptSteps);
            postTimelineBegin(generation, makeScrubBaseline(visible),
                              makeScrubFrame(demo.flatOp.poses.front(), flatToolPtr));
        }
        postProgress(generation, 0, kThreeAxisSegments);

        MotionSegmentOptions opts;
        opts.interpolation.maxLinearStep = 1.0;
        opts.interpolation.maxAngularStep = 0.05;
        opts.useGpu = true;
        // 连续扫掠网格精度跟随 Dexel 步长(2–8 μm 弦高)。
        opts.sweptVolume.chordTolerance = std::clamp(dexelStep / 50.0, 0.002, 0.008);

        TaskPool pool(workerBudget(), 64);
        SegmentRebuildPipeline rebuild(
            pool,
            [&chunks](const ChunkSnapshot& snap) { return chunks.rebuild(snap); },
            std::max<std::size_t>(2, workerBudget()));
        MotionSegmentProcessor proc(GeometryTolerance{}, opts, &pool);

        int completed = 0;
        std::uint64_t segmentId = 0;

        auto runOperation = [&](const DemoOperation& op, const ToolMesh& tool,
                                const std::shared_ptr<const TriMesh>& toolPtr,
                                const QString& name, bool switchTool) -> bool {
            if (!finalOnly && switchTool) {
                // 换刀:模板网格与首个位姿一起切换,避免球头刀停在上一把刀的位置。
                postToolMesh(generation, toolPtr);
                postToolPose(generation, op.poses.front());
            }
            for (std::size_t i = 0; i + 1 < op.poses.size(); ++i) {
                if (m_cancel.load()) {
                    postFinished(generation, true,
                                 QStringLiteral("已暂停：%1/%2 段")
                                     .arg(completed)
                                     .arg(kThreeAxisSegments),
                                 true);
                    return false;
                }
                postStatus(generation,
                           QStringLiteral("3 轴双刀：%1 第 %2/%3 段…")
                               .arg(name)
                               .arg(completed + 1)
                               .arg(kThreeAxisSegments));

                const MotionSegmentResult r =
                    proc.process(model, op.profile, tool, op.poses[i], op.poses[i + 1],
                                 ++segmentId, &chunks);
                if (r.status != MotionSegmentStatus::Applied) {
                    postFinished(generation, false,
                                 QStringLiteral("%1 第 %2 段失败：%3")
                                     .arg(name)
                                     .arg(i + 1)
                                     .arg(QString::fromStdString(r.message)),
                                 false);
                    return false;
                }

                ++completed;
                if (!finalOnly) {
                    std::vector<ScrubChangedChunk> changed;
                    rebuild.submitDirty(model, chunks);
                for (const RebuiltChunk& rc : rebuild.collect(chunks, visible)) {
                    changed.push_back({rc.coord,
                                       std::make_shared<const ChunkMesh>(
                                           visible[rc.coord])});
                }
                    postPageBatch(generation, buildPageBatch(visible, false));
                    postToolPose(generation, op.poses[i + 1]);
                    postTimelineStep(
                        generation, completed,
                        std::make_shared<std::vector<ScrubChangedChunk>>(std::move(changed)),
                        op.poses[i + 1], toolPtr);
                }
                postProgress(generation, completed, kThreeAxisSegments);
                if (m_cancel.load()) {
                    postFinished(generation, true,
                                 QStringLiteral("已暂停：%1/%2 段")
                                     .arg(completed)
                                     .arg(kThreeAxisSegments),
                                 true);
                    return false;
                }
            }
            return true;
        };

        if (!runOperation(demo.flatOp, flatTool, flatToolPtr, QStringLiteral("平底刀"), false))
            return;
        if (!runOperation(demo.ballOp, ballTool, ballToolPtr, QStringLiteral("球头刀"), true))
            return;

        for (;;) {
            rebuild.submitDirty(model, chunks);
            rebuild.waitAll();
            rebuild.collect(chunks, visible);
            if (rebuild.idle() && chunks.dirtyCount() == 0) break;
        }
        postPageBatch(generation, buildPageBatch(visible, false));

        if (finalOnly) {
            rebuildDirtyParallel(model, chunks, visible);
            postToolMesh(generation, ballToolPtr);
            postPageBatch(generation, buildPageBatch(visible, true));
            postToolPose(generation, demo.ballOp.poses.back());
            postSweptVolume(generation, swept, sweptSteps);
        }

        postFinished(generation, true,
                     QStringLiteral("3 轴双刀仿真完成：平底刀/球头刀各 1 条直线槽，"
                                    "%1 段，最终版本 v%2")
                         .arg(kThreeAxisSegments)
                         .arg(static_cast<qulonglong>(model.version)),
                     false);
    } catch (const std::exception& e) {
        postFinished(generation, false,
                     QStringLiteral("仿真异常：%1").arg(QString::fromUtf8(e.what())),
                     false);
    } catch (...) {
        postFinished(generation, false, QStringLiteral("仿真异常：未知错误"), false);
    }
}

void SimulationController::runWorkerBallHole(std::uint64_t generation, double dexelStep,
                                             bool finalOnly)
{
    try {
        postStatus(generation,
                   QStringLiteral("准备毛坯（Tri-Dexel %1 mm）…").arg(dexelStep));

        BallHoleDemo demo =
            buildBallHoleDemo(dexelStep, kBallHoleSegments);
        TriDexelModel& model = demo.stock;
        // 分页显示用原始毛坯包围盒区分毛坯面/切削面(必须来自仿真真值)。
        m_stockBoundsWorker = triDexelModelAabb(model);

        ChunkManager chunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, kChunkSize, 1},
                            GeometryTolerance{});
        std::map<ChunkCoord, ChunkMesh> visible;
        chunks.markDirtyRegion(triDexelModelAabb(model), model.version);
        if (!finalOnly) {
            rebuildDirtyParallel(model, chunks, visible);
            if (m_cancel.load()) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：0/%1 段").arg(kBallHoleSegments), true);
                return;
            }
        }

        const ToolMesh tool =
            revolveProfileWithTolerance(demo.op.profile, 0.005);
        const auto toolPtr = std::make_shared<const TriMesh>(tool.mesh);

        // 连续扫掠体:螺旋轨迹用高斯映射连续包络,避免离散位姿残留。
        TriMesh sweptMesh;
        {
            SweptVolumeConfig cfg;
            cfg.ringsPerSegment = 8;
            cfg.angularSubdiv = 48;
            cfg.chordTolerance = std::clamp(dexelStep / 50.0, 0.002, 0.008);
            const SweptVolumeMesh swept =
                SweptVolumeBuilder(cfg).build(demo.op.profile, demo.op.poses);
            if (!swept.fallbackRecommended && !swept.mesh.triangles.empty())
                appendMesh(sweptMesh, swept.mesh);
            else
                appendSweptEnvelope(sweptMesh, tool.mesh, demo.op.poses);
        }
        const auto swept = std::make_shared<const TriMesh>(std::move(sweptMesh));
        const auto sweptSteps = std::make_shared<const std::vector<std::uint32_t>>(
            sweptTriangleSteps(*swept, demo.op.poses, 0));

        if (!finalOnly) {
            postToolMesh(generation, toolPtr);
            postPageBatch(generation, buildPageBatch(visible, true));
            postToolPose(generation, demo.op.poses.front());
            postSweptVolume(generation, swept, sweptSteps);
            postTimelineBegin(generation, makeScrubBaseline(visible),
                              makeScrubFrame(demo.op.poses.front(), toolPtr));
        }
        postProgress(generation, 0, kBallHoleSegments);

        MotionSegmentOptions opts;
        opts.interpolation.maxLinearStep = 0.5;
        opts.interpolation.maxAngularStep = 0.05;
        opts.useGpu = true;
        opts.sweptVolume.chordTolerance = std::clamp(dexelStep / 50.0, 0.002, 0.008);

        TaskPool pool(workerBudget(), 64);
        SegmentRebuildPipeline rebuild(
            pool,
            [&chunks](const ChunkSnapshot& snap) { return chunks.rebuild(snap); },
            std::max<std::size_t>(2, workerBudget()));
        MotionSegmentProcessor proc(GeometryTolerance{}, opts, &pool);

        int completed = 0;
        std::uint64_t segmentId = 0;
        for (std::size_t i = 0; i + 1 < demo.op.poses.size(); ++i) {
            if (m_cancel.load()) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：%1/%2 段")
                                 .arg(completed)
                                 .arg(kBallHoleSegments),
                             true);
                return;
            }
            postStatus(generation,
                       QStringLiteral("球头刀竖直下刀：第 %1/%2 段…")
                           .arg(completed + 1)
                           .arg(kBallHoleSegments));

            const MotionSegmentResult r =
                proc.process(model, demo.op.profile, tool, demo.op.poses[i],
                             demo.op.poses[i + 1], ++segmentId, &chunks);
            if (r.status != MotionSegmentStatus::Applied) {
                postFinished(generation, false,
                             QStringLiteral("第 %1 段失败：%2")
                                 .arg(i + 1)
                                 .arg(QString::fromStdString(r.message)),
                             false);
                return;
            }

            ++completed;
            if (!finalOnly) {
                std::vector<ScrubChangedChunk> changed;
                rebuild.submitDirty(model, chunks);
                for (const RebuiltChunk& rc : rebuild.collect(chunks, visible)) {
                    changed.push_back({rc.coord,
                                       std::make_shared<const ChunkMesh>(
                                           visible[rc.coord])});
                }
                postPageBatch(generation, buildPageBatch(visible, false));
                postToolPose(generation, demo.op.poses[i + 1]);
                postTimelineStep(
                    generation, completed,
                    std::make_shared<std::vector<ScrubChangedChunk>>(std::move(changed)),
                    demo.op.poses[i + 1], toolPtr);
            }
            postProgress(generation, completed, kBallHoleSegments);
        }

        for (;;) {
            rebuild.submitDirty(model, chunks);
            rebuild.waitAll();
            rebuild.collect(chunks, visible);
            if (rebuild.idle() && chunks.dirtyCount() == 0) break;
        }
        postPageBatch(generation, buildPageBatch(visible, false));

        if (finalOnly) {
            rebuildDirtyParallel(model, chunks, visible);
            postToolMesh(generation, toolPtr);
            postPageBatch(generation, buildPageBatch(visible, true));
            postToolPose(generation, demo.op.poses.back());
            postSweptVolume(generation, swept, sweptSteps);
        }

        postFinished(generation, true,
                     QStringLiteral("球头刀竖直下刀完成：x=20、y=20 固定，刀尖 z 18→14，"
                                    "%1 段，最终版本 v%2")
                         .arg(kBallHoleSegments)
                         .arg(static_cast<qulonglong>(model.version)),
                     false);
    } catch (const std::exception& e) {
        postFinished(generation, false,
                     QStringLiteral("仿真异常：%1").arg(QString::fromUtf8(e.what())),
                     false);
    } catch (...) {
        postFinished(generation, false, QStringLiteral("仿真异常：未知错误"), false);
    }
}

void SimulationController::runWorkerFlatCircle(std::uint64_t generation, double dexelStep,
                                               bool finalOnly)
{
    try {
        postStatus(generation,
                   QStringLiteral("准备毛坯（Tri-Dexel %1 mm）…").arg(dexelStep));

        FlatCircleDemo demo = buildFlatCircleDemo(dexelStep, kFlatCircleSegments);
        TriDexelModel& model = demo.stock;
        // 分页显示用原始毛坯包围盒区分毛坯面/切削面(必须来自仿真真值)。
        m_stockBoundsWorker = triDexelModelAabb(model);

        ChunkManager chunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, kChunkSize, 1},
                            GeometryTolerance{});
        std::map<ChunkCoord, ChunkMesh> visible;
        chunks.markDirtyRegion(triDexelModelAabb(model), model.version);
        if (!finalOnly) {
            rebuildDirtyParallel(model, chunks, visible);
            if (m_cancel.load()) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：0/%1 段").arg(kFlatCircleSegments), true);
                return;
            }
        }

        const ToolMesh tool = revolveProfileWithTolerance(demo.op.profile, 0.005);
        const auto toolPtr = std::make_shared<const TriMesh>(tool.mesh);

        // 连续扫掠体:整圆轨迹用连续包络,避免离散位姿残留。
        TriMesh sweptMesh;
        {
            SweptVolumeConfig cfg;
            cfg.ringsPerSegment = 8;
            cfg.angularSubdiv = 48;
            cfg.chordTolerance = std::clamp(dexelStep / 50.0, 0.002, 0.008);
            const SweptVolumeMesh swept =
                SweptVolumeBuilder(cfg).build(demo.op.profile, demo.op.poses);
            if (!swept.fallbackRecommended && !swept.mesh.triangles.empty())
                appendMesh(sweptMesh, swept.mesh);
            else
                appendSweptEnvelope(sweptMesh, tool.mesh, demo.op.poses);
        }
        const auto swept = std::make_shared<const TriMesh>(std::move(sweptMesh));
        const auto sweptSteps = std::make_shared<const std::vector<std::uint32_t>>(
            sweptTriangleSteps(*swept, demo.op.poses, 0));

        if (!finalOnly) {
            postToolMesh(generation, toolPtr);
            postPageBatch(generation, buildPageBatch(visible, true));
            postToolPose(generation, demo.op.poses.front());
            postSweptVolume(generation, swept, sweptSteps);
            postTimelineBegin(generation, makeScrubBaseline(visible),
                              makeScrubFrame(demo.op.poses.front(), toolPtr));
        }
        postProgress(generation, 0, kFlatCircleSegments);

        MotionSegmentOptions opts;
        opts.interpolation.maxLinearStep = 0.5;
        opts.interpolation.maxAngularStep = 0.05;
        opts.useGpu = true;
        opts.sweptVolume.chordTolerance = std::clamp(dexelStep / 50.0, 0.002, 0.008);

        TaskPool pool(workerBudget(), 64);
        SegmentRebuildPipeline rebuild(
            pool,
            [&chunks](const ChunkSnapshot& snap) { return chunks.rebuild(snap); },
            std::max<std::size_t>(2, workerBudget()));
        MotionSegmentProcessor proc(GeometryTolerance{}, opts, &pool);

        int completed = 0;
        std::uint64_t segmentId = 0;
        for (std::size_t i = 0; i + 1 < demo.op.poses.size(); ++i) {
            if (m_cancel.load()) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：%1/%2 段")
                                 .arg(completed)
                                 .arg(kFlatCircleSegments),
                             true);
                return;
            }
            postStatus(generation,
                       QStringLiteral("三轴铣圆：第 %1/%2 段…")
                           .arg(completed + 1)
                           .arg(kFlatCircleSegments));

            const MotionSegmentResult r =
                proc.process(model, demo.op.profile, tool, demo.op.poses[i],
                             demo.op.poses[i + 1], ++segmentId, &chunks);
            if (r.status != MotionSegmentStatus::Applied) {
                postFinished(generation, false,
                             QStringLiteral("第 %1 段失败：%2")
                                 .arg(i + 1)
                                 .arg(QString::fromStdString(r.message)),
                             false);
                return;
            }

            ++completed;
            if (!finalOnly) {
                std::vector<ScrubChangedChunk> changed;
                rebuild.submitDirty(model, chunks);
                for (const RebuiltChunk& rc : rebuild.collect(chunks, visible)) {
                    changed.push_back({rc.coord,
                                       std::make_shared<const ChunkMesh>(
                                           visible[rc.coord])});
                }
                postPageBatch(generation, buildPageBatch(visible, false));
                postToolPose(generation, demo.op.poses[i + 1]);
                postTimelineStep(
                    generation, completed,
                    std::make_shared<std::vector<ScrubChangedChunk>>(std::move(changed)),
                    demo.op.poses[i + 1], toolPtr);
            }
            postProgress(generation, completed, kFlatCircleSegments);
        }

        for (;;) {
            rebuild.submitDirty(model, chunks);
            rebuild.waitAll();
            rebuild.collect(chunks, visible);
            if (rebuild.idle() && chunks.dirtyCount() == 0) break;
        }
        postPageBatch(generation, buildPageBatch(visible, false));

        if (finalOnly) {
            rebuildDirtyParallel(model, chunks, visible);
            postToolMesh(generation, toolPtr);
            postPageBatch(generation, buildPageBatch(visible, true));
            postToolPose(generation, demo.op.poses.back());
            postSweptVolume(generation, swept, sweptSteps);
        }

        postFinished(generation, true,
                     QStringLiteral("三轴铣圆完成：Φ6 平底刀，圆心 (50,30)、半径 15、"
                                    "切深 2 mm，%1 段，最终版本 v%2")
                         .arg(kFlatCircleSegments)
                         .arg(static_cast<qulonglong>(model.version)),
                     false);
    } catch (const std::exception& e) {
        postFinished(generation, false,
                     QStringLiteral("仿真异常：%1").arg(QString::fromUtf8(e.what())),
                     false);
    } catch (...) {
        postFinished(generation, false, QStringLiteral("仿真异常：未知错误"), false);
    }
}

void SimulationController::runWorkerSquareRing(std::uint64_t generation, double dexelStep,
                                               bool finalOnly)
{
    try {
        postStatus(generation,
                   QStringLiteral("准备毛坯（Tri-Dexel %1 mm）…").arg(dexelStep));

        SquareRingDemo demo = buildSquareRingDemo(dexelStep, kSquareRingSegmentsPerSide);
        TriDexelModel& model = demo.stock;
        // 分页显示用原始毛坯包围盒区分毛坯面/切削面(必须来自仿真真值)。
        m_stockBoundsWorker = triDexelModelAabb(model);

        ChunkManager chunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, kChunkSize, 1},
                            GeometryTolerance{});
        std::map<ChunkCoord, ChunkMesh> visible;
        chunks.markDirtyRegion(triDexelModelAabb(model), model.version);
        if (!finalOnly) {
            rebuildDirtyParallel(model, chunks, visible);
            if (m_cancel.load()) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：0/%1 段").arg(kSquareRingSegments), true);
                return;
            }
        }

        const ToolMesh tool = revolveProfileWithTolerance(demo.op.profile, 0.005);
        const auto toolPtr = std::make_shared<const TriMesh>(tool.mesh);

        // 分边构建连续扫掠包络:90° 转角不参与单条边的包络,避免整条路径回退离散。
        TriMesh sweptMesh;
        std::vector<std::uint32_t> sweptStepTags;
        {
            SweptVolumeConfig cfg;
            cfg.ringsPerSegment = 8;
            cfg.angularSubdiv = 48;
            cfg.chordTolerance = std::clamp(dexelStep / 50.0, 0.002, 0.008);
            SweptVolumeBuilder builder(cfg);

            const int n = kSquareRingSegmentsPerSide;
            for (int k = 0; k < 4; ++k) {
                const auto begin = demo.op.poses.begin() + k * n;
                const std::vector<ToolPose> side(begin, begin + n + 1);

                TriMesh sideMesh;
                const SweptVolumeMesh sv = builder.build(demo.op.profile, side);
                if (!sv.fallbackRecommended && !sv.mesh.triangles.empty())
                    sideMesh = sv.mesh;
                else
                    appendSweptEnvelope(sideMesh, tool.mesh, side);

                const std::vector<std::uint32_t> steps =
                    sweptTriangleSteps(sideMesh, side, static_cast<std::uint32_t>(k * n));
                appendMesh(sweptMesh, sideMesh);
                sweptStepTags.insert(sweptStepTags.end(), steps.begin(), steps.end());
            }
        }
        const auto swept = std::make_shared<const TriMesh>(std::move(sweptMesh));
        const auto sweptSteps = std::make_shared<const std::vector<std::uint32_t>>(
            std::move(sweptStepTags));

        if (!finalOnly) {
            postToolMesh(generation, toolPtr);
            postPageBatch(generation, buildPageBatch(visible, true));
            postToolPose(generation, demo.op.poses.front());
            postSweptVolume(generation, swept, sweptSteps);
            postTimelineBegin(generation, makeScrubBaseline(visible),
                              makeScrubFrame(demo.op.poses.front(), toolPtr));
        }
        postProgress(generation, 0, kSquareRingSegments);

        MotionSegmentOptions opts;
        opts.interpolation.maxLinearStep = 0.5;
        opts.interpolation.maxAngularStep = 0.05;
        opts.useGpu = true;
        opts.sweptVolume.chordTolerance = std::clamp(dexelStep / 50.0, 0.002, 0.008);

        TaskPool pool(workerBudget(), 64);
        SegmentRebuildPipeline rebuild(
            pool,
            [&chunks](const ChunkSnapshot& snap) { return chunks.rebuild(snap); },
            std::max<std::size_t>(2, workerBudget()));
        MotionSegmentProcessor proc(GeometryTolerance{}, opts, &pool);

        int completed = 0;
        std::uint64_t segmentId = 0;
        for (std::size_t i = 0; i + 1 < demo.op.poses.size(); ++i) {
            if (m_cancel.load()) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：%1/%2 段")
                                 .arg(completed)
                                 .arg(kSquareRingSegments),
                             true);
                return;
            }
            postStatus(generation,
                       QStringLiteral("三轴铣方：第 %1/%2 段…")
                           .arg(completed + 1)
                           .arg(kSquareRingSegments));

            const MotionSegmentResult r =
                proc.process(model, demo.op.profile, tool, demo.op.poses[i],
                             demo.op.poses[i + 1], ++segmentId, &chunks);
            if (r.status != MotionSegmentStatus::Applied) {
                postFinished(generation, false,
                             QStringLiteral("第 %1 段失败：%2")
                                 .arg(i + 1)
                                 .arg(QString::fromStdString(r.message)),
                             false);
                return;
            }

            ++completed;
            if (!finalOnly) {
                std::vector<ScrubChangedChunk> changed;
                rebuild.submitDirty(model, chunks);
                for (const RebuiltChunk& rc : rebuild.collect(chunks, visible)) {
                    changed.push_back({rc.coord,
                                       std::make_shared<const ChunkMesh>(
                                           visible[rc.coord])});
                }
                postPageBatch(generation, buildPageBatch(visible, false));
                postToolPose(generation, demo.op.poses[i + 1]);
                postTimelineStep(
                    generation, completed,
                    std::make_shared<std::vector<ScrubChangedChunk>>(std::move(changed)),
                    demo.op.poses[i + 1], toolPtr);
            }
            postProgress(generation, completed, kSquareRingSegments);
        }

        for (;;) {
            rebuild.submitDirty(model, chunks);
            rebuild.waitAll();
            rebuild.collect(chunks, visible);
            if (rebuild.idle() && chunks.dirtyCount() == 0) break;
        }
        postPageBatch(generation, buildPageBatch(visible, false));

        if (finalOnly) {
            rebuildDirtyParallel(model, chunks, visible);
            postToolMesh(generation, toolPtr);
            postPageBatch(generation, buildPageBatch(visible, true));
            postToolPose(generation, demo.op.poses.back());
            postSweptVolume(generation, swept, sweptSteps);
        }

        postFinished(generation, true,
                     QStringLiteral("三轴铣方完成：Φ6 平底刀，正方形边长 30、"
                                    "中心 (50,30)、切深 2 mm，%1 段，最终版本 v%2")
                         .arg(kSquareRingSegments)
                         .arg(static_cast<qulonglong>(model.version)),
                     false);
    } catch (const std::exception& e) {
        postFinished(generation, false,
                     QStringLiteral("仿真异常：%1").arg(QString::fromUtf8(e.what())),
                     false);
    } catch (...) {
        postFinished(generation, false, QStringLiteral("仿真异常：未知错误"), false);
    }
}

void SimulationController::runWorkerTriangleRing(std::uint64_t generation, double dexelStep,
                                                 bool finalOnly)
{
    try {
        postStatus(generation,
                   QStringLiteral("准备毛坯（Tri-Dexel %1 mm）…").arg(dexelStep));

        TriangleRingDemo demo = buildTriangleRingDemo(dexelStep, kTriangleRingSegmentsPerSide);
        TriDexelModel& model = demo.stock;
        // 分页显示用原始毛坯包围盒区分毛坯面/切削面(必须来自仿真真值)。
        m_stockBoundsWorker = triDexelModelAabb(model);

        ChunkManager chunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, kChunkSize, 1},
                            GeometryTolerance{});
        std::map<ChunkCoord, ChunkMesh> visible;
        chunks.markDirtyRegion(triDexelModelAabb(model), model.version);
        if (!finalOnly) {
            rebuildDirtyParallel(model, chunks, visible);
            if (m_cancel.load()) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：0/%1 段").arg(kTriangleRingSegments), true);
                return;
            }
        }

        const ToolMesh tool = revolveProfileWithTolerance(demo.op.profile, 0.005);
        const auto toolPtr = std::make_shared<const TriMesh>(tool.mesh);

        // 分边构建连续扫掠包络:60° 转角不参与单条边的包络,避免整条路径回退离散。
        TriMesh sweptMesh;
        std::vector<std::uint32_t> sweptStepTags;
        {
            SweptVolumeConfig cfg;
            cfg.ringsPerSegment = 8;
            cfg.angularSubdiv = 48;
            cfg.chordTolerance = std::clamp(dexelStep / 50.0, 0.002, 0.008);
            SweptVolumeBuilder builder(cfg);

            const int n = kTriangleRingSegmentsPerSide;
            for (int k = 0; k < 3; ++k) {
                const auto begin = demo.op.poses.begin() + k * n;
                const std::vector<ToolPose> side(begin, begin + n + 1);

                TriMesh sideMesh;
                const SweptVolumeMesh sv = builder.build(demo.op.profile, side);
                if (!sv.fallbackRecommended && !sv.mesh.triangles.empty())
                    sideMesh = sv.mesh;
                else
                    appendSweptEnvelope(sideMesh, tool.mesh, side);

                const std::vector<std::uint32_t> steps =
                    sweptTriangleSteps(sideMesh, side, static_cast<std::uint32_t>(k * n));
                appendMesh(sweptMesh, sideMesh);
                sweptStepTags.insert(sweptStepTags.end(), steps.begin(), steps.end());
            }
        }
        const auto swept = std::make_shared<const TriMesh>(std::move(sweptMesh));
        const auto sweptSteps = std::make_shared<const std::vector<std::uint32_t>>(
            std::move(sweptStepTags));

        if (!finalOnly) {
            postToolMesh(generation, toolPtr);
            postPageBatch(generation, buildPageBatch(visible, true));
            postToolPose(generation, demo.op.poses.front());
            postSweptVolume(generation, swept, sweptSteps);
            postTimelineBegin(generation, makeScrubBaseline(visible),
                              makeScrubFrame(demo.op.poses.front(), toolPtr));
        }
        postProgress(generation, 0, kTriangleRingSegments);

        MotionSegmentOptions opts;
        opts.interpolation.maxLinearStep = 0.5;
        opts.interpolation.maxAngularStep = 0.05;
        opts.useGpu = true;
        opts.sweptVolume.chordTolerance = std::clamp(dexelStep / 50.0, 0.002, 0.008);

        TaskPool pool(workerBudget(), 64);
        SegmentRebuildPipeline rebuild(
            pool,
            [&chunks](const ChunkSnapshot& snap) { return chunks.rebuild(snap); },
            std::max<std::size_t>(2, workerBudget()));
        MotionSegmentProcessor proc(GeometryTolerance{}, opts, &pool);

        int completed = 0;
        std::uint64_t segmentId = 0;
        for (std::size_t i = 0; i + 1 < demo.op.poses.size(); ++i) {
            if (m_cancel.load()) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：%1/%2 段")
                                 .arg(completed)
                                 .arg(kTriangleRingSegments),
                             true);
                return;
            }
            postStatus(generation,
                       QStringLiteral("三轴铣三角：第 %1/%2 段…")
                           .arg(completed + 1)
                           .arg(kTriangleRingSegments));

            const MotionSegmentResult r =
                proc.process(model, demo.op.profile, tool, demo.op.poses[i],
                             demo.op.poses[i + 1], ++segmentId, &chunks);
            if (r.status != MotionSegmentStatus::Applied) {
                postFinished(generation, false,
                             QStringLiteral("第 %1 段失败：%2")
                                 .arg(i + 1)
                                 .arg(QString::fromStdString(r.message)),
                             false);
                return;
            }

            ++completed;
            if (!finalOnly) {
                std::vector<ScrubChangedChunk> changed;
                rebuild.submitDirty(model, chunks);
                for (const RebuiltChunk& rc : rebuild.collect(chunks, visible)) {
                    changed.push_back({rc.coord,
                                       std::make_shared<const ChunkMesh>(
                                           visible[rc.coord])});
                }
                postPageBatch(generation, buildPageBatch(visible, false));
                postToolPose(generation, demo.op.poses[i + 1]);
                postTimelineStep(
                    generation, completed,
                    std::make_shared<std::vector<ScrubChangedChunk>>(std::move(changed)),
                    demo.op.poses[i + 1], toolPtr);
            }
            postProgress(generation, completed, kTriangleRingSegments);
        }

        for (;;) {
            rebuild.submitDirty(model, chunks);
            rebuild.waitAll();
            rebuild.collect(chunks, visible);
            if (rebuild.idle() && chunks.dirtyCount() == 0) break;
        }
        postPageBatch(generation, buildPageBatch(visible, false));

        if (finalOnly) {
            rebuildDirtyParallel(model, chunks, visible);
            postToolMesh(generation, toolPtr);
            postPageBatch(generation, buildPageBatch(visible, true));
            postToolPose(generation, demo.op.poses.back());
            postSweptVolume(generation, swept, sweptSteps);
        }

        postFinished(generation, true,
                     QStringLiteral("三轴铣三角完成：Φ6 平底刀，等边三角形边长 30、"
                                    "形心 (50,30)、切深 2 mm，%1 段，最终版本 v%2")
                         .arg(kTriangleRingSegments)
                         .arg(static_cast<qulonglong>(model.version)),
                     false);
    } catch (const std::exception& e) {
        postFinished(generation, false,
                     QStringLiteral("仿真异常：%1").arg(QString::fromUtf8(e.what())),
                     false);
    } catch (...) {
        postFinished(generation, false, QStringLiteral("仿真异常：未知错误"), false);
    }
}

// 模具镶块实测 NC 案例:Φ33×50 平底刀 + blank.stl + NC 前 6000 行。
// 说明:本场景按「最终结果式」处理,不做逐段动画/时间轴,不构建扫掠体;
// 运行中每 10% 重建脏 Chunk 并预览,结束后显示最终网格。
void SimulationController::runWorkerMoldInsertNc(std::uint64_t generation,
                                                 double dexelStep, bool finalOnly)
{
    using namespace camx::sim;
    try {
        const QString ncPath = QStringLiteral(
            "C:/Users/Administrator/Desktop/UCUT Files/MoldInsert_VT/MoldInsert_VT/NC/"
            "O001_ucut_original.nc");
        const QString blankPath = QStringLiteral(
            "C:/Users/Administrator/Desktop/UCUT Files/MoldInsert_VT/MoldInsert_VT/Part/"
            "blank.stl");

        NcMillingJob job;
        job.ncPath = ncPath.toStdString();
        job.blankStlPath = blankPath.toStdString();
        job.dexelStep = dexelStep;
        job.toolDiameter = 33.0;
        job.toolLength = 50.0;
        job.chunkSize = 20.0;
        job.arcSagittaTolerance = std::max(0.1, dexelStep * 0.5);
        job.arcMaxAngleDeg = 10.0;
        job.maxNcLines = 6000; // 用户指定:只取 NC 前 6000 行
        job.previewPercentStep = 10.0;
        job.finalOnlyBatch = finalOnly;
        job.batchPerPreview = false;
        job.retainStock = false;
        job.retainFinalMesh = false;

        auto lastProgress = std::chrono::steady_clock::now();
        auto lastPose = std::chrono::steady_clock::now();

        NcMillingCallbacks cb;
        cb.onStatus = [this, generation](const std::string& text) {
            postStatus(generation, QString::fromStdString(text));
        };
        cb.onProgress = [this, generation,
                         &lastProgress](const NcMillingProgress& p) {
            const auto now = std::chrono::steady_clock::now();
            if (p.percent != 100 &&
                std::chrono::duration<double>(now - lastProgress).count() < 0.2)
                return;
            lastProgress = now;
            postProgress(generation, static_cast<int>(p.block),
                         static_cast<int>(p.totalBlocks));
            postStatus(generation, QStringLiteral("模具镶块 NC：%1/%2 块（%3%）")
                                      .arg(p.block)
                                      .arg(p.totalBlocks)
                                      .arg(p.percent));
        };
        cb.onPreview = [this, generation](
                           const NcMillingProgress& p,
                           const std::shared_ptr<const TriMesh>& mesh) {
            postFrame(generation, mesh, p.percent == 0);
            return !m_cancel.load();
        };
        cb.onPreviewPages = [this, generation](const NcMillingProgress& p,
                                               const ChunkPageBatch& pages) {
            PageBatch batch;
            batch.stockBounds = pages.stockBounds;
            batch.pages = pages.pages;
            batch.removals = pages.removals;
            batch.replaceAll = pages.replaceAll;
            batch.fit = pages.fit;
            postPageBatch(generation, std::move(batch));
            return !m_cancel.load();
        };
        cb.onToolMesh = [this, generation](const TriMesh& mesh) {
            postToolMesh(generation, std::make_shared<const TriMesh>(mesh));
        };
        cb.onToolPose = [this, generation, &lastPose](const ToolPose& pose) {
            const auto now = std::chrono::steady_clock::now();
            if (std::chrono::duration<double>(now - lastPose).count() < 0.1) return;
            lastPose = now;
            postToolPose(generation, pose);
        };
        cb.cancelled = [this] { return m_cancel.load(); };

        const NcMillingSummary r = runNcMillingJob(job, cb);

        if (r.cancelled) {
            postFinished(generation, true,
                         QStringLiteral("已暂停：%1/%2 块")
                             .arg(r.processedBlocks)
                             .arg(r.totalBlocks),
                         true);
            return;
        }
        if (!r.ok) {
            postFinished(generation, false, QString::fromStdString(r.message), false);
            return;
        }

        QString summary =
            QStringLiteral("模具镶块 NC 完成：前 6000 行，%1/%2 块，%3 次切削调用，"
                           "%4 圆弧小段，仿真 %5 秒")
                .arg(r.processedBlocks)
                .arg(r.totalBlocks)
                .arg(r.appliedMoves)
                .arg(r.arcChords)
                .arg(QString::number(r.simulationSeconds, 'f', 1));
        if (!r.message.empty())
            summary += QStringLiteral("；") + QString::fromStdString(r.message);
        postFinished(generation, true, summary, false);
    } catch (const std::exception& e) {
        postFinished(generation, false,
                     QStringLiteral("仿真异常：%1").arg(QString::fromUtf8(e.what())),
                     false);
    } catch (...) {
        postFinished(generation, false, QStringLiteral("仿真异常：未知错误"), false);
    }
}
