#include "Gui/SimulationController.h"
#include "Gui/SimulationPlayback.h"
#include "Gui/TriDexelPlayback.h"
#include <QThreadPool>
#include <QFutureWatcher>
#include <QPromise>

#include "Gui/GraphicsViewport.h"

#include "Sim/Chunk/async_chunk_builder.h"
#include "Sim/Stock/stl_reader.h"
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
#include "Sim/Export/export_mesh_capture.h"
#include "Sim/Export/mesh_simplify.h"
#include "Sim/NC/tool_pose_interpolator.h"
#include "Sim/Pipeline/batch_sweep_processor.h"
#include "Sim/Pipeline/motion_segment_processor.h"
#include "Sim/Render/stock_display_mesh.h"
#include "Sim/Sweep/gl_wgl.h"
#include "Sim/Sweep/swept_volume_builder.h"
#include "Sim/Tool/tool_display_mesh.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"
#include "Sim/ZMap/zmap_sweep.h"

#include <QDebug>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QTimer>
#include <QUuid>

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
constexpr int kFlatCircleSegmentsPerLayer = 48;
constexpr int kFlatCircleSegments = 2 * kFlatCircleSegmentsPerLayer + 1; // 两层 + 1 次竖直下刀
constexpr int kSquareRingSegmentsPerSide = 12;
constexpr int kSquareRingSegments = 4 * kSquareRingSegmentsPerSide;
constexpr int kTriangleRingSegmentsPerSide = 12;
constexpr int kTriangleRingSegments = 3 * kTriangleRingSegmentsPerSide;
constexpr int kSLineSegmentsPerArc = 12;
constexpr int kSLineSegments = 2 * kSLineSegmentsPerArc;
constexpr int kCombinedTotalSegments = kFlatCircleSegments + kSquareRingSegments +
                                       kTriangleRingSegments + 2 * kThreeAxisSegmentsPerLine +
                                       kBallHoleSegments;
constexpr double kChunkSize = 10.0; // mm
constexpr double kPi = 3.14159265358979323846;
unsigned workerBudget() {
    const unsigned hc = std::max(1u, std::thread::hardware_concurrency());
    return hc > 1 ? hc - 1 : 1;
}

unsigned highReserveBudget() { return std::max(2u, workerBudget() / 4); }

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
        out.sources.insert(out.sources.end(), cm->sources.begin(), cm->sources.end());
        for (std::size_t k = 0; k + 2 < cm->indices.size(); k += 3) {
            out.triangles.push_back({base + cm->indices[k], base + cm->indices[k + 1],
                                     base + cm->indices[k + 2]});
        }
    }
    return out;
}

// 由简化后的 Chunk 网格构建最终显示页（与 buildPageBatch 相同的 pageOfChunk 分组）。
std::vector<ChunkPageMesh> buildPagesFromSimplifiedChunks(
    const std::map<ChunkCoord, ChunkMesh>& chunks,
    std::map<ChunkCoord, std::shared_ptr<const TriMesh>>* pageMapOut = nullptr) {
    std::map<ChunkCoord, std::vector<const ChunkMesh*>> groups;
    for (const auto& kv : chunks) {
        if (kv.second.empty() || kv.second.indices.size() % 3u != 0u) continue;
        groups[pageOfChunk(kv.first)].push_back(&kv.second);
    }
    std::vector<ChunkPageMesh> pages;
    pages.reserve(groups.size());
    for (const auto& kv : groups) {
        auto mesh = std::make_shared<const TriMesh>(mergeChunkList(kv.second));
        pages.push_back({kv.first, mesh});
        if (pageMapOut) (*pageMapOut)[kv.first] = mesh;
    }
    return pages;
}

ChunkSimplifyParams makeChunkParamsForModel(double dexelStep, const Aabb& bounds,
                                            bool twoPointFiveAxis) {
    ChunkSimplifyParams p;
    p.chunkOrigin = Vec3{0.0, 0.0, 0.0};
    p.chunkSize = kChunkSize;
    p.layoutBounds = bounds;
    p.twoPointFiveAxis = twoPointFiveAxis;
    p.dexelStepMm = dexelStep;
    return p;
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

void SimulationController::applyLivePageBatch(PageBatch batch)
{
    if (!m_viewport) return;
    m_scrubAppliedStep = -1; // 实时帧覆盖了画面,下次 seek 必须重建
    m_pageScrubMirrorValid = false; // 实时帧改变了视口页集合
    m_scrubChunkMirrorValid = false;
    if (batch.replaceAll) {
        m_stockBoundsGui = batch.stockBounds;
        applySimPageSet(batch.stockBounds, batch.pages, batch.fit);
    } else {
        applySimPageUpserts(batch.pages);
        applySimPageRemovals(batch.removals);
    }
}

void SimulationController::postPageBatch(std::uint64_t generation, PageBatch batch)
{
    QMetaObject::invokeMethod(
        this,
        [this, generation, batch = std::move(batch)] {
            if (generation != m_generation.load()) return;
            if (!m_viewport) return;
            if (m_seeking) return; // 用户正在拖动回放,忽略实时帧
            applyLivePageBatch(std::move(batch));
        },
        Qt::QueuedConnection);
}

void SimulationController::postSimulationFrame(
    std::uint64_t generation, PageBatch batch, const camx::sim::ToolPose& pose,
    std::shared_ptr<const camx::sim::TriMesh> toolMesh)
{
    QMetaObject::invokeMethod(
        this,
        [this, generation, batch = std::move(batch), pose,
         toolMesh = std::move(toolMesh)] {
            if (generation != m_generation.load()) return;
            if (!m_viewport) return;
            if (m_seeking || livePresentationThrottled()) return;
            if (toolMesh && toolMesh != m_seekTool) {
                applySimToolMesh(*toolMesh);
                m_seekTool = toolMesh;
            }
            applyLivePageBatch(std::move(batch));
            applySimToolPose(pose);
            setCurrentToolState(pose, toolMesh ? toolMesh : m_currentToolMesh);
        },
        Qt::QueuedConnection);
}

std::vector<SimulationController::ScrubChangedChunk>
SimulationController::settleAnimationFrame(
    camx::sim::SegmentRebuildPipeline& rebuild, const camx::sim::TriDexelModel& model,
    camx::sim::ChunkManager& chunks,
    std::map<camx::sim::ChunkCoord, camx::sim::ChunkMesh>& visible)
{
    std::vector<ScrubChangedChunk> changed;
    for (const RebuiltChunk& rc : rebuild.settleDirty(model, chunks, visible)) {
        const auto it = visible.find(rc.coord);
        if (it == visible.end()) continue;
        changed.push_back(
            {rc.coord, std::make_shared<const ChunkMesh>(it->second)});
    }
    return changed;
}

std::vector<SimulationController::ScrubChangedChunk>
SimulationController::settleAnimationFrame(
    camx::sim::SegmentRebuildPipeline& rebuild, const camx::sim::ZMapModel& model,
    camx::sim::ChunkManager& chunks,
    std::map<camx::sim::ChunkCoord, camx::sim::ChunkMesh>& visible)
{
    std::vector<ScrubChangedChunk> changed;
    for (const RebuiltChunk& rc : rebuild.settleDirty(model, chunks, visible)) {
        const auto it = visible.find(rc.coord);
        if (it == visible.end()) continue;
        changed.push_back(
            {rc.coord, std::make_shared<const ChunkMesh>(it->second)});
    }
    return changed;
}

SimulationController::SimulationController(QObject* parent) : QObject(parent)
{
    m_tickTimer = new QTimer(this);
    m_tickTimer->setInterval(200);
    connect(m_tickTimer, &QTimer::timeout, this, &SimulationController::updateTiming);

    // 回放动画定时器：按播放速度推进已缓存的时间轴帧。
    m_playTimer = new QTimer(this);
    m_playTimer->setTimerType(Qt::PreciseTimer);
    connect(m_playTimer, &QTimer::timeout, this, &SimulationController::onPlaybackTick);
    updatePlaybackTimerInterval();
}

SimulationController::~SimulationController()
{
    m_cancel.store(true);
    if (m_playTimer) m_playTimer->stop();
    if (m_thread.joinable()) m_thread.join();
    m_exportCancel.store(true);
    if (m_exportThread.joinable()) m_exportThread.join();
}

void SimulationController::setViewport(GraphicsViewport* viewport)
{
    if (m_viewport == viewport) return;
    m_viewport = viewport;
    if (m_viewport) {
        m_viewport->simulationSetToolVisible(m_showTool);
        m_viewport->simulationSetStockVisible(m_simStockVisible);
    }
    emit viewportChanged();
}

void SimulationController::setSecondaryViewport(GraphicsViewport* viewport)
{
    if (m_secondaryViewport == viewport) return;
    m_secondaryViewport = viewport;
    if (m_secondaryViewport) {
        m_secondaryViewport->simulationSetToolVisible(m_showTool);
        m_secondaryViewport->simulationSetStockVisible(m_simStockVisible);
        if (m_hasToolPose) {
            if (m_currentToolMesh) {
                auto it=m_appearance.find(m_currentToolMesh.get());
                if (it==m_appearance.end()) m_secondaryViewport->simulationSetToolMesh(*m_currentToolMesh);
                else m_secondaryViewport->simulationSetToolMesh(*m_currentToolMesh,it->second.number,it->second.sections);
            }
            m_secondaryViewport->simulationShowTool(m_currentToolPose);
        }
    }
    emit secondaryViewportChanged();
}

void SimulationController::setStockVisible(bool on)
{
    if (m_simStockVisible == on) return;
    m_simStockVisible = on;
    applySimStockVisible(on);
}

void SimulationController::applySimStockVisible(bool on)
{
    if (m_viewport) m_viewport->simulationSetStockVisible(on);
    if (m_secondaryViewport && m_secondaryViewport != m_viewport)
        m_secondaryViewport->simulationSetStockVisible(on);
}

void SimulationController::setCurrentToolState(
    const camx::sim::ToolPose& pose,
    std::shared_ptr<const camx::sim::TriMesh> mesh)
{
    m_currentToolPose = pose;
    if (mesh && mesh != m_currentToolMesh) {
        m_currentToolMesh = std::move(mesh);
        const camx::sim::Aabb b = m_currentToolMesh->boundingBox();
        m_currentToolLength = b.empty() ? 0.0 : std::max(0.0, b.max.z);
    }
    m_hasToolPose = true;
    emit toolStateChanged();
}

void SimulationController::configureCollision(const QUrl& fixture, const QVariantList& assemblies,
                                              bool enabled, bool machine, double cuttingLength)
{
    using namespace camx::sim;
    if (m_running) return;
    m_fixturePath = fixture.toLocalFile();
    m_collisionOptions = {};
    m_collisionOptions.enabled = enabled;
    if (machine && !enabled) return;
    for (const auto& value : assemblies) {
        const auto a = value.toMap();
        const int id = a.value("number").toInt();
        if (id <= 0) continue;
        const auto tool = a.value("toolParams").toMap();
        const auto holder = a.value("holderParams").toMap().value("sections").toList();
        if (tool.isEmpty() && holder.isEmpty()) continue;
        const double length = !machine && id == 2 ? a.value("length2").toDouble() : cuttingLength;
        const double diameter = a.value("diameter").toDouble();
        auto& parts = m_collisionOptions.assemblies[id];
        double z = length;
        auto append = [&](ToolPart part, double top, double r0, double r1) {
            if (top > z) parts.push_back({part,z,top,r0,r1});
            z = std::max(z, top);
        };
        // LC and LT are measured from the tip. Keep the library's exposed
        // shank length when the NC dialog overrides the cutting length.
        const double lc = tool.value("LC", length).toDouble();
        const double lt = tool.value("LT", lc + 50).toDouble();
        const double db = tool.value("DB").toDouble();
        const double d1 = tool.value("D1").toDouble(), d2 = tool.value("D2").toDouble();
        if (tool.value("mode").toInt() == 1 && d1 > 0 && d2 > 0) {
            append(ToolPart::Shank, length + tool.value("L1").toDouble() - lc,
                   diameter*.5, d1*.5);
            append(ToolPart::Shank, length + tool.value("L2").toDouble() - lc, d1*.5, d2*.5);
            append(ToolPart::Shank, length + lt - lc, d2*.5, d2*.5);
        } else {
            const double r = (db > 0 ? db : diameter)*.5;
            append(ToolPart::Shank, length + lt - lc, r, r);
        }
        for (const auto& item : holder) {
            auto h = item.toMap();
            const double r = h.value("D").toDouble()*.5;
            append(ToolPart::Holder, z+h.value("L").toDouble(), r-h.value("B").toDouble()*.5, r);
        }
    }
}

camx::sim::CollisionOptions SimulationController::collisionInput(std::uint64_t generation)
{
    using namespace camx::sim;
    auto options = m_collisionOptions;
    if (!options.enabled || m_fixturePath.isEmpty()) return options;
    auto stl = readStlFile(std::filesystem::path(m_fixturePath.toStdWString()));
    if (!stl.ok || stl.mesh.triangles.empty())
        throw std::runtime_error("夹具 STL 读取失败 " + stl.error);
    auto fixture = std::make_shared<const TriMesh>(std::move(stl.mesh));
    options.fixtures.push_back(fixture);
    QMetaObject::invokeMethod(this, [this, generation, fixture] {
        if (generation != m_generation.load()) return;
        for (auto view : {m_viewport, m_secondaryViewport})
            if (view) view->simulationSetFixture(fixture);
    }, Qt::QueuedConnection);
    return options;
}

void SimulationController::registerTool(std::uint64_t generation,int id,double diameter,
                                        double length,double corner,
                                        const camx::sim::CollisionOptions& options,
                                        std::shared_ptr<const camx::sim::TriMesh> mesh)
{
    using namespace camx::sim;
    auto parts = assemblySections(options,id,diameter,length);
    parts.insert(parts.begin(),ToolSection{ToolPart::Cutter,0,length,diameter*.5,diameter*.5,corner});
    QMetaObject::invokeMethod(this,[this,generation,id,parts=std::move(parts),mesh] {
        if (generation != m_generation.load()) return;
        m_appearance[mesh.get()] = {id,parts};
        m_collisionMeshes[id] = mesh;
    },Qt::QueuedConnection);
}

void SimulationController::streamContacts(std::uint64_t generation,
    const camx::sim::CollisionReport& report,size_t& sent,double pitch)
{
    if (sent >= report.events.size()) return;
    std::vector<camx::sim::CollisionEvent> delta(report.events.begin()+sent,report.events.end());
    sent = report.events.size();
    QMetaObject::invokeMethod(this,[this,generation,delta=std::move(delta),pitch]() mutable {
        if (generation != m_generation.load()) return;
        m_overlayRadius = std::clamp(pitch*1.2,.25,2.);
        auto& out = m_collisions.events;
        out.insert(out.end(),std::make_move_iterator(delta.begin()),std::make_move_iterator(delta.end()));
        if (!livePresentationThrottled() && !m_seeking && !pauseForContact(out.back().step))
            displayContacts(m_currentStep);
    },Qt::QueuedConnection);
}

static double contactTime(const camx::sim::CollisionEvent& e)
{
    return std::max(0,e.step-1)+std::clamp(e.fraction,0.,1.);
}

// 满速模式只在碰撞处插入一个精确刀位，无需逐段重放整条 NC。
bool SimulationController::pauseForContact(double through)
{
    if (!m_pauseOnContact || m_path.empty() || m_shownContacts>=m_collisions.events.size())
        return false;
    const auto& e=m_collisions.events[m_shownContacts];
    if (contactTime(e)>through) return false;
    m_seeking=true;
    m_cursor=contactTime(e);
    const auto it=m_collisionMeshes.find(e.tool);
    if (it!=m_collisionMeshes.end() && it->second!=m_seekTool) {
        m_seekTool=it->second;
        applySimToolMesh(*m_seekTool);
    }
    applySimToolPose(e.pose);
    setCurrentToolState(e.pose,m_seekTool);
    m_displayStep=int(m_cursor);
    emit displayStepChanged();
    displayContacts(m_cursor);
    if (m_timelinePlaying) pauseTimeline();
    else emit timelinePlayingChanged();
    return true;
}

void SimulationController::displayContacts(double cursor,bool reset)
{
    const auto& events = m_collisions.events;
    if (reset || m_shownContacts>events.size() ||
        (m_shownContacts && contactTime(events[m_shownContacts-1])>cursor)) {
        m_shownContacts = 0;
        for (auto view : {m_viewport,m_secondaryViewport})
            if (view) view->simulationCollision({},0);
    }
    while (m_shownContacts<events.size() && contactTime(events[m_shownContacts])<=cursor) {
        const auto& e=events[m_shownContacts++];
        for (auto view : {m_viewport,m_secondaryViewport})
            if (view) view->simulationCollision(e,m_overlayRadius);
    }
}

void SimulationController::postCollisions(std::uint64_t generation,
                                          camx::sim::CollisionReport report,
                                          ToolMeshes meshes, double step)
{
    QMetaObject::invokeMethod(this, [this,generation,report=std::move(report),
                                     meshes=std::move(meshes),step]() mutable {
        using namespace camx::sim;
        if (generation != m_generation.load()) return;
        m_collisions = std::move(report);
        m_collisionMeshes = std::move(meshes);
        m_overlayRadius = std::clamp(step * 1.2, .25, 2.0);
        m_collisionItems.clear();
        for (const auto& e : m_collisions.events) {
            const QString target = e.fixture >= 0 ? QStringLiteral("夹具") : QStringLiteral("IPW");
            const QString part = e.part == ToolPart::Cutter ? QStringLiteral("刃部") :
                e.part == ToolPart::Holder ? QStringLiteral("刀柄") : QStringLiteral("刀杆");
            m_collisionItems << QStringLiteral("行 %1 · T%2 · %3 × %4 · 步 %5")
                .arg(e.line).arg(e.tool).arg(target,part).arg(e.step);
        }
        m_collisionSummary = QStringLiteral("碰撞 %1 项 · 已检查 %2 段")
            .arg(m_collisionItems.size()).arg(m_collisions.segments);
        if (m_fixturePath.isEmpty()) m_collisionSummary += QStringLiteral(" · 未载入夹具");
        if (m_collisionOptions.assemblies.empty()) m_collisionSummary += QStringLiteral(" · 默认杆柄");
        if (m_collisions.incomplete) m_collisionSummary += QStringLiteral(" · 检查不完整 ") +
            QString::fromStdString(m_collisions.warning);
        emit collisionChanged();
        if (!ncAnimation() && !m_timelinePlaying && !m_seeking) displayContacts(m_totalSteps);
    },Qt::QueuedConnection);
}

void SimulationController::showCollision(int index)
{
    if (m_running || index < 0 || index >= int(m_collisions.events.size())) return;
    const auto& e = m_collisions.events[index];
    seek(std::max(0,e.step-1));
    auto it = m_collisionMeshes.find(e.tool);
    if (it != m_collisionMeshes.end()) applySimToolMesh(*it->second);
    applySimToolPose(e.pose);
    setCurrentToolState(e.pose, it == m_collisionMeshes.end() ? nullptr : it->second);
    displayContacts(contactTime(e),true);
    m_cursor = contactTime(e);
    if (!m_machinePoses.empty()) emit machineSampleChanged(m_cursor);
    m_seekTool = it == m_collisionMeshes.end() ? nullptr : it->second;
    m_collisionSelected = true;
}

void SimulationController::applySimClear()
{
    m_path.clear();
    m_machinePoses.clear();
    m_machineTools.clear();
    resetSurface();
    m_triHistory.reset();
    m_previewStock.reset();
    m_zMapPreview = false;
    m_cursor = m_frameFraction = 0;
    m_shownContacts = 0;
    m_appearance.clear();
    m_collisions = {};
    m_collisionMeshes.clear();
    m_collisionSelected = false;
    m_collisionSummary.clear();
    m_collisionItems.clear();
    emit collisionChanged();
    if (m_viewport) m_viewport->simulationClear();
    if (m_secondaryViewport && m_secondaryViewport != m_viewport)
        m_secondaryViewport->simulationClear();
}

void SimulationController::applySimPageSet(
    const camx::sim::Aabb& bounds,
    const std::vector<camx::sim::ChunkPageMesh>& pages, bool fit)
{
    if (m_viewport) m_viewport->simulationSetPages(bounds, pages, fit);
    if (m_secondaryViewport && m_secondaryViewport != m_viewport)
        m_secondaryViewport->simulationSetPages(bounds, pages, fit);
}

void SimulationController::applySimPageUpserts(
    const std::vector<camx::sim::ChunkPageMesh>& pages)
{
    if (pages.empty()) return;
    if (m_viewport) m_viewport->simulationShowPages(pages);
    if (m_secondaryViewport && m_secondaryViewport != m_viewport)
        m_secondaryViewport->simulationShowPages(pages);
}

void SimulationController::applySimPageRemovals(
    const std::vector<camx::sim::ChunkCoord>& keys)
{
    if (keys.empty()) return;
    if (m_viewport) m_viewport->simulationRemovePages(keys);
    if (m_secondaryViewport && m_secondaryViewport != m_viewport)
        m_secondaryViewport->simulationRemovePages(keys);
}

void SimulationController::applySimToolMesh(const camx::sim::TriMesh& mesh)
{
    const auto it = m_appearance.find(&mesh);
    for (auto view : {m_viewport,m_secondaryViewport}) {
        if (!view) continue;
        if (it == m_appearance.end()) view->simulationSetToolMesh(mesh);
        else view->simulationSetToolMesh(mesh,it->second.number,it->second.sections);
    }
}

void SimulationController::applySimToolPose(const camx::sim::ToolPose& pose)
{
    if (m_viewport) m_viewport->simulationShowTool(pose);
    if (m_secondaryViewport && m_secondaryViewport != m_viewport)
        m_secondaryViewport->simulationShowTool(pose);
}

void SimulationController::applySimToolVisible(bool on)
{
    if (m_viewport) m_viewport->simulationSetToolVisible(on);
    if (m_secondaryViewport && m_secondaryViewport != m_viewport)
        m_secondaryViewport->simulationSetToolVisible(on);
}

void SimulationController::applySimSweptVolume(const camx::sim::TriMesh& mesh)
{
    if (m_viewport) m_viewport->simulationSetSweptVolume(mesh);
    if (m_secondaryViewport && m_secondaryViewport != m_viewport)
        m_secondaryViewport->simulationSetSweptVolume(mesh);
}

void SimulationController::applySimSweptClear()
{
    if (m_viewport) m_viewport->simulationClearSweptVolume();
    if (m_secondaryViewport && m_secondaryViewport != m_viewport)
        m_secondaryViewport->simulationClearSweptVolume();
}

void SimulationController::applySimBegin(const camx::sim::TriMesh& mesh, bool initial)
{
    if (m_viewport) {
        if (initial)
            m_viewport->simulationBegin(mesh);
        else
            m_viewport->simulationShowWorkpiece(mesh);
    }
    if (m_secondaryViewport && m_secondaryViewport != m_viewport) {
        if (initial)
            m_secondaryViewport->simulationBegin(mesh);
        else
            m_secondaryViewport->simulationShowWorkpiece(mesh);
    }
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
    else
        applySimSweptClear();
    emit showSweptVolumeChanged();
}

void SimulationController::setShowTool(bool on)
{
    if (m_showTool == on) return;
    m_showTool = on;
    applySimToolVisible(on);
    emit showToolChanged();
}

void SimulationController::setThreeAxisModel(int kind)
{
    const SimulationModelKind model =
        kind == static_cast<int>(SimulationModelKind::TriDexel)
            ? SimulationModelKind::TriDexel
            : SimulationModelKind::ZMap;
    if (m_threeAxisModel == model) return;
    m_threeAxisModel = model;
    emit threeAxisModelChanged();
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

void SimulationController::runSLineDemo()
{
    startScenario(Scenario::SLine);
}

QString SimulationController::generateBoxStockStl(double length, double width, double height)
{
    if (!(length > 0.0) || !(width > 0.0) || !(height > 0.0) ||
        !std::isfinite(length) || !std::isfinite(width) || !std::isfinite(height)) {
        return QString();
    }
    // 坐标约定：长沿 X、宽沿 Y、高沿 Z；方块顶面中心位于工件原点 (0,0,0)，
    // Z 轴朝上，方块位于 z ∈ [-height, 0]。
    const camx::sim::Aabb box{{-0.5 * length, -0.5 * width, -height},
                              {0.5 * length, 0.5 * width, 0.0}};
    const camx::sim::TriMesh mesh = camx::sim::makeBoxStockMesh(box);
    QDir dir(QDir::tempPath());
    if (!dir.mkpath(QStringLiteral("CAMX"))) return QString();
    if (!m_generatedBlankPath.isEmpty()) {
        QFile::remove(m_generatedBlankPath);
        m_generatedBlankPath.clear();
    }
    const QString path =
        dir.filePath(QStringLiteral("CAMX/camx_box_stock_%1.stl")
                         .arg(QUuid::createUuid().toString(QUuid::WithoutBraces)));
    std::string error;
    if (!camx::sim::writeBinaryStl(QFile::encodeName(path).toStdString(), mesh,
                                   &error)) {
        QFile::remove(path);
        return QString();
    }
    m_generatedBlankPath = path;
    return path;
}

void SimulationController::runCombinedDemo()
{
    startScenario(Scenario::ThreeAxisCombined);
}

void SimulationController::runNcMillingDemo(const QUrl& ncUrl, const QUrl& blankUrl,
                                            double toolDiameter, double toolLength,
                                            double toolCornerRadius,
                                            double tool2Diameter, double tool2Length,
                                            double tool2CornerRadius)
{
    if (m_running) return;
    const QString ncPath = ncUrl.toLocalFile();
    const QString blankPath = blankUrl.toLocalFile();
    if (ncPath.isEmpty() || blankPath.isEmpty()) {
        const QString message = QStringLiteral("请先选择 NC 程序和毛坯 STL 文件");
        setStatus(message);
        emit simulationFailed(message);
        return;
    }
    auto validTool = [](double d, double l, double r) {
        return d > 0.0 && l > 0.0 && std::isfinite(d) && std::isfinite(l) &&
               std::isfinite(r) && r >= 0.0 && r <= d * 0.5 + 1e-9;
    };
    if (!validTool(toolDiameter, toolLength, toolCornerRadius) ||
        !validTool(tool2Diameter, tool2Length, tool2CornerRadius)) {
        const QString message =
            QStringLiteral("刀具参数非法：需满足 D>0、L>0、0 ≤ R ≤ D/2");
        setStatus(message);
        emit simulationFailed(message);
        return;
    }
    m_ncFilePath = ncPath;
    m_blankFilePath = blankPath;
    m_ncToolDiameter = toolDiameter;
    m_ncToolLength = toolLength;
    m_ncToolCornerRadius = toolCornerRadius;
    m_ncTool2Diameter = tool2Diameter;
    m_ncTool2Length = tool2Length;
    m_ncTool2CornerRadius = tool2CornerRadius;
    startScenario(Scenario::NcMilling);
}

void SimulationController::startMachineCutting(
    std::shared_ptr<const camx::sim::TriMesh> stockMesh,
    std::vector<camx::sim::MachineCutSegment> segments, int totalSamples,
    std::vector<int> segmentSamples, std::vector<camx::sim::ToolPose> samplePoses,
    std::vector<std::shared_ptr<const camx::sim::TriMesh>> sampleToolMeshes,
    bool fitInitial)
{
    if (m_running) return;
    if (m_thread.joinable()) m_thread.join();

    cancelChunkJob();
    clearChunkResult();
    m_cancel.store(false);
    m_running = true;
    m_machineCutting = true;
    m_externalToolDisplay = false;
    m_hasToolPose = false;
    m_currentToolMesh.reset();
    m_currentToolLength = 0.0;
    m_currentStep = 0;
    m_progress = 0.0;
    m_totalSteps = std::max(1, totalSamples - 1);
    startTiming();
    emit runningChanged();
    emit currentStepChanged();
    emit progressChanged();
    emit totalStepsChanged();
    setStatus(QStringLiteral("准备机床切削仿真…"));
    m_sweptMesh.reset();
    m_sweptTriangleSteps.reset();
    pauseTimeline();
    m_seeking = false;
    m_displayStep = 0;
    m_timelineReady = false;
    m_timelineMode = TimelineMode::None;
    m_scrubBaseline.reset();
    m_scrubFrames.clear();
    m_scrubHistoryBytes = 0;
    m_scrubCurrentChunks.clear();
    m_scrubChunkMirrorValid = false;
    m_pageScrubBaseline.clear();
    m_pageScrubCurrent.clear();
    m_pageScrubMirrorValid = false;
    m_pageScrubFrames.clear();
            m_pageScrubHistoryBytes = 0;
    m_seekTool.reset();
    m_scrubAppliedStep = -1;
    applySimClear();
    emit displayStepChanged();
    emit scrubEnabledChanged();

    if (stockMesh && !stockMesh->triangles.empty()) {
        if (m_viewport) m_viewport->simulationSetStockReferenceMesh(*stockMesh);
        if (m_secondaryViewport)
            m_secondaryViewport->simulationSetStockReferenceMesh(*stockMesh);
    }
    const std::uint64_t gen = ++m_generation;
    m_ncPrecisionReport.clear();
    emit ncPrecisionReportChanged();
    const double step = static_cast<double>(m_dexelStep);
    const bool finalOnly = m_finalOnly;
    const camx::sim::SimulationModelKind modelKind = m_threeAxisModel;
    m_thread = std::thread([this, gen, stockMesh = std::move(stockMesh),
                            segments = std::move(segments), totalSamples,
                            segmentSamples = std::move(segmentSamples),
                            samplePoses = std::move(samplePoses),
                            sampleToolMeshes = std::move(sampleToolMeshes), fitInitial,
                            step, finalOnly, modelKind]() mutable {
        this->runWorkerMachineCutting(gen, std::move(stockMesh), std::move(segments),
                                      totalSamples, std::move(segmentSamples),
                                      std::move(samplePoses),
                                      std::move(sampleToolMeshes), fitInitial, step,
                                      finalOnly, modelKind);
    });
}

void SimulationController::startScenario(Scenario scenario)
{
    if (m_running) return;
    if (m_thread.joinable()) m_thread.join();

    cancelChunkJob();
    clearChunkResult();
    m_cancel.store(false);
    m_running = true;
    m_machineCutting = false;
    m_externalToolDisplay = false;
    m_hasToolPose = false;
    m_currentToolMesh.reset();
    m_currentToolLength = 0.0;
    {
        const camx::sim::GpuAdapterInfo gpu = camx::sim::queryGpuAdapterInfo();
        if (gpu.available) {
            qInfo().noquote() << "CAMX GPU adapter:" << QString::fromStdString(gpu.renderer)
                              << "| vendor:" << QString::fromStdString(gpu.vendor)
                              << "| version:" << QString::fromStdString(gpu.version);
        } else {
            qInfo().noquote() << "CAMX GPU adapter unavailable:"
                              << QString::fromStdString(gpu.error);
        }
    }
    m_currentStep = 0;
    m_progress = 0.0;
    switch (scenario) {
    case Scenario::ThreeAxisTwoLines: m_totalSteps = kThreeAxisSegments; break;
    case Scenario::BallHole:          m_totalSteps = kBallHoleSegments; break;
    case Scenario::FlatCircle:        m_totalSteps = kFlatCircleSegments; break;
    case Scenario::SquareRing:        m_totalSteps = kSquareRingSegments; break;
    case Scenario::TriangleRing:      m_totalSteps = kTriangleRingSegments; break;
    case Scenario::SLine:             m_totalSteps = kSLineSegments; break;
    case Scenario::ThreeAxisCombined: m_totalSteps = kCombinedTotalSegments; break;
    case Scenario::NcMilling:         m_totalSteps = 0; break; // 解析后由 worker 回填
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
    case Scenario::SLine:
        setStatus(QStringLiteral("准备三轴铣S线仿真…"));
        break;
    case Scenario::ThreeAxisCombined:
        setStatus(QStringLiteral("准备三轴综合测试仿真…"));
        break;
    case Scenario::FiveAxisS:
        setStatus(QStringLiteral("准备五轴 S 件仿真…"));
        break;
    case Scenario::NcMilling:
        setStatus(QStringLiteral("准备 NC 文件仿真…"));
        break;
    }
    m_sweptMesh.reset();
    m_sweptTriangleSteps.reset();
    // 新一轮仿真:丢弃上一轮的回放缓存。
    pauseTimeline();
    m_seeking = false;
    m_displayStep = 0;
    m_timelineReady = false;
    m_timelineMode = TimelineMode::None;
    m_scrubBaseline.reset();
    m_scrubFrames.clear();
    m_scrubHistoryBytes = 0;
    m_scrubCurrentChunks.clear();
    m_scrubChunkMirrorValid = false;
    m_pageScrubBaseline.clear();
    m_pageScrubCurrent.clear();
    m_pageScrubMirrorValid = false;
    m_pageScrubFrames.clear();
            m_pageScrubHistoryBytes = 0;
    m_seekTool.reset();
    m_scrubAppliedStep = -1;
    emit displayStepChanged();
    emit scrubEnabledChanged();
    applySimClear();

    const std::uint64_t gen = ++m_generation;
    m_ncPrecisionReport.clear();
    emit ncPrecisionReportChanged();
    const double step = static_cast<double>(m_dexelStep);
    const bool finalOnly = m_finalOnly;
    const SimulationModelKind threeAxisModel = m_threeAxisModel;
    m_thread = std::thread([this, gen, step, finalOnly, scenario, threeAxisModel,
                            tolerance = m_ncCutTolerance] {
        switch (scenario) {
        case Scenario::ThreeAxisTwoLines:
            this->runWorker3Axis(gen, step, finalOnly, threeAxisModel);
            break;
        case Scenario::BallHole:
            this->runWorkerBallHole(gen, step, finalOnly, threeAxisModel);
            break;
        case Scenario::FlatCircle:
            this->runWorkerFlatCircle(gen, step, finalOnly, threeAxisModel);
            break;
        case Scenario::SquareRing:
            this->runWorkerSquareRing(gen, step, finalOnly, threeAxisModel);
            break;
        case Scenario::TriangleRing:
            this->runWorkerTriangleRing(gen, step, finalOnly, threeAxisModel);
            break;
        case Scenario::SLine:
            this->runWorkerSLine(gen, step, finalOnly, threeAxisModel);
            break;
        case Scenario::ThreeAxisCombined:
            this->runWorkerCombined(gen, step, finalOnly, threeAxisModel);
            break;
        case Scenario::NcMilling:
            this->runWorkerNcMilling(gen, step, tolerance, finalOnly, threeAxisModel);
            break;
        case Scenario::FiveAxisS:
            this->runWorkerS(gen, step, finalOnly); // 五轴固定 Tri-Dexel
            break;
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
    cancelChunkJob();
    clearChunkResult();

    m_cancel.store(false);
    m_running = false;
    m_externalToolDisplay = false;
    m_machineCutting = false;
    m_hasToolPose = false;
    m_currentToolMesh.reset();
    m_currentToolLength = 0.0;
    m_currentStep = 0;
    m_progress = 0.0;
    m_tickTimer->stop();
    m_clock.invalidate();
    m_elapsedSeconds = 0.0;
    m_remainingSeconds = -1.0;
    m_sweptMesh.reset();
    m_sweptTriangleSteps.reset();
    pauseTimeline();
    m_seeking = false;
    m_displayStep = 0;
    m_timelineReady = false;
    m_timelineMode = TimelineMode::None;
    m_scrubBaseline.reset();
    m_scrubFrames.clear();
    m_scrubHistoryBytes = 0;
    m_scrubCurrentChunks.clear();
    m_scrubChunkMirrorValid = false;
    m_pageScrubBaseline.clear();
    m_pageScrubCurrent.clear();
    m_pageScrubMirrorValid = false;
    m_pageScrubFrames.clear();
            m_pageScrubHistoryBytes = 0;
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
    applySimClear();
}

void SimulationController::setExportToleranceMm(qreal mm)
{
    const double clamped = std::max(0.0, static_cast<double>(mm));
    if (m_exportToleranceMm == clamped) return;
    m_exportToleranceMm = clamped;
    emit exportToleranceMmChanged();
}

void SimulationController::postChunkSimplify(
    std::uint64_t generation,
    std::shared_ptr<const std::map<camx::sim::ChunkCoord, camx::sim::ChunkMesh>>
        chunks,
    camx::sim::ChunkSimplifyParams params)
{
    if (!chunks || chunks->empty()) return;
    QMetaObject::invokeMethod(
        this,
        [this, generation, chunks = std::move(chunks), params] {
            if (generation != m_generation.load()) return;
            startChunkJob(generation, chunks, params);
        },
        Qt::QueuedConnection);
}

void SimulationController::startChunkJob(
    std::uint64_t generation,
    std::shared_ptr<const std::map<camx::sim::ChunkCoord, camx::sim::ChunkMesh>>
        chunks,
    camx::sim::ChunkSimplifyParams params)
{
    cancelChunkJob();
    clearChunkResult();
    m_exportJobRunning = true;
    m_exportStatus = QStringLiteral("正在简化网格…");
    emit exportBusyChanged();
    emit exportStatusChanged();

    params.toleranceMm = m_exportToleranceMm;
    m_exportCancel.store(false);
    m_exportThread = std::thread([this, generation, chunks = std::move(chunks),
                                  params]() {
        camx::sim::ChunkSimplifyResult res = camx::sim::simplifyDisplayChunksLocal(
            *chunks, params, &m_exportCancel);
        QMetaObject::invokeMethod(
            this,
            [this, generation, res = std::move(res)]() mutable {
                onChunkSimplifyFinished(generation, std::move(res));
            },
            Qt::QueuedConnection);
    });
}

bool SimulationController::currentlyOnFinalFrame() const
{
    if (!m_machinePoses.empty() && m_cursor+1<m_machinePoses.size()) return false;
    if (!m_path.empty() && m_cursor<m_path.size()) return false;
    if (!m_timelineReady || timelineFrameCount() <= 1) {
        return !m_seeking || m_scrubAppliedStep >= 0;
    }
    const int last = timelineFrameCount() - 1;
    if (m_scrubAppliedStep < 0) return !m_seeking;
    return m_scrubAppliedStep == last;
}

void SimulationController::onChunkSimplifyFinished(
    std::uint64_t generation, camx::sim::ChunkSimplifyResult result)
{
    if (m_exportThread.joinable()) m_exportThread.join();
    if (generation != m_generation.load()) return;
    m_exportJobRunning = false;
    emit exportBusyChanged();
    if (!result.report.ok) {
        m_exportResultReady = false;
        m_simplifiedChunks.clear();
        m_exportMesh.reset();
        m_simplifiedFinalApplied = false;
        const QString reason =
            result.report.error.empty()
                ? QStringLiteral("未知错误")
                : QString::fromStdString(result.report.error);
        const bool userRequestedExport = !m_pendingExportPath.isEmpty();
        m_pendingExportPath.clear();
        m_exportFailureReason = reason;
        m_exportStatus = (userRequestedExport ? QStringLiteral("导出失败：")
                                              : QStringLiteral("网格简化失败：")) +
                         reason;
        emit exportReadyChanged();
        emit exportStatusChanged();
        return;
    }
    m_exportFailureReason.clear();
    m_simplifyReport = result.report;
    m_simplifiedChunks = std::move(result.chunks);
    m_exportMesh =
        std::make_shared<const camx::sim::TriMesh>(std::move(result.exportMesh));
    m_simplifiedFinalApplied = false;
    m_exportResultReady = true;
    emit exportReadyChanged();

    if (m_viewport && currentlyOnFinalFrame()) {
        std::vector<camx::sim::ChunkPageMesh> pages =
            buildPagesFromSimplifiedChunks(m_simplifiedChunks);
        applySimPageSet(m_stockBoundsGui, pages, false);
        // 页模式顺序播放镜像已与视口（简化页）不一致，必须失效以便下一次跳转重建。
        m_pageScrubMirrorValid = false;
        m_pageScrubCurrent.clear();
        m_scrubChunkMirrorValid = false;
        m_simplifiedFinalApplied = true;
    }

    if (!m_pendingExportPath.isEmpty()) {
        const QString path = m_pendingExportPath;
        m_pendingExportPath.clear();
        writeExportFile(path);
    } else {
        m_exportStatus = QStringLiteral("网格简化完成（块内 %1 块）：%2→%3 三角形")
                             .arg(m_simplifyReport.chunkCount)
                             .arg(m_simplifyReport.inputTriangles)
                             .arg(m_simplifyReport.outputTriangles);
        emit exportStatusChanged();
    }
}

void SimulationController::cancelChunkJob()
{
    m_exportCancel.store(true);
    if (m_exportThread.joinable()) m_exportThread.join();
    m_exportCancel.store(false);
}

void SimulationController::clearChunkResult()
{
    m_simplifiedChunks.clear();
    m_exportMesh.reset();
    m_exportResultReady = false;
    m_exportJobRunning = false;
    m_simplifiedFinalApplied = false;
    m_pendingExportPath.clear();
    m_exportFailureReason.clear();
    m_exportStatus.clear();
    emit exportReadyChanged();
    emit exportBusyChanged();
    emit exportStatusChanged();
}

bool SimulationController::writeExportFile(const QString& path)
{
    if (!m_exportResultReady || !m_exportMesh) {
        m_exportStatus = QStringLiteral("导出失败：当前没有可导出的仿真结果");
        emit exportStatusChanged();
        return false;
    }
    std::string err;
    const bool ok = camx::sim::writeBinaryStl(QFile::encodeName(path).toStdString(),
                                             *m_exportMesh, &err);
    if (ok) {
        const double maxDev = std::max(m_simplifyReport.maxDeviationOutToInMm,
                                       m_simplifyReport.maxDeviationInToOutMm);
        m_exportStatus =
            QStringLiteral("已导出：%1（块内简化 %2→%3 三角形，%4 块，最大偏差 %5 mm）")
                .arg(QFileInfo(path).fileName())
                .arg(m_simplifyReport.inputTriangles)
                .arg(m_simplifyReport.outputTriangles)
                .arg(m_simplifyReport.chunkCount)
                .arg(maxDev, 0, 'f', 4);
    } else {
        m_exportStatus =
            QStringLiteral("导出失败：") + QString::fromStdString(err);
    }
    emit exportStatusChanged();
    return ok;
}

void SimulationController::exportStockStl(const QUrl& url)
{
    const QString local = url.isLocalFile() ? url.toLocalFile() : url.toString();
    if (local.isEmpty()) {
        m_exportStatus = QStringLiteral("导出失败：无法获取本地文件路径");
        emit exportStatusChanged();
        return;
    }
    if (m_running) {
        m_exportStatus = QStringLiteral("导出失败：仿真尚未完成");
        emit exportStatusChanged();
        return;
    }
    if (m_exportJobRunning) {
        m_pendingExportPath = local;
        m_exportStatus = QStringLiteral("正在简化网格…");
        emit exportStatusChanged();
        return;
    }
    if (!m_exportResultReady || !m_exportMesh) {
        m_exportStatus = m_exportFailureReason.isEmpty()
                             ? QStringLiteral("导出失败：当前没有可导出的仿真结果")
                             : QStringLiteral("导出失败：") + m_exportFailureReason;
        emit exportStatusChanged();
        return;
    }
    writeExportFile(local);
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
            // 用户拖动回放或慢速动画播放时,由时间轴定时器控制显示帧。
            if (!m_seeking && !livePresentationThrottled() && m_displayStep != step) {
                m_displayStep = step;
                emit displayStepChanged();
            }
            if (!m_seeking && !livePresentationThrottled() && m_showSweptVolume)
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
            applySimBegin(*mesh, fit);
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
            // 计算结束时终止实时插值。用户主动暂停、定位或碰撞暂停时保留检查位置。
            const bool interpolating = livePresentationThrottled() || m_timelinePlaying;
            const bool inspecting = m_seeking && !m_timelinePlaying;
            this->finishTiming();
            pauseTimeline();
            if (ok && !paused && !inspecting && !pauseForContact(m_totalSteps)) {
                const int last = timelineFrameCount()-1;
                if (interpolating && last>=0) {
                    presentCheckpoint(last);
                } else {
                    // 满速已提交 worker 的最后一批页，不再重建整份 IPW。
                    m_cursor = m_totalSteps;
                    displayContacts(m_cursor);
                }
                m_seeking = false;
            }
            m_running = false;
            emit timelinePlayingChanged();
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

void SimulationController::postToolPose(std::uint64_t generation,
                                        const camx::sim::ToolPose& pose)
{
    QMetaObject::invokeMethod(
        this,
        [this, generation, pose] {
            if (generation != m_generation.load() || !m_viewport) return;
            if (m_seeking) return;
            applySimToolPose(pose);
            setCurrentToolState(pose, nullptr);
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
            applySimSweptVolume(*m_sweptMesh);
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
        applySimSweptClear();
    else
        applySimSweptVolume(partial);
}

void SimulationController::postTimelineBegin(
    std::uint64_t generation, const camx::sim::Aabb& stockBounds,
    std::shared_ptr<const ScrubBaseline> baseline,
    std::shared_ptr<const ScrubFrame> first)
{
    QMetaObject::invokeMethod(
        this,
        [this, generation, stockBounds, baseline = std::move(baseline),
         first = std::move(first)] {
            if (generation != m_generation.load() || !baseline || !first) return;
            pauseTimeline();
            m_stockBoundsGui = stockBounds;
            m_timelineMode = TimelineMode::Chunks;
            m_pageScrubBaseline.clear();
            m_pageScrubFrames.clear();
            m_pageScrubHistoryBytes = 0;
            m_scrubBaseline = baseline;
            m_scrubFrames.clear();
            m_scrubHistoryBytes = 0;
            m_scrubCurrentChunks.clear();
            m_scrubChunkMirrorValid = false;
            m_scrubFrames.push_back(*first);
            m_timelineReady = true;
            emit scrubEnabledChanged();
            maybeStartAutoPresentation();
        },
        Qt::QueuedConnection);
}

void SimulationController::postTimelineStep(
    std::uint64_t generation, int segmentStep,
    std::shared_ptr<std::vector<ScrubChangedChunk>> changed,
    const camx::sim::ToolPose& pose,
    std::shared_ptr<const camx::sim::TriMesh> toolMesh)
{
    QMetaObject::invokeMethod(
        this,
        [this, generation, segmentStep, changed = std::move(changed), pose,
         toolMesh = std::move(toolMesh)] {
            if (generation != m_generation.load() || !m_timelineReady || !changed) return;
            if (m_timelineMode != TimelineMode::Chunks) return;
            // 帧按 worker 处理顺序到达；segmentStep 必须严格递增（批量帧可跳段）。
            if (segmentStep <= 0) return;
            if (!m_scrubFrames.empty() &&
                segmentStep <= m_scrubFrames.back().segmentStep)
                return;
            ScrubFrame f;
            f.segmentStep = segmentStep;
            f.changed = std::move(*changed);
            f.pose = pose;
            f.toolMesh = toolMesh;
            this->recordScrubFrame(std::move(f));
            if (!m_seeking && !livePresentationThrottled()) displayContacts(segmentStep);
            emit scrubEnabledChanged();
        },
        Qt::QueuedConnection);
}

void SimulationController::postNcTimelineBegin(
    std::uint64_t generation, const camx::sim::Aabb& stockBounds,
    std::map<camx::sim::ChunkCoord, std::shared_ptr<const camx::sim::TriMesh>> pages,
    const camx::sim::ToolPose& pose,
    std::shared_ptr<const camx::sim::TriMesh> toolMesh)
{
    QMetaObject::invokeMethod(
        this,
        [this, generation, stockBounds, pages = std::move(pages), pose,
         toolMesh = std::move(toolMesh)] {
            if (generation != m_generation.load()) return;
            pauseTimeline();
            m_timelineMode = TimelineMode::Pages;
            m_scrubBaseline.reset();
            m_scrubFrames.clear();
            m_scrubHistoryBytes = 0;
            m_scrubCurrentChunks.clear();
            m_scrubChunkMirrorValid = false;
            m_pageScrubStockBounds = stockBounds;
            m_pageScrubBaseline = std::move(pages);
            m_pageScrubCurrent.clear();
            m_pageScrubMirrorValid = false;
            m_pageScrubFrames.clear();
            m_pageScrubHistoryBytes = 0;
            PageScrubFrame first;
            first.segmentStep = 0;
            first.pose = pose;
            first.toolMesh = toolMesh;
            m_pageScrubFrames.push_back(std::move(first));
            m_seekTool.reset();
            m_timelineReady = true;
            emit scrubEnabledChanged();
            maybeStartAutoPresentation();
        },
        Qt::QueuedConnection);
}

namespace {

std::size_t simMeshBytes(const camx::sim::TriMesh& mesh) {
    return sizeof(camx::sim::TriMesh) +
           mesh.vertices.size() * sizeof(camx::sim::Vec3) +
           mesh.triangles.size() * sizeof(std::array<std::uint32_t, 3>) +
           mesh.sources.size() * sizeof(camx::sim::SurfaceSource);
}

std::size_t simChunkBytes(const camx::sim::ChunkMesh& mesh) {
    return sizeof(camx::sim::ChunkMesh) +
           mesh.vertices.size() * sizeof(camx::sim::MeshVertex) +
           mesh.indices.size() * sizeof(std::uint32_t) +
           mesh.sources.size() * sizeof(camx::sim::SurfaceSource);
}

// 按 segmentStep 将帧索引均匀映射到 buckets 个时间桶之一。
std::size_t uniformBucket(int step, std::size_t buckets, int maxStep) {
    if (buckets <= 1 || maxStep <= 1) return 0;
    const std::uint64_t s = static_cast<std::uint64_t>(std::max(0, step));
    const std::uint64_t b = static_cast<std::uint64_t>(buckets);
    const std::uint64_t m = static_cast<std::uint64_t>(maxStep);
    std::uint64_t idx = (s * b) / m;
    if (idx >= b) idx = b - 1;
    return static_cast<std::size_t>(idx);
}

} // namespace

void SimulationController::recordScrubFrame(ScrubFrame frame) {
    for (const ScrubChangedChunk& c : frame.changed) {
        if (c.mesh) m_scrubHistoryBytes += simChunkBytes(*c.mesh);
    }
    m_scrubFrames.push_back(std::move(frame));
    this->thinScrubHistory();
}

void SimulationController::thinScrubHistory() {
    // 超过内存预算时按全时间轴均匀分桶合并（保留首帧）。不能简单从尾部/头部
    // 两两合并：新帧不断追加在尾部会导致某一端被反复合并、回放只剩另一端细粒度。
    const auto mergeLater = [](ScrubFrame& dst, ScrubFrame& later) {
        dst.segmentStep = later.segmentStep;
        dst.pose = later.pose;
        dst.toolMesh = later.toolMesh;
        std::map<camx::sim::ChunkCoord, std::shared_ptr<const camx::sim::ChunkMesh>>
            merged;
        for (const ScrubChangedChunk& c : dst.changed)
            if (c.mesh) merged[c.coord] = c.mesh;
        for (const ScrubChangedChunk& c : later.changed)
            if (c.mesh) merged[c.coord] = c.mesh;
        dst.changed.clear();
        dst.changed.reserve(merged.size());
        for (auto& kv : merged) dst.changed.push_back({kv.first, std::move(kv.second)});
    };
    constexpr std::size_t kBudgetBytes = 256ull * 1024ull * 1024ull;
    if (m_scrubHistoryBytes <= kBudgetBytes) return;
    while (m_scrubHistoryBytes > kBudgetBytes && m_scrubFrames.size() > 2) {
        const std::size_t n = m_scrubFrames.size();
        const int maxStep = std::max(1, m_scrubFrames.back().segmentStep);
        const std::size_t buckets = std::max<std::size_t>(1, (n - 1) / 2);
        std::vector<ScrubFrame> acc(buckets);
        std::vector<bool> used(buckets, false);
        for (std::size_t i = 1; i < n; ++i) {
            ScrubFrame& f = m_scrubFrames[i];
            const std::size_t bi = uniformBucket(f.segmentStep, buckets, maxStep);
            if (!used[bi]) {
                acc[bi] = std::move(f);
                used[bi] = true;
            } else {
                mergeLater(acc[bi], f);
            }
        }
        std::vector<ScrubFrame> kept;
        kept.reserve(buckets + 1);
        kept.push_back(std::move(m_scrubFrames.front()));
        for (std::size_t b = 0; b < buckets; ++b) {
            if (used[b]) kept.push_back(std::move(acc[b]));
        }
        m_scrubFrames = std::move(kept);
        m_scrubHistoryBytes = 0;
        for (const ScrubFrame& f : m_scrubFrames) {
            for (const ScrubChangedChunk& c : f.changed) {
                if (c.mesh) m_scrubHistoryBytes += simChunkBytes(*c.mesh);
            }
        }
        m_scrubChunkMirrorValid = false;
        m_scrubAppliedStep = -1;
    }
}

void SimulationController::recordPageScrubFrame(PageScrubFrame frame) {
    for (const auto& kv : frame.pages) {
        if (kv.second) m_pageScrubHistoryBytes += simMeshBytes(*kv.second);
    }
    m_pageScrubFrames.push_back(std::move(frame));
    this->thinPageScrubHistory();
}

void SimulationController::thinPageScrubHistory() {
    // 回放快照内存预算：超过后按全时间轴均匀分桶合并增量（画面状态仍正确，
    // 回放粒度在全时间轴上均匀变粗，避免只有一段保留细粒度）。
    const auto mergeLater = [](PageScrubFrame& dst, PageScrubFrame& later) {
        dst.segmentStep = later.segmentStep;
        dst.pose = later.pose;
        dst.toolMesh = later.toolMesh;
        for (auto& kv : later.pages) dst.pages[kv.first] = std::move(kv.second);
        for (const camx::sim::ChunkCoord& key : later.removals) {
            dst.pages.erase(key);
            dst.removals.insert(key);
        }
        for (const auto& kv : dst.pages) dst.removals.erase(kv.first);
    };
    constexpr std::size_t kBudgetBytes = 256ull * 1024ull * 1024ull;
    if (m_pageScrubHistoryBytes <= kBudgetBytes) return;
    while (m_pageScrubHistoryBytes > kBudgetBytes && m_pageScrubFrames.size() > 2) {
        const std::size_t n = m_pageScrubFrames.size();
        const int maxStep = std::max(1, m_pageScrubFrames.back().segmentStep);
        const std::size_t buckets = std::max<std::size_t>(1, (n - 1) / 2);
        std::vector<PageScrubFrame> acc(buckets);
        std::vector<bool> used(buckets, false);
        for (std::size_t i = 1; i < n; ++i) {
            PageScrubFrame& f = m_pageScrubFrames[i];
            const std::size_t bi = uniformBucket(f.segmentStep, buckets, maxStep);
            if (!used[bi]) {
                acc[bi] = std::move(f);
                used[bi] = true;
            } else {
                mergeLater(acc[bi], f);
            }
        }
        std::vector<PageScrubFrame> kept;
        kept.reserve(buckets + 1);
        kept.push_back(std::move(m_pageScrubFrames.front()));
        for (std::size_t b = 0; b < buckets; ++b) {
            if (used[b]) kept.push_back(std::move(acc[b]));
        }
        m_pageScrubFrames = std::move(kept);
        m_pageScrubHistoryBytes = 0;
        for (const PageScrubFrame& f : m_pageScrubFrames) {
            for (const auto& kv : f.pages) {
                if (kv.second) m_pageScrubHistoryBytes += simMeshBytes(*kv.second);
            }
        }
        // 帧索引已变化:放弃顺序增量镜像,下次 seek 从基线重建目标页集合。
        m_pageScrubMirrorValid = false;
        m_scrubAppliedStep = -1;
    }
}

void SimulationController::postNcTimelineFrame(
    std::uint64_t generation, int segmentStep,
    std::map<camx::sim::ChunkCoord, std::shared_ptr<const camx::sim::TriMesh>> pages,
    std::set<camx::sim::ChunkCoord> removals, const camx::sim::ToolPose& pose,
    std::shared_ptr<const camx::sim::TriMesh> toolMesh)
{
    QMetaObject::invokeMethod(
        this,
        [this, generation, segmentStep, pages = std::move(pages),
         removals = std::move(removals), pose, toolMesh = std::move(toolMesh)] {
            if (generation != m_generation.load() || !m_timelineReady) return;
            if (m_timelineMode != TimelineMode::Pages) return;
            if (segmentStep <= 0) return;
            if (!m_pageScrubFrames.empty() &&
                segmentStep <= m_pageScrubFrames.back().segmentStep)
                return;
            PageScrubFrame f;
            f.segmentStep = segmentStep;
            f.pages = std::move(pages);
            f.removals = std::move(removals);
            f.pose = pose;
            f.toolMesh = toolMesh;
            this->recordPageScrubFrame(std::move(f));
            if (!m_seeking && !livePresentationThrottled()) displayContacts(segmentStep);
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

int SimulationController::timelineFrameCount() const
{
    if (!m_timelineReady) return 0;
    if (m_timelineMode == TimelineMode::Pages)
        return static_cast<int>(m_pageScrubFrames.size());
    if (m_timelineMode == TimelineMode::Chunks)
        return static_cast<int>(m_scrubFrames.size());
    return 0;
}

int SimulationController::timelineFrameStep(int frameIndex) const
{
    const int n = timelineFrameCount();
    if (n <= 0) return 0;
    const int idx = std::clamp(frameIndex, 0, n - 1);
    if (m_timelineMode == TimelineMode::Pages)
        return m_pageScrubFrames[static_cast<std::size_t>(idx)].segmentStep;
    return m_scrubFrames[static_cast<std::size_t>(idx)].segmentStep;
}

void SimulationController::seek(int step)
{
    if (!scrubEnabled()) return;
    if (m_timelinePlaying) pauseTimeline();

    // 帧按时间预算批量生成：选 segmentStep <= 请求段号的最后一帧作为回放目标。
    const int nFrames = timelineFrameCount();
    int target = 0;
    for (int i = 1; i < nFrames; ++i) {
        if (timelineFrameStep(i) <= step)
            target = i;
        else
            break;
    }
    const bool targetIsFinal = nFrames > 0 && target == nFrames - 1;
    const bool needApplySimplifiedFinal =
        targetIsFinal && !m_simplifiedChunks.empty() && !m_simplifiedFinalApplied;
    if (m_cursor == step && m_cursor == timelineFrameStep(target) && target == m_scrubAppliedStep && !needApplySimplifiedFinal && !m_collisionSelected)
        return; // 同一帧不重复重建（简化后的最终帧尚未应用时除外）

    // 用户接管画面:后续 worker 实时帧不再覆盖;若仍在运行则请求暂停。
    m_seeking = true;
    if (m_running) emit timelinePlayingChanged();
    if (m_running && !ncAnimation()) pause();

    resetSurface();
    applyTimelineFrame(target, true);
    if (ncAnimation() && step>m_cursor && step<timelineFrameStep(nFrames-1)) {
        m_cursor=step;
        m_surfaceClock.invalidate();
        if (!m_path.empty()) tickNc(0);
        else tickMachine(0);
    }
}

void SimulationController::applyTimelineFrame(int frameIndex, bool updateDisplayStep)
{
    m_collisionSelected = false;
    m_frameFraction = 0;
    const int nFrames = timelineFrameCount();
    if (nFrames <= 0) return;
    const int n = std::clamp(frameIndex, 0, nFrames - 1);
    if (m_timelineMode == TimelineMode::Pages)
        applyPageScrubFrame(n);
    else
        applyScrubFrame(n);
    m_scrubAppliedStep = n;
    if (updateDisplayStep) {
        const int shownStep = timelineFrameStep(n);
        m_cursor = shownStep;
        displayContacts(m_cursor,n==0);
        if (shownStep != m_displayStep) {
            m_displayStep = shownStep;
            emit displayStepChanged();
        }
    }
}

void SimulationController::applyPageScrubFrame(int frameIndex)
{
    if (!m_timelineReady || m_timelineMode != TimelineMode::Pages || !m_viewport)
        return;
    const int maxFrame = static_cast<int>(m_pageScrubFrames.size()) - 1;
    const int n = std::clamp(frameIndex, 0, maxFrame);
    const PageScrubFrame& frame = m_pageScrubFrames[static_cast<std::size_t>(n)];

    auto toPageMesh = [](const std::map<ChunkCoord, std::shared_ptr<const TriMesh>>& m) {
        std::vector<camx::sim::ChunkPageMesh> list;
        list.reserve(m.size());
        for (const auto& kv : m) {
            if (!kv.second || kv.second->triangles.empty()) continue;
            list.push_back({kv.first, kv.second});
        }
        return list;
    };

    const bool useSimplifiedFinal = (n == maxFrame) && !m_simplifiedChunks.empty();
    if (useSimplifiedFinal) {
        std::map<ChunkCoord, std::shared_ptr<const TriMesh>> target;
        std::vector<ChunkPageMesh> pages =
            buildPagesFromSimplifiedChunks(m_simplifiedChunks, &target);
        m_pageScrubCurrent = std::move(target);
        m_pageScrubMirrorValid = false;
        applySimPageSet(m_pageScrubStockBounds, pages, false);
        m_simplifiedFinalApplied = true;
    } else {
        const bool sequential =
            m_pageScrubMirrorValid && frameIndex == m_scrubAppliedStep + 1 && n >= 1;
        if (sequential) {
            // 顺序播放：只应用本帧页增量，避免每帧重建整模型页集合。
            std::vector<ChunkCoord> removed;
            std::map<ChunkCoord, std::shared_ptr<const TriMesh>> changed;
            for (const ChunkCoord& key : frame.removals) {
                if (m_pageScrubCurrent.erase(key) > 0) removed.push_back(key);
            }
            for (const auto& kv : frame.pages) {
                if (!kv.second) continue;
                m_pageScrubCurrent[kv.first] = kv.second;
                changed[kv.first] = kv.second;
            }
            applySimPageRemovals(removed);
            if (!changed.empty()) applySimPageUpserts(toPageMesh(changed));
        } else {
            // 任意跳转：从基线重建目标页集合，与当前镜像比较后只传差异页。
            std::map<ChunkCoord, std::shared_ptr<const TriMesh>> target =
                m_pageScrubBaseline;
            for (int i = 1; i <= n; ++i) {
                const PageScrubFrame& f = m_pageScrubFrames[static_cast<std::size_t>(i)];
                for (const ChunkCoord& key : f.removals) target.erase(key);
                for (const auto& kv : f.pages) {
                    if (kv.second) target[kv.first] = kv.second;
                }
            }
            if (!m_pageScrubMirrorValid) {
                m_pageScrubCurrent = target;
                const std::vector<ChunkPageMesh> pages = toPageMesh(target);
                applySimPageSet(m_pageScrubStockBounds, pages, false);
            } else {
                std::vector<ChunkCoord> removed;
                std::map<ChunkCoord, std::shared_ptr<const TriMesh>> changed;
                for (const auto& kv : m_pageScrubCurrent) {
                    if (target.find(kv.first) == target.end())
                        removed.push_back(kv.first);
                }
                for (const auto& kv : target) {
                    const auto it = m_pageScrubCurrent.find(kv.first);
                    if (it == m_pageScrubCurrent.end() || it->second != kv.second)
                        changed[kv.first] = kv.second;
                }
                applySimPageRemovals(removed);
                if (!changed.empty()) applySimPageUpserts(toPageMesh(changed));
                m_pageScrubCurrent = std::move(target);
            }
        }
        m_pageScrubMirrorValid = true;
        m_simplifiedFinalApplied = false;
    }

    if (frame.toolMesh && frame.toolMesh != m_seekTool) {
        applySimToolMesh(*frame.toolMesh);
        m_seekTool = frame.toolMesh;
    }
    applySimToolPose(frame.pose);
    setCurrentToolState(frame.pose, frame.toolMesh);
    m_stockBoundsGui = m_pageScrubStockBounds;
    m_scrubAppliedStep = n;
}

bool SimulationController::livePresentationThrottled() const
{
    return m_running && !m_finalOnly && m_playbackSpeed < .999;
}

void SimulationController::updatePlaybackTimerInterval()
{
    if (!m_playTimer) return;
    m_playClock.start();
    m_playTimer->setInterval(16);
}

void SimulationController::setPlaybackSpeed(qreal speed)
{
    const qreal v = std::clamp(speed, 0.02, 1.0);
    if (qFuzzyCompare(m_playbackSpeed, v)) return;
    m_playbackSpeed = v;
    updatePlaybackTimerInterval();
    if (m_running && (!m_seeking || m_timelinePlaying)) {
        if (!livePresentationThrottled()) {
            if (m_timelinePlaying) {
                m_seeking = false;
                pauseTimeline();
                if (!pauseForContact(timelineFrameStep(timelineFrameCount()-1)))
                    presentCheckpoint(timelineFrameCount()-1);
            }
        } else if (m_timelineReady) {
            maybeStartAutoPresentation();
        }
    }
    emit playbackSpeedChanged();
}

void SimulationController::presentCheckpoint(int frame)
{
    if (frame < 0) return;
    resetSurface();
    m_surfaceClock.invalidate();
    m_scrubChunkMirrorValid = false;
    m_pageScrubMirrorValid = false;
    applyTimelineFrame(frame,true);
}

void SimulationController::maybeStartAutoPresentation()
{
    // 注意：时间轴刚建立时只有基帧（frameCount==1），scrubEnabled() 尚未为真；
    // 这里不能用 scrubEnabled() 作为门槛，否则慢速实时动画永远不会启动。
    if (followingLive() && !livePresentationThrottled()) emit timelinePlayingChanged();
    if (!livePresentationThrottled() || timelineFrameCount() <= 0 ||
        m_timelinePlaying)
        return;
    m_timelinePlaying = true;
    updatePlaybackTimerInterval();
    // 满速转慢速时从最后已提交的检查点开始，进度通知可能滞后于画面。
    presentCheckpoint(timelineFrameCount()-1);
    m_playTimer->start();
    emit timelinePlayingChanged();
}

void SimulationController::playTimeline()
{
    if ((m_running && !ncAnimation()) || !scrubEnabled() || m_timelinePlaying) return;
    const int nFrames = timelineFrameCount();
    if (nFrames <= 1) return;
    if (m_running && !livePresentationThrottled()) {
        if (pauseForContact(timelineFrameStep(nFrames-1))) return;
        m_seeking = false;
        presentCheckpoint(nFrames-1);
        return;
    }
    m_seeking = !m_running;
    // 实时帧覆盖后或停在末尾时，从初始帧重新播放。
    if ((m_scrubAppliedStep < 0 && !ncAnimation()) || (!m_running && m_cursor >= timelineFrameStep(nFrames-1))) {
        resetSurface();
        applyTimelineFrame(0, true);
    }
    m_timelinePlaying = true;
    updatePlaybackTimerInterval();
    m_playTimer->start();
    emit timelinePlayingChanged();
}

void SimulationController::pauseTimeline()
{
    if (m_playTimer) m_playTimer->stop();
    if (!m_timelinePlaying) return;
    m_timelinePlaying = false;
    emit timelinePlayingChanged();
}

void SimulationController::toggleTimelinePlayback()
{
    if (m_timelinePlaying) {
        m_seeking = true;
        pauseTimeline();
    } else if (followingLive() && !livePresentationThrottled()) {
        m_seeking = true;
        emit timelinePlayingChanged();
    } else {
        playTimeline();
        if (m_running && !livePresentationThrottled()) emit timelinePlayingChanged();
    }
}

void SimulationController::tickNc(double seconds)
{
    using namespace camx::playback;
    const int last=timelineFrameCount()-1;
    const int ready=std::min(int(m_path.size()),timelineFrameStep(last));
    const auto& events=m_collisions.events;
    bool stop=false;
    while (seconds>0 && m_cursor<ready) {
        const int i=int(m_cursor);
        const double dt=duration(m_path[i],m_feedPlayback);
        const double end=std::min(i+1.,m_cursor+seconds/dt);
        if (m_pauseOnContact && m_shownContacts<events.size() &&
            contactTime(events[m_shownContacts])<=end) {
            m_cursor=std::max(m_cursor,contactTime(events[m_shownContacts]));
            stop=true;
            break;
        }
        // A partial move consumes this tick. Subtracting two rounded positions
        // can otherwise leave a sub-ULP time remainder and stall the event loop.
        seconds = end < i+1. ? 0. : seconds-(end-m_cursor)*dt;
        m_cursor=end;
    }
    if (m_cursor>=ready && !m_running && !stop) {
        resetSurface();
        m_scrubChunkMirrorValid=false;
        applyTimelineFrame(last,true);
        pauseTimeline();
        return;
    }
    if (!ready) return;
    const int i=std::min(int(m_cursor),ready-1);
    const auto& move=m_path[i];
    const auto pose=stop ? events[m_shownContacts].pose
                         : makeToolPose(position(move,m_cursor-i),{0,0,1});
    if (m_triHistory && !m_triHistory->disabled && m_previewStock) {
        advanceTriSurface();
    } else if (m_zMapPreview && m_previewStock) {
        if (!m_surfaceClock.isValid() || m_surfaceClock.elapsed()>=40 || stop) {
            m_surfaceClock.start();
            advanceSurface(m_cursor);
        }
    } else {
        // No resampling or Z-MAP fallback when the Tri-Dexel history exceeds its budget.
        if (m_triHistory && m_triHistory->disabled) {
            resetSurface();
            m_triHistory.reset();
            m_scrubAppliedStep=-1;
            m_scrubChunkMirrorValid=false;
        }
        int frame=std::max(0,m_scrubAppliedStep);
        while (frame<last && timelineFrameStep(frame+1)<=m_cursor) ++frame;
        if (frame!=m_scrubAppliedStep) applyScrubFrame(frame);
    }
    const auto it=m_collisionMeshes.find(stop ? events[m_shownContacts].tool : move.tool);
    if (it!=m_collisionMeshes.end() && m_seekTool!=it->second) {
        m_seekTool=it->second;
        applySimToolMesh(*m_seekTool);
    }
    applySimToolPose(pose);
    setCurrentToolState(pose,m_seekTool);
    if (m_displayStep!=int(m_cursor)) {
        m_displayStep=int(m_cursor);
        emit displayStepChanged();
    }
    displayContacts(m_cursor);
    if (stop) {
        m_seeking=true;
        pauseTimeline();
    }
}

struct SimulationController::TriFrame {
    std::shared_ptr<camx::playback::TriHistory> history;
    std::shared_ptr<camx::playback::TriSurface> surface;
    camx::sim::ChunkPageBatch batch;
    std::atomic<bool> stale{false};
};

void SimulationController::resetSurface()
{
    m_preview.reset();
    m_surfaceClock.invalidate();
    m_triSurface.reset();
    m_triRequested=0;
    if (m_pendingTri) m_pendingTri->stale=true;
}

void SimulationController::advanceTriSurface()
{
    if (m_pendingTri || m_triRequested>=m_cursor || !m_triHistory || m_triHistory->disabled)
        return;
    if (!m_triSurface && !m_triHistory->at(0)) return;
    m_triRequested=m_cursor;
    // One job in flight. Superseded positions are coalesced without blocking the GUI.
    auto frame=std::make_shared<TriFrame>();
    frame->history=m_triHistory;
    frame->surface=m_triSurface;
    m_pendingTri=frame;
    auto promise=std::make_shared<QPromise<void>>();
    promise->start();
    auto* watcher=new QFutureWatcher<void>(this);
    connect(watcher,&QFutureWatcher<void>::finished,this,[this,watcher] {
        watcher->deleteLater();
        collectTriFrame();
    });
    watcher->setFuture(promise->future());
    QThreadPool::globalInstance()->start([frame,promise,stock=m_previewStock,target=m_cursor] {
        try {
            if (!frame->surface && !frame->stale)
                frame->surface=std::make_shared<camx::playback::TriSurface>(frame->history,*stock);
            if (!frame->stale) frame->batch=frame->surface->render(target,&frame->stale);
        } catch (...) {
            // Keep using the exact SIM checkpoints if a display-only allocation fails.
            frame->history->disabled=true;
        }
        promise->finish();
    });
}

void SimulationController::collectTriFrame()
{
    if (!m_pendingTri) return;
    auto frame=std::move(m_pendingTri);
    if (frame->stale || frame->history!=m_triHistory) {
        // A seek can supersede an in-flight request while playback is paused.
        if (m_triHistory && m_previewStock && !m_path.empty() && m_cursor>0 &&
            m_cursor<m_path.size() && m_playbackSpeed<.999)
            advanceTriSurface();
        return;
    }
    if (m_triHistory->disabled) return;
    m_triSurface=std::move(frame->surface);
    const auto& batch=frame->batch;
    if (batch.replaceAll) applySimPageSet(batch.stockBounds,batch.pages,false);
    else {
        if (!batch.removals.empty()) applySimPageRemovals(batch.removals);
        if (!batch.pages.empty()) applySimPageUpserts(batch.pages);
    }
    m_scrubChunkMirrorValid=false;
    if (m_cursor>m_triRequested) advanceTriSurface();
}

void SimulationController::advanceSurface(double cursor)
{
    using namespace camx::sim;
    if (cursor<=0) return;
    if (!m_preview || m_preview->cursor>cursor) {
        const auto box=m_previewStock->boundingBox();
        const Vec3 span=box.max-box.min;
        // Bound the transient display grid independently of the accuracy selected for export.
        const double pitch=std::max({m_previewPitch,.25,std::sqrt(span.x*span.y/2000000.),
                                     span.x/16000.,span.y/16000.});
        m_preview=std::make_shared<camx::playback::Preview>(box,pitch);
        m_preview->pages.reset(box);
    }
    auto& p=*m_preview;
    QElapsedTimer budget;
    budget.start();
    while (p.cursor<cursor) {
        const int i=int(p.cursor);
        const auto& m=m_path[i];
        const double a=p.cursor-i, b=std::min(1.,cursor-i);
        p.cursor=i+b;
        if ((m_checkDuringPlayback && (m.kind==NcMoveKind::Rapid || m.spindleStopped)) ||
            std::min(m.start.z,m.end.z)>=p.grid.stockTop) continue;
        const bool second=m.tool==2;
        const double diameter=second?m_ncTool2Diameter:m_ncToolDiameter;
        const double corner=second?m_ncTool2CornerRadius:m_ncToolCornerRadius;
        const double length=second?m_ncTool2Length:m_ncToolLength;
        if (corner<=0 && p.flat(i,m,b,diameter*.5)) {
            if (budget.elapsed()>6) break;
            continue;
        }
        const auto profile=corner<=0 ? makeFlatEndProfile(diameter,length)
            : corner>=diameter*.5 ? makeBallEndProfile(diameter,length)
                                  : makeCornerRadiusProfile(diameter,corner,length);
        const int count=m.kind==NcMoveKind::Arc
            ? std::clamp(int(std::ceil(std::abs(camx::playback::arcSweep(m))*(b-a)/.05)),1,128) : 1;
        auto start=makeToolPose(camx::playback::position(m,a),{0,0,1});
        for (int j=1;j<=count;++j) {
            auto end=makeToolPose(camx::playback::position(m,a+(b-a)*j/count),{0,0,1});
            ZMapSweepProcessor{}.process(p.grid,profile,start,end,0,&p.tiles);
            start=end;
        }
        if (budget.elapsed()>6) break;
    }
    // Seeking can jump across thousands of blocks. Keep the real checkpoint
    // visible until its display surface has caught up, never restore uncut stock.
    if (p.cursor<cursor && !p.installed) return;
    auto dirty=p.tiles.consumeDirtyChunks();
    if (dirty.empty()) return;
    if (!p.installed) p.visible=buildStockTileMeshes(*m_previewStock,m_previewStock->boundingBox(),20.);
    for (const auto& req:dirty) {
        auto snap=p.tiles.createSnapshot(p.grid,req.coord);
        auto mesh=p.tiles.rebuild(snap);
        mesh.meshVersion=p.grid.version+1;
        if (mesh.empty()) p.visible.erase(req.coord);
        else p.visible[req.coord]=std::move(mesh);
        p.tiles.markUploaded(req.coord,snap.sourceVersion);
    }
    auto batch=p.pages.build(p.visible,!p.installed);
    if (!p.installed) applySimPageSet(batch.stockBounds,batch.pages,false);
    else {
        applySimPageRemovals(batch.removals);
        applySimPageUpserts(batch.pages);
    }
    p.installed=true;
    m_scrubChunkMirrorValid=false;
}

void SimulationController::tickMachine(double seconds)
{
    const int last=timelineFrameCount()-1;
    const int ready=std::min(timelineFrameStep(last),int(m_machinePoses.size())-1);
    if (ready<=0) {
        if (!m_running) pauseTimeline();
        return;
    }
    while (seconds>0 && m_cursor<ready) {
        const int i=int(m_cursor);
        const auto& a=m_machinePoses[i];
        const auto& b=m_machinePoses[i+1];
        const double dt=std::max({.0001,(b.tipPosition-a.tipPosition).length()/400.,
                                  (b.toolAxis-a.toolAxis).length()/4.});
        const double end=std::min(i+1.,m_cursor+seconds/dt);
        seconds=end<i+1. ? 0. : seconds-(end-m_cursor)*dt;
        m_cursor=end;
    }
    if (!m_running && m_cursor>=ready) {
        applyTimelineFrame(last,true);
        pauseTimeline();
        return;
    }
    int frame=std::max(0,m_scrubAppliedStep);
    while (frame<last && timelineFrameStep(frame+1)<=m_cursor) ++frame;
    if (frame!=m_scrubAppliedStep) applyPageScrubFrame(frame);
    const int i=std::min(int(m_cursor),ready-1);
    const double t=m_cursor-i;
    const auto& a=m_machinePoses[i];
    const auto& b=m_machinePoses[i+1];
    const auto axis=a.toolAxis+(b.toolAxis-a.toolAxis)*t;
    const auto pose=camx::sim::makeToolPose(a.tipPosition+(b.tipPosition-a.tipPosition)*t,
                                             axis.lengthSq()>1e-12 ? axis : a.toolAxis);
    if (i+1<int(m_machineTools.size()) && m_machineTools[i+1] && m_machineTools[i+1]!=m_seekTool) {
        m_seekTool=m_machineTools[i+1];
        applySimToolMesh(*m_seekTool);
    }
    applySimToolPose(pose);
    setCurrentToolState(pose,m_seekTool);
    if (int(m_cursor)!=m_displayStep) {
        m_displayStep=int(m_cursor);
        emit displayStepChanged();
    }
    emit machineSampleChanged(m_cursor);
    displayContacts(m_cursor);
}

void SimulationController::onPlaybackTick()
{
    if (!m_timelinePlaying) return;
    const int nFrames = timelineFrameCount();
    if (nFrames <= 0) return;
    // 回放最大档直接消费缓存，每次刷新一帧，不按实际路径长度重新计时。
    if (!m_running && m_playbackSpeed>=.999) {
        int next=std::max(0,m_scrubAppliedStep+1);
        while (next<nFrames && timelineFrameStep(next)<=m_cursor) ++next;
        if (pauseForContact(timelineFrameStep(next))) return;
        if (m_preview || m_triSurface || (m_pendingTri && !m_pendingTri->stale) || next!=m_scrubAppliedStep+1)
            presentCheckpoint(std::min(next,nFrames-1));
        else if (next<nFrames)
            applyTimelineFrame(next,true);
        if (next>=nFrames-1) pauseTimeline();
        return;
    }
    const double dt = std::clamp(m_playClock.nsecsElapsed()*1e-9,0.,.05)*m_playbackSpeed;
    m_playClock.restart();
    if (!m_path.empty()) {
        tickNc(dt);
        return;
    }
    if (!m_machinePoses.empty()) {
        tickMachine(dt);
        return;
    }
    const int cur = m_scrubAppliedStep;
    if (cur < 0) {
        applyTimelineFrame(0, true);
        return;
    }
    if (cur >= nFrames - 1) {
        // 运行中：等待 worker 继续产生时间轴帧；结束后停在末帧。
        if (!m_running) pauseTimeline();
        return;
    }
    const int next = cur + 1;
    const auto poseAt = [&](int i) {
        return m_timelineMode==TimelineMode::Pages ? m_pageScrubFrames[i].pose : m_scrubFrames[i].pose;
    };
    const auto a=poseAt(cur), b=poseAt(next);
    const auto d=b.tipPosition-a.tipPosition;
    m_frameFraction += dt/std::max(1./60.,d.length()/400.);
    if (m_frameFraction<1.) {
        const auto axis=a.toolAxis+(b.toolAxis-a.toolAxis)*m_frameFraction;
        auto pose=camx::sim::makeToolPose(a.tipPosition+d*m_frameFraction,
                                           axis.lengthSq()>1e-12 ? axis : a.toolAxis);
        applySimToolPose(pose);
        setCurrentToolState(pose,nullptr);
        displayContacts(timelineFrameStep(cur)+(timelineFrameStep(next)-timelineFrameStep(cur))*m_frameFraction);
        return;
    }
    applyTimelineFrame(next, true);
    if (!m_running && next >= nFrames - 1) pauseTimeline();
}

void SimulationController::applyScrubFrame(int step)
{
    if (!m_timelineReady || !m_scrubBaseline || !m_viewport) return;

    const int maxStep = static_cast<int>(m_scrubFrames.size()) - 1;
    const int n = std::clamp(step, 0, maxStep);

    const bool useSimplifiedFinal = (n == maxStep) && !m_simplifiedChunks.empty();
    if (useSimplifiedFinal) {
        std::map<ChunkCoord, const ChunkMesh*> visible;
        for (const auto& kv : m_simplifiedChunks)
            visible.emplace(kv.first, &kv.second);
        PageBatch batch = buildPageBatchPtrs(visible);
        applySimPageSet(batch.stockBounds, batch.pages, false);
        m_scrubChunkMirrorValid = false;
        m_scrubCurrentChunks.clear();
    } else {
        const ScrubFrame& frame = m_scrubFrames[static_cast<std::size_t>(n)];
        const bool sequential =
            m_scrubChunkMirrorValid && n == m_scrubAppliedStep + 1 && n >= 1;
        if (sequential) {
            // 顺序播放：只合并受影响页并增量更新视口，避免每帧重建整模型页集合。
            std::set<ChunkCoord> affectedPages;
            for (const ScrubChangedChunk& c : frame.changed) {
                if (!c.mesh) continue;
                m_scrubCurrentChunks[c.coord] = c.mesh;
                affectedPages.insert(camx::sim::pageOfChunk(c.coord));
            }
            std::map<ChunkCoord, std::vector<const ChunkMesh*>> groups;
            for (const auto& kv : m_scrubCurrentChunks) {
                if (!kv.second || kv.second->empty()) continue;
                const ChunkCoord pk = camx::sim::pageOfChunk(kv.first);
                if (affectedPages.count(pk)) groups[pk].push_back(kv.second.get());
            }
            std::vector<camx::sim::ChunkPageMesh> upserts;
            std::vector<ChunkCoord> removals;
            for (const ChunkCoord& pk : affectedPages) {
                const auto it = groups.find(pk);
                if (it == groups.end()) {
                    removals.push_back(pk);
                } else {
                    upserts.push_back(
                        {pk, std::make_shared<const camx::sim::TriMesh>(
                                 mergeChunkList(it->second))});
                }
            }
            applySimPageRemovals(removals);
            if (!upserts.empty()) applySimPageUpserts(upserts);
        } else {
            // 任意跳转：由基线 + 第 1..n 帧变化重建目标可见 Chunk 集合与页集合。
            m_scrubCurrentChunks = *m_scrubBaseline;
            for (int i = 1; i <= n; ++i) {
                for (const ScrubChangedChunk& c :
                     m_scrubFrames[static_cast<std::size_t>(i)].changed) {
                    if (c.mesh) m_scrubCurrentChunks[c.coord] = c.mesh;
                }
            }
            std::map<ChunkCoord, const ChunkMesh*> visible;
            for (const auto& kv : m_scrubCurrentChunks)
                if (kv.second) visible.emplace(kv.first, kv.second.get());
            PageBatch batch = buildPageBatchPtrs(visible);
            applySimPageSet(batch.stockBounds, batch.pages, false);
        }
        m_scrubChunkMirrorValid = true;
    }

    const ScrubFrame& frame = m_scrubFrames[static_cast<std::size_t>(n)];
    // 3 轴双刀场景会换刀:只有刀具模板真的变了才重新上传。
    if (frame.toolMesh && frame.toolMesh != m_seekTool) {
        applySimToolMesh(*frame.toolMesh);
        m_seekTool = frame.toolMesh;
    }

    m_simplifiedFinalApplied = useSimplifiedFinal;
    applySimToolPose(frame.pose);
    setCurrentToolState(frame.pose, frame.toolMesh);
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
    const ZMapModel& model, ChunkManager& chunks,
    std::map<ChunkCoord, ChunkMesh>& visible)
{
    const std::vector<ChunkRebuildRequest> reqs = chunks.consumeDirtyChunks();
    if (reqs.empty()) return;

    const int workers = static_cast<int>(workerBudget());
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
        // S 件使用连续摆动的球头刀，不在缓斜壁上推断层铣台阶。
        SurfaceReconstructionConfig surface;
        surface.extraction = SurfaceExtractionMode::SmoothBoundaryLoop;
        ChunkManager chunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, kChunkSize, 1},
                            GeometryTolerance{}, surface);

        // 未切削区域直接用毛坯 STL/长方体直显，不再为整块毛坯做 Chunk 重建。
        const Aabb stockAabb = triDexelModelAabb(model);
        std::map<ChunkCoord, ChunkMesh> visible = buildStockChunkMeshes(
            makeBoxStockMesh(stockAabb), Vec3{0.0, 0.0, 0.0}, kChunkSize);
        if (m_cancel.load()) {
            postFinished(generation, true,
                         QStringLiteral("已暂停：0/%1 段").arg(kSegments), true);
            return;
        }

        const ToolProfile profile = makeBallEndProfile(6.0, 20.0);
        const ToolMesh tool = revolveProfileWithTolerance(profile, 0.005);
        const auto toolPtr =
            std::make_shared<const TriMesh>(buildToolDisplayMesh(tool.mesh));
        const std::vector<ToolPose> poses = makeSPoses(kSegments);
        // 5 轴：按刀半径与弦高自适应，姿态变化细、长直线粗。
        const InterpolationConfig sInterp = adaptiveInterpolationForTool(
            3.0, std::max(0.02, dexelStep * 0.1), 1.5, 0.05);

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
            bopts.interpolation = sInterp;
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
            // 只重建切削 dirty Chunk；未切削 Chunk 继续使用毛坯直显网格。
            rebuildDirtyParallel(model, chunks, visible);
            postSimulationFrame(generation, buildPageBatch(visible, true),
                                poses.back(), toolPtr);
            postSweptVolume(generation, swept, sweptSteps);
            postProgress(generation, kSegments, kSegments);
            postChunkSimplify(
                generation,
                std::make_shared<const std::map<ChunkCoord, ChunkMesh>>(
                    std::move(visible)),
                makeChunkParamsForModel(effectiveSamplingStepMm(model),
                                        triDexelModelAabb(model), false));
            postFinished(generation, true,
                         QStringLiteral("S 件仿真完成（批量）：%1 段，最终版本 v%2")
                             .arg(kSegments)
                             .arg(static_cast<qulonglong>(model.version)),
                         false);
            return;
        }

        if (!finalOnly) {
            // 首帧：刀具模板、毛坯页与初始位姿原子提交。
            postSimulationFrame(generation, buildPageBatch(visible, true),
                                poses.front(), toolPtr);
            postSweptVolume(generation, swept, sweptSteps);
            // 回放缓存:第 0 帧 = 未加工的毛坯。
            postTimelineBegin(generation, m_stockBoundsWorker, makeScrubBaseline(visible),
                              makeScrubFrame(poses.front(), toolPtr));
        }
        postProgress(generation, 0, kSegments);

        MotionSegmentOptions opts;
        opts.interpolation = sInterp;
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

        int i = 0;
        while (i < kSegments) {
            if (m_cancel.load()) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：%1/%2 段").arg(i).arg(kSegments),
                             true);
                return;
            }
            const int frameFirst = i;
            // 时间预算内尽量多扫掠：只改 Tri-Dexel 数据并标记 dirty Chunk。
            while (i < kSegments && !m_cancel.load()) {
                if (i > frameFirst) break;
                const MotionSegmentResult r =
                    proc.process(model, profile, tool,
                                 poses[static_cast<std::size_t>(i)],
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
                ++i;
            }
            if (i == frameFirst) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：%1/%2 段").arg(i).arg(kSegments),
                             true);
                return;
            }
            postStatus(generation, QStringLiteral("S 件加工中：第 %1/%2 段…")
                                       .arg(i)
                                       .arg(kSegments));
            if (!finalOnly) {
                // 每帧最多一次：统一重建本帧累积的 dirty Chunk，再与最新刀位原子提交。
                std::vector<ScrubChangedChunk> changed =
                    settleAnimationFrame(rebuild, model, chunks, visible);
                postSimulationFrame(generation, buildPageBatch(visible, false),
                                    poses[static_cast<std::size_t>(i)]);
                postTimelineStep(
                    generation, i,
                    std::make_shared<std::vector<ScrubChangedChunk>>(std::move(changed)),
                    poses[static_cast<std::size_t>(i)], toolPtr);
            }
            postProgress(generation, i, kSegments);
            if (m_cancel.load()) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：%1/%2 段").arg(i).arg(kSegments),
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
            postSimulationFrame(generation, buildPageBatch(visible, true),
                                poses.back(), toolPtr);
            postSweptVolume(generation, swept, sweptSteps);
        }

        postChunkSimplify(
            generation,
            std::make_shared<const std::map<ChunkCoord, ChunkMesh>>(
                std::move(visible)),
            makeChunkParamsForModel(effectiveSamplingStepMm(model),
                                    triDexelModelAabb(model), false));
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

void SimulationController::runWorkerTriDexelDemo(std::uint64_t generation,
                                                 double dexelStep, bool finalOnly,
                                                 const TriDexelDemoConfig& cfg)
{
    try {
        postStatus(generation, QStringLiteral("准备毛坯（Tri-Dexel %1 mm）…")
                                   .arg(dexelStep));
        if (cfg.ops.empty() || cfg.ops.front().poses.empty()) {
            postFinished(generation, false, QStringLiteral("Tri-Dexel 演示刀路为空"), false);
            return;
        }
        TriDexelModel model = makeSolidStock(cfg.spec, dexelStep);
        m_stockBoundsWorker = triDexelModelAabb(model);
        ChunkManager chunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, kChunkSize, 1},
                            GeometryTolerance{});
        const Aabb stockAabb = triDexelModelAabb(model);
        std::map<ChunkCoord, ChunkMesh> visible = buildStockChunkMeshes(
            makeBoxStockMesh(stockAabb), Vec3{0.0, 0.0, 0.0}, kChunkSize);

        std::vector<ToolMesh> tools;
        std::vector<std::shared_ptr<const TriMesh>> toolPtrs;
        tools.reserve(cfg.ops.size());
        toolPtrs.reserve(cfg.ops.size());
        for (const DemoOperation& op : cfg.ops) {
            tools.push_back(revolveProfileWithTolerance(op.profile, 0.005));
            toolPtrs.push_back(
                std::make_shared<const TriMesh>(buildToolDisplayMesh(tools.back().mesh)));
        }

        if (!finalOnly) {
            postSimulationFrame(generation, buildPageBatch(visible, true),
                                cfg.ops.front().poses.front(), toolPtrs.front());
            if (cfg.sweptMesh)
                postSweptVolume(generation, cfg.sweptMesh, cfg.sweptSteps);
            postTimelineBegin(generation, m_stockBoundsWorker, makeScrubBaseline(visible),
                              makeScrubFrame(cfg.ops.front().poses.front(),
                                             toolPtrs.front()));
        }
        postProgress(generation, 0, cfg.totalSteps);

        MotionSegmentOptions opts;
        opts.interpolation.maxLinearStep = cfg.maxLinearStep;
        opts.interpolation.maxAngularStep = cfg.maxAngularStep;
        opts.useGpu = true;
        opts.sweptVolume.chordTolerance =
            std::clamp(dexelStep / 50.0, 0.002, 0.008);

        TaskPool pool(workerBudget(), 64);
        SegmentRebuildPipeline rebuild(
            pool,
            [&chunks](const ChunkSnapshot& snap) { return chunks.rebuild(snap); },
            std::max<std::size_t>(2, workerBudget()));
        MotionSegmentProcessor proc(GeometryTolerance{}, opts, &pool);

        int completed = 0;
        std::uint64_t segmentId = 0;
        for (std::size_t opIndex = 0; opIndex < cfg.ops.size(); ++opIndex) {
            const DemoOperation& op = cfg.ops[opIndex];
            const ToolMesh& tool = tools[opIndex];
            const auto& toolPtr = toolPtrs[opIndex];
            if (!finalOnly && opIndex > 0) {
                postSimulationFrame(generation, buildPageBatch(visible, false),
                                    op.poses.front(), toolPtr);
            }
            QString label = cfg.statusLabel;
            if (opIndex < cfg.opNames.size() && !cfg.opNames[opIndex].isEmpty())
                label += QStringLiteral("·") + cfg.opNames[opIndex];

            std::size_t i = 0;
            while (i + 1 < op.poses.size()) {
                if (m_cancel.load()) {
                    postFinished(generation, true,
                                 QStringLiteral("已暂停：%1/%2 段")
                                     .arg(completed)
                                     .arg(cfg.totalSteps),
                                 true);
                    return;
                }
                const std::size_t frameFirst = i;
                while (i + 1 < op.poses.size() && !m_cancel.load()) {
                    if (i > frameFirst) break;
                    const MotionSegmentResult r =
                        proc.process(model, op.profile, tool, op.poses[i],
                                     op.poses[i + 1], ++segmentId, &chunks);
                    if (r.status != MotionSegmentStatus::Applied) {
                        postFinished(generation, false,
                                     QStringLiteral("第 %1 段失败：%2")
                                         .arg(i + 1)
                                         .arg(QString::fromStdString(r.message)),
                                     false);
                        return;
                    }
                    ++i;
                    ++completed;
                }
                if (i == frameFirst) {
                    postFinished(generation, true,
                                 QStringLiteral("已暂停：%1/%2 段")
                                     .arg(completed)
                                     .arg(cfg.totalSteps),
                                 true);
                    return;
                }
                postStatus(generation, QStringLiteral("%1：第 %2/%3 段…")
                                           .arg(label)
                                           .arg(completed)
                                           .arg(cfg.totalSteps));
                if (!finalOnly) {
                    std::vector<ScrubChangedChunk> changed =
                        settleAnimationFrame(rebuild, model, chunks, visible);
                    postSimulationFrame(generation, buildPageBatch(visible, false),
                                        op.poses[i]);
                    postTimelineStep(
                        generation, completed,
                        std::make_shared<std::vector<ScrubChangedChunk>>(
                            std::move(changed)),
                        op.poses[i], toolPtr);
                }
                postProgress(generation, completed, cfg.totalSteps);
                if (m_cancel.load()) {
                    postFinished(generation, true,
                                 QStringLiteral("已暂停：%1/%2 段")
                                     .arg(completed)
                                     .arg(cfg.totalSteps),
                                 true);
                    return;
                }
            }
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
            const DemoOperation& lastOp = cfg.ops.back();
            postSimulationFrame(generation, buildPageBatch(visible, true),
                                lastOp.poses.back(), toolPtrs.back());
            if (cfg.sweptMesh)
                postSweptVolume(generation, cfg.sweptMesh, cfg.sweptSteps);
        }
        postChunkSimplify(
            generation,
            std::make_shared<const std::map<ChunkCoord, ChunkMesh>>(
                std::move(visible)),
            makeChunkParamsForModel(effectiveSamplingStepMm(model),
                                    triDexelModelAabb(model), false));
        postFinished(generation, true,
                     QStringLiteral("%1完成：%2 段，最终版本 v%3")
                         .arg(cfg.finishLabel)
                         .arg(completed)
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
                                          bool finalOnly,
                                          SimulationModelKind modelKind)
{
    try {
        postStatus(generation, QStringLiteral("准备毛坯（%1 %2 mm）…")
                                   .arg(modelKind == SimulationModelKind::TriDexel
                                            ? QStringLiteral("Tri-Dexel")
                                            : QStringLiteral("Z-MAP"))
                                   .arg(dexelStep));

        ThreeAxisTwoLineDemo demo =
            buildThreeAxisTwoLineDemo(dexelStep, kThreeAxisSegmentsPerLine);
        ZMapModel& model = demo.stock;
        // 分页显示用原始毛坯包围盒区分毛坯面/切削面(必须来自仿真真值)。
        m_stockBoundsWorker = model.bounds();

        ChunkManager chunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, kChunkSize, 1},
                            GeometryTolerance{});
        const Aabb stockAabb = model.bounds();
        std::map<ChunkCoord, ChunkMesh> visible =
            buildStockTileMeshes(makeBoxStockMesh(stockAabb), stockAabb, kChunkSize);

        const ToolMesh flatTool = revolveProfileWithTolerance(demo.flatOp.profile, 0.005);
        const ToolMesh ballTool = revolveProfileWithTolerance(demo.ballOp.profile, 0.005);
        const auto flatToolPtr =
            std::make_shared<const TriMesh>(buildToolDisplayMesh(flatTool.mesh));
        const auto ballToolPtr =
            std::make_shared<const TriMesh>(buildToolDisplayMesh(ballTool.mesh));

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

        if (modelKind == SimulationModelKind::TriDexel) {
            TriDexelDemoConfig cfg;
            cfg.spec = demo.spec;
            cfg.ops = {demo.flatOp, demo.ballOp};
            cfg.opNames = {QStringLiteral("平底刀"), QStringLiteral("球头刀")};
            cfg.totalSteps = kThreeAxisSegments;
            cfg.statusLabel = QStringLiteral("3 轴双刀");
            cfg.finishLabel = QStringLiteral("3 轴双刀仿真");
            cfg.maxLinearStep = 1.0;
            cfg.maxAngularStep = 0.05;
            cfg.sweptMesh = swept;
            cfg.sweptSteps = sweptSteps;
            runWorkerTriDexelDemo(generation, dexelStep, finalOnly, cfg);
            return;
        }

        if (!finalOnly) {
            postSimulationFrame(generation, buildPageBatch(visible, true),
                                demo.flatOp.poses.front(), flatToolPtr);
            postSweptVolume(generation, swept, sweptSteps);
            postTimelineBegin(generation, m_stockBoundsWorker, makeScrubBaseline(visible),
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
        ZMapSweepProcessor proc(&pool);

        int completed = 0;
        std::uint64_t segmentId = 0;

        auto runOperation = [&](const DemoOperation& op, const ToolMesh& tool,
                                const std::shared_ptr<const TriMesh>& toolPtr,
                                const QString& name, bool switchTool) -> bool {
            if (!finalOnly && switchTool) {
                // 换刀:模板网格与首个位姿一起切换,避免球头刀停在上一把刀的位置。
                postSimulationFrame(generation, buildPageBatch(visible, false),
                                    op.poses.front(), toolPtr);
            }
            std::size_t i = 0;
            while (i + 1 < op.poses.size()) {
                if (m_cancel.load()) {
                    postFinished(generation, true,
                                 QStringLiteral("已暂停：%1/%2 段")
                                     .arg(completed)
                                     .arg(kThreeAxisSegments),
                                 true);
                    return false;
                }
                const std::size_t frameFirst = i;
                while (i + 1 < op.poses.size() && !m_cancel.load()) {
                    if (i > frameFirst) break;
                    const ZMapSweepResult r =
                        proc.process(model, op.profile, op.poses[i], op.poses[i + 1],
                                     ++segmentId, &chunks);
                    if (r.status != ZMapSweepStatus::Applied) {
                        postFinished(generation, false,
                                     QStringLiteral("%1 第 %2 段失败：%3")
                                         .arg(name)
                                         .arg(i + 1)
                                         .arg(QString::fromStdString(r.message)),
                                     false);
                        return false;
                    }
                    ++i;
                    ++completed;
                }
                if (i == frameFirst) {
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
                               .arg(completed)
                               .arg(kThreeAxisSegments));
                if (!finalOnly) {
                    std::vector<ScrubChangedChunk> changed =
                        settleAnimationFrame(rebuild, model, chunks, visible);
                    postSimulationFrame(generation, buildPageBatch(visible, false),
                                        op.poses[i]);
                    postTimelineStep(
                        generation, completed,
                        std::make_shared<std::vector<ScrubChangedChunk>>(std::move(changed)),
                        op.poses[i], toolPtr);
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
            postSimulationFrame(generation, buildPageBatch(visible, true),
                                demo.ballOp.poses.back(), ballToolPtr);
            postSweptVolume(generation, swept, sweptSteps);
        }

        postChunkSimplify(
            generation,
            std::make_shared<const std::map<ChunkCoord, ChunkMesh>>(
                std::move(visible)),
            makeChunkParamsForModel(effectiveSamplingStepMm(model), model.bounds(),
                                    true));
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
                                             bool finalOnly, SimulationModelKind modelKind)
{
    try {
        postStatus(generation,
                   QStringLiteral("准备毛坯（%1 %2 mm）…")
                       .arg(modelKind == SimulationModelKind::TriDexel
                                ? QStringLiteral("Tri-Dexel")
                                : QStringLiteral("Z-MAP"))
                       .arg(dexelStep));

        BallHoleDemo demo =
            buildBallHoleDemo(dexelStep, kBallHoleSegments);
        ZMapModel& model = demo.stock;
        // 分页显示用原始毛坯包围盒区分毛坯面/切削面(必须来自仿真真值)。
        m_stockBoundsWorker = model.bounds();

        ChunkManager chunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, kChunkSize, 1},
                            GeometryTolerance{});
        const Aabb stockAabb = model.bounds();
        std::map<ChunkCoord, ChunkMesh> visible =
            buildStockTileMeshes(makeBoxStockMesh(stockAabb), stockAabb, kChunkSize);

        const ToolMesh tool =
            revolveProfileWithTolerance(demo.op.profile, 0.005);
        const auto toolPtr =
            std::make_shared<const TriMesh>(buildToolDisplayMesh(tool.mesh));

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

        if (modelKind == SimulationModelKind::TriDexel) {
            TriDexelDemoConfig cfg;
            cfg.spec = demo.spec;
            cfg.ops = {demo.op};
            cfg.opNames = {QString()};
            cfg.totalSteps = kBallHoleSegments;
            cfg.statusLabel = QStringLiteral("球头刀竖直下刀");
            cfg.finishLabel = QStringLiteral("球头刀竖直下刀");
            cfg.maxLinearStep = 0.5;
            cfg.maxAngularStep = 0.05;
            cfg.sweptMesh = swept;
            cfg.sweptSteps = sweptSteps;
            runWorkerTriDexelDemo(generation, dexelStep, finalOnly, cfg);
            return;
        }

        if (!finalOnly) {
            postSimulationFrame(generation, buildPageBatch(visible, true),
                                demo.op.poses.front(), toolPtr);
            postSweptVolume(generation, swept, sweptSteps);
            postTimelineBegin(generation, m_stockBoundsWorker, makeScrubBaseline(visible),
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
        ZMapSweepProcessor proc(&pool);

        int completed = 0;
        std::uint64_t segmentId = 0;
        std::size_t i = 0;
        while (i + 1 < demo.op.poses.size()) {
            if (m_cancel.load()) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：%1/%2 段")
                                 .arg(completed)
                                 .arg(kBallHoleSegments),
                             true);
                return;
            }
            const std::size_t frameFirst = i;
            while (i + 1 < demo.op.poses.size() && !m_cancel.load()) {
                if (i > frameFirst) break;
                const ZMapSweepResult r =
                    proc.process(model, demo.op.profile, demo.op.poses[i],
                                 demo.op.poses[i + 1], ++segmentId, &chunks);
                if (r.status != ZMapSweepStatus::Applied) {
                    postFinished(generation, false,
                                 QStringLiteral("第 %1 段失败：%2")
                                     .arg(i + 1)
                                     .arg(QString::fromStdString(r.message)),
                                 false);
                    return;
                }
                ++i;
                ++completed;
            }
            if (i == frameFirst) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：%1/%2 段")
                                 .arg(completed)
                                 .arg(kBallHoleSegments),
                             true);
                return;
            }
            postStatus(generation,
                       QStringLiteral("球头刀竖直下刀：第 %1/%2 段…")
                           .arg(completed)
                           .arg(kBallHoleSegments));
            if (!finalOnly) {
                std::vector<ScrubChangedChunk> changed =
                    settleAnimationFrame(rebuild, model, chunks, visible);
                postSimulationFrame(generation, buildPageBatch(visible, false),
                                    demo.op.poses[i]);
                postTimelineStep(
                    generation, completed,
                    std::make_shared<std::vector<ScrubChangedChunk>>(std::move(changed)),
                    demo.op.poses[i], toolPtr);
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
            postSimulationFrame(generation, buildPageBatch(visible, true),
                                demo.op.poses.back(), toolPtr);
            postSweptVolume(generation, swept, sweptSteps);
        }

        postChunkSimplify(
            generation,
            std::make_shared<const std::map<ChunkCoord, ChunkMesh>>(
                std::move(visible)),
            makeChunkParamsForModel(effectiveSamplingStepMm(model), model.bounds(),
                                    true));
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
                                               bool finalOnly, SimulationModelKind modelKind)
{
    try {
        postStatus(generation,
                   QStringLiteral("准备毛坯（%1 %2 mm）…")
                       .arg(modelKind == SimulationModelKind::TriDexel
                                ? QStringLiteral("Tri-Dexel")
                                : QStringLiteral("Z-MAP"))
                       .arg(dexelStep));

        FlatCircleDemo demo = buildFlatCircleDemo(dexelStep, kFlatCircleSegmentsPerLayer);
        ZMapModel& model = demo.stock;
        // 分页显示用原始毛坯包围盒区分毛坯面/切削面(必须来自仿真真值)。
        m_stockBoundsWorker = model.bounds();

        ChunkManager chunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, kChunkSize, 1},
                            GeometryTolerance{});
        const Aabb stockAabb = model.bounds();
        std::map<ChunkCoord, ChunkMesh> visible =
            buildStockTileMeshes(makeBoxStockMesh(stockAabb), stockAabb, kChunkSize);

        const ToolMesh tool = revolveProfileWithTolerance(demo.op.profile, 0.005);
        const auto toolPtr =
            std::make_shared<const TriMesh>(buildToolDisplayMesh(tool.mesh));

        // 连续扫掠体：两层整圆分别生成连续包络再合并（层间竖直下刀体积已被第二层圆柱覆盖）。
        TriMesh sweptMesh;
        {
            SweptVolumeConfig cfg;
            cfg.ringsPerSegment = 8;
            cfg.angularSubdiv = 48;
            cfg.chordTolerance = std::clamp(dexelStep / 50.0, 0.002, 0.008);
            SweptVolumeBuilder builder(cfg);
            const int n = demo.segmentsPerLayer;
            const std::vector<ToolPose> layer1(demo.op.poses.begin(),
                                               demo.op.poses.begin() + n + 1);
            const std::vector<ToolPose> layer2(demo.op.poses.begin() + n + 1,
                                               demo.op.poses.end());
            for (const std::vector<ToolPose>* layer : {&layer1, &layer2}) {
                const SweptVolumeMesh swept = builder.build(demo.op.profile, *layer);
                if (!swept.fallbackRecommended && !swept.mesh.triangles.empty())
                    appendMesh(sweptMesh, swept.mesh);
                else
                    appendSweptEnvelope(sweptMesh, tool.mesh, *layer);
            }
        }
        const auto swept = std::make_shared<const TriMesh>(std::move(sweptMesh));
        const auto sweptSteps = std::make_shared<const std::vector<std::uint32_t>>(
            sweptTriangleSteps(*swept, demo.op.poses, 0));

        if (modelKind == SimulationModelKind::TriDexel) {
            TriDexelDemoConfig cfg;
            cfg.spec = demo.spec;
            cfg.ops = {demo.op};
            cfg.opNames = {QString()};
            cfg.totalSteps = kFlatCircleSegments;
            cfg.statusLabel = QStringLiteral("三轴铣圆");
            cfg.finishLabel = QStringLiteral("三轴铣圆");
            cfg.maxLinearStep = 0.5;
            cfg.maxAngularStep = 0.05;
            cfg.sweptMesh = swept;
            cfg.sweptSteps = sweptSteps;
            runWorkerTriDexelDemo(generation, dexelStep, finalOnly, cfg);
            return;
        }

        if (!finalOnly) {
            postSimulationFrame(generation, buildPageBatch(visible, true),
                                demo.op.poses.front(), toolPtr);
            postSweptVolume(generation, swept, sweptSteps);
            postTimelineBegin(generation, m_stockBoundsWorker, makeScrubBaseline(visible),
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
        ZMapSweepProcessor proc(&pool);

        int completed = 0;
        std::uint64_t segmentId = 0;
        std::size_t i = 0;
        while (i + 1 < demo.op.poses.size()) {
            if (m_cancel.load()) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：%1/%2 段")
                                 .arg(completed)
                                 .arg(kFlatCircleSegments),
                             true);
                return;
            }
            const std::size_t frameFirst = i;
            while (i + 1 < demo.op.poses.size() && !m_cancel.load()) {
                if (i > frameFirst) break;
                const ZMapSweepResult r =
                    proc.process(model, demo.op.profile, demo.op.poses[i],
                                 demo.op.poses[i + 1], ++segmentId, &chunks);
                if (r.status != ZMapSweepStatus::Applied) {
                    postFinished(generation, false,
                                 QStringLiteral("第 %1 段失败：%2")
                                     .arg(i + 1)
                                     .arg(QString::fromStdString(r.message)),
                                 false);
                    return;
                }
                ++i;
                ++completed;
            }
            if (i == frameFirst) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：%1/%2 段")
                                 .arg(completed)
                                 .arg(kFlatCircleSegments),
                             true);
                return;
            }
            postStatus(generation,
                       QStringLiteral("三轴铣圆：第 %1/%2 段…")
                           .arg(completed)
                           .arg(kFlatCircleSegments));
            if (!finalOnly) {
                std::vector<ScrubChangedChunk> changed =
                    settleAnimationFrame(rebuild, model, chunks, visible);
                postSimulationFrame(generation, buildPageBatch(visible, false),
                                    demo.op.poses[i]);
                postTimelineStep(
                    generation, completed,
                    std::make_shared<std::vector<ScrubChangedChunk>>(std::move(changed)),
                    demo.op.poses[i], toolPtr);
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
            postSimulationFrame(generation, buildPageBatch(visible, true),
                                demo.op.poses.back(), toolPtr);
            postSweptVolume(generation, swept, sweptSteps);
        }

        postChunkSimplify(
            generation,
            std::make_shared<const std::map<ChunkCoord, ChunkMesh>>(
                std::move(visible)),
            makeChunkParamsForModel(effectiveSamplingStepMm(model), model.bounds(),
                                    true));
        postFinished(generation, true,
                     QStringLiteral("三轴铣圆完成：Φ6 平底刀，圆心 (50,30)、半径 15、"
                                    "两层分层铣削（z=18 与 z=16，总切深 4 mm），"
                                    "%1 段，最终版本 v%2")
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
                                               bool finalOnly, SimulationModelKind modelKind)
{
    try {
        postStatus(generation,
                   QStringLiteral("准备毛坯（%1 %2 mm）…")
                       .arg(modelKind == SimulationModelKind::TriDexel
                                ? QStringLiteral("Tri-Dexel")
                                : QStringLiteral("Z-MAP"))
                       .arg(dexelStep));

        SquareRingDemo demo = buildSquareRingDemo(dexelStep, kSquareRingSegmentsPerSide);
        ZMapModel& model = demo.stock;
        // 分页显示用原始毛坯包围盒区分毛坯面/切削面(必须来自仿真真值)。
        m_stockBoundsWorker = model.bounds();

        ChunkManager chunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, kChunkSize, 1},
                            GeometryTolerance{});
        const Aabb stockAabb = model.bounds();
        std::map<ChunkCoord, ChunkMesh> visible =
            buildStockTileMeshes(makeBoxStockMesh(stockAabb), stockAabb, kChunkSize);

        const ToolMesh tool = revolveProfileWithTolerance(demo.op.profile, 0.005);
        const auto toolPtr =
            std::make_shared<const TriMesh>(buildToolDisplayMesh(tool.mesh));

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

        if (modelKind == SimulationModelKind::TriDexel) {
            TriDexelDemoConfig cfg;
            cfg.spec = demo.spec;
            cfg.ops = {demo.op};
            cfg.opNames = {QString()};
            cfg.totalSteps = kSquareRingSegments;
            cfg.statusLabel = QStringLiteral("三轴铣方");
            cfg.finishLabel = QStringLiteral("三轴铣方");
            cfg.maxLinearStep = 0.5;
            cfg.maxAngularStep = 0.05;
            cfg.sweptMesh = swept;
            cfg.sweptSteps = sweptSteps;
            runWorkerTriDexelDemo(generation, dexelStep, finalOnly, cfg);
            return;
        }

        if (!finalOnly) {
            postSimulationFrame(generation, buildPageBatch(visible, true),
                                demo.op.poses.front(), toolPtr);
            postSweptVolume(generation, swept, sweptSteps);
            postTimelineBegin(generation, m_stockBoundsWorker, makeScrubBaseline(visible),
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
        ZMapSweepProcessor proc(&pool);

        int completed = 0;
        std::uint64_t segmentId = 0;
        std::size_t i = 0;
        while (i + 1 < demo.op.poses.size()) {
            if (m_cancel.load()) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：%1/%2 段")
                                 .arg(completed)
                                 .arg(kSquareRingSegments),
                             true);
                return;
            }
            const std::size_t frameFirst = i;
            while (i + 1 < demo.op.poses.size() && !m_cancel.load()) {
                if (i > frameFirst) break;
                const ZMapSweepResult r =
                    proc.process(model, demo.op.profile, demo.op.poses[i],
                                 demo.op.poses[i + 1], ++segmentId, &chunks);
                if (r.status != ZMapSweepStatus::Applied) {
                    postFinished(generation, false,
                                 QStringLiteral("第 %1 段失败：%2")
                                     .arg(i + 1)
                                     .arg(QString::fromStdString(r.message)),
                                 false);
                    return;
                }
                ++i;
                ++completed;
            }
            if (i == frameFirst) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：%1/%2 段")
                                 .arg(completed)
                                 .arg(kSquareRingSegments),
                             true);
                return;
            }
            postStatus(generation,
                       QStringLiteral("三轴铣方：第 %1/%2 段…")
                           .arg(completed)
                           .arg(kSquareRingSegments));
            if (!finalOnly) {
                std::vector<ScrubChangedChunk> changed =
                    settleAnimationFrame(rebuild, model, chunks, visible);
                postSimulationFrame(generation, buildPageBatch(visible, false),
                                    demo.op.poses[i]);
                postTimelineStep(
                    generation, completed,
                    std::make_shared<std::vector<ScrubChangedChunk>>(std::move(changed)),
                    demo.op.poses[i], toolPtr);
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
            postSimulationFrame(generation, buildPageBatch(visible, true),
                                demo.op.poses.back(), toolPtr);
            postSweptVolume(generation, swept, sweptSteps);
        }

        postChunkSimplify(
            generation,
            std::make_shared<const std::map<ChunkCoord, ChunkMesh>>(
                std::move(visible)),
            makeChunkParamsForModel(effectiveSamplingStepMm(model), model.bounds(),
                                    true));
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

void SimulationController::runWorkerSLine(std::uint64_t generation, double dexelStep,
                                          bool finalOnly, SimulationModelKind modelKind)
{
    try {
        postStatus(generation,
                   QStringLiteral("准备毛坯（%1 %2 mm）…")
                       .arg(modelKind == SimulationModelKind::TriDexel
                                ? QStringLiteral("Tri-Dexel")
                                : QStringLiteral("Z-MAP"))
                       .arg(dexelStep));

        SLineDemo demo = buildSLineDemo(dexelStep, kSLineSegmentsPerArc);
        ZMapModel& model = demo.stock;
        // 分页显示用原始毛坯包围盒区分毛坯面/切削面(必须来自仿真真值)。
        m_stockBoundsWorker = model.bounds();

        ChunkManager chunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, kChunkSize, 1},
                            GeometryTolerance{});
        const Aabb stockAabb = model.bounds();
        std::map<ChunkCoord, ChunkMesh> visible =
            buildStockTileMeshes(makeBoxStockMesh(stockAabb), stockAabb, kChunkSize);

        const ToolMesh tool = revolveProfileWithTolerance(demo.op.profile, 0.005);
        const auto toolPtr =
            std::make_shared<const TriMesh>(buildToolDisplayMesh(tool.mesh));

        // 连续 S 曲线：整条路径构建连续扫掠包络；失败时回退离散包络。
        TriMesh sweptMesh;
        {
            SweptVolumeConfig cfg;
            cfg.ringsPerSegment = 8;
            cfg.angularSubdiv = 48;
            cfg.chordTolerance = std::clamp(dexelStep / 50.0, 0.002, 0.008);
            SweptVolumeBuilder builder(cfg);
            const SweptVolumeMesh sv = builder.build(demo.op.profile, demo.op.poses);
            if (!sv.fallbackRecommended && !sv.mesh.triangles.empty())
                sweptMesh = sv.mesh;
            else
                appendSweptEnvelope(sweptMesh, tool.mesh, demo.op.poses);
        }
        const auto swept = std::make_shared<const TriMesh>(std::move(sweptMesh));
        const auto sweptSteps = std::make_shared<const std::vector<std::uint32_t>>(
            sweptTriangleSteps(*swept, demo.op.poses, 0));

        if (modelKind == SimulationModelKind::TriDexel) {
            TriDexelDemoConfig cfg;
            cfg.spec = demo.spec;
            cfg.ops = {demo.op};
            cfg.opNames = {QString()};
            cfg.totalSteps = kSLineSegments;
            cfg.statusLabel = QStringLiteral("三轴铣S线");
            cfg.finishLabel = QStringLiteral("三轴铣S线");
            cfg.maxLinearStep = 0.5;
            cfg.maxAngularStep = 0.05;
            cfg.sweptMesh = swept;
            cfg.sweptSteps = sweptSteps;
            runWorkerTriDexelDemo(generation, dexelStep, finalOnly, cfg);
            return;
        }

        if (!finalOnly) {
            postSimulationFrame(generation, buildPageBatch(visible, true),
                                demo.op.poses.front(), toolPtr);
            postSweptVolume(generation, swept, sweptSteps);
            postTimelineBegin(generation, m_stockBoundsWorker, makeScrubBaseline(visible),
                              makeScrubFrame(demo.op.poses.front(), toolPtr));
        }
        postProgress(generation, 0, kSLineSegments);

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
        ZMapSweepProcessor proc(&pool);

        int completed = 0;
        std::uint64_t segmentId = 0;
        std::size_t i = 0;
        while (i + 1 < demo.op.poses.size()) {
            if (m_cancel.load()) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：%1/%2 段")
                                 .arg(completed)
                                 .arg(kSLineSegments),
                             true);
                return;
            }
            const std::size_t frameFirst = i;
            while (i + 1 < demo.op.poses.size() && !m_cancel.load()) {
                if (i > frameFirst) break;
                const ZMapSweepResult r =
                    proc.process(model, demo.op.profile, demo.op.poses[i],
                                 demo.op.poses[i + 1], ++segmentId, &chunks);
                if (r.status != ZMapSweepStatus::Applied) {
                    postFinished(generation, false,
                                 QStringLiteral("第 %1 段失败：%2")
                                     .arg(i + 1)
                                     .arg(QString::fromStdString(r.message)),
                                 false);
                    return;
                }
                ++i;
                ++completed;
            }
            if (i == frameFirst) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：%1/%2 段")
                                 .arg(completed)
                                 .arg(kSLineSegments),
                             true);
                return;
            }
            postStatus(generation,
                       QStringLiteral("三轴铣S线：第 %1/%2 段…")
                           .arg(completed)
                           .arg(kSLineSegments));
            if (!finalOnly) {
                std::vector<ScrubChangedChunk> changed =
                    settleAnimationFrame(rebuild, model, chunks, visible);
                postSimulationFrame(generation, buildPageBatch(visible, false),
                                    demo.op.poses[i]);
                postTimelineStep(
                    generation, completed,
                    std::make_shared<std::vector<ScrubChangedChunk>>(std::move(changed)),
                    demo.op.poses[i], toolPtr);
            }
            postProgress(generation, completed, kSLineSegments);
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
            postSimulationFrame(generation, buildPageBatch(visible, true),
                                demo.op.poses.back(), toolPtr);
            postSweptVolume(generation, swept, sweptSteps);
        }

        postChunkSimplify(
            generation,
            std::make_shared<const std::map<ChunkCoord, ChunkMesh>>(
                std::move(visible)),
            makeChunkParamsForModel(effectiveSamplingStepMm(model), model.bounds(),
                                    true));
        postFinished(generation, true,
                     QStringLiteral("三轴铣S线完成：Φ6 平底刀，S 形曲线（两段 R12 半圆弧）、"
                                    "切深 2 mm，%1 段，最终版本 v%2")
                         .arg(kSLineSegments)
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
                                                 bool finalOnly, SimulationModelKind modelKind)
{
    try {
        postStatus(generation,
                   QStringLiteral("准备毛坯（%1 %2 mm）…")
                       .arg(modelKind == SimulationModelKind::TriDexel
                                ? QStringLiteral("Tri-Dexel")
                                : QStringLiteral("Z-MAP"))
                       .arg(dexelStep));

        TriangleRingDemo demo = buildTriangleRingDemo(dexelStep, kTriangleRingSegmentsPerSide);
        ZMapModel& model = demo.stock;
        // 分页显示用原始毛坯包围盒区分毛坯面/切削面(必须来自仿真真值)。
        m_stockBoundsWorker = model.bounds();

        ChunkManager chunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, kChunkSize, 1},
                            GeometryTolerance{});
        const Aabb stockAabb = model.bounds();
        std::map<ChunkCoord, ChunkMesh> visible =
            buildStockTileMeshes(makeBoxStockMesh(stockAabb), stockAabb, kChunkSize);

        const ToolMesh tool = revolveProfileWithTolerance(demo.op.profile, 0.005);
        const auto toolPtr =
            std::make_shared<const TriMesh>(buildToolDisplayMesh(tool.mesh));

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

        if (modelKind == SimulationModelKind::TriDexel) {
            TriDexelDemoConfig cfg;
            cfg.spec = demo.spec;
            cfg.ops = {demo.op};
            cfg.opNames = {QString()};
            cfg.totalSteps = kTriangleRingSegments;
            cfg.statusLabel = QStringLiteral("三轴铣三角");
            cfg.finishLabel = QStringLiteral("三轴铣三角");
            cfg.maxLinearStep = 0.5;
            cfg.maxAngularStep = 0.05;
            cfg.sweptMesh = swept;
            cfg.sweptSteps = sweptSteps;
            runWorkerTriDexelDemo(generation, dexelStep, finalOnly, cfg);
            return;
        }

        if (!finalOnly) {
            postSimulationFrame(generation, buildPageBatch(visible, true),
                                demo.op.poses.front(), toolPtr);
            postSweptVolume(generation, swept, sweptSteps);
            postTimelineBegin(generation, m_stockBoundsWorker, makeScrubBaseline(visible),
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
        ZMapSweepProcessor proc(&pool);

        int completed = 0;
        std::uint64_t segmentId = 0;
        std::size_t i = 0;
        while (i + 1 < demo.op.poses.size()) {
            if (m_cancel.load()) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：%1/%2 段")
                                 .arg(completed)
                                 .arg(kTriangleRingSegments),
                             true);
                return;
            }
            const std::size_t frameFirst = i;
            while (i + 1 < demo.op.poses.size() && !m_cancel.load()) {
                if (i > frameFirst) break;
                const ZMapSweepResult r =
                    proc.process(model, demo.op.profile, demo.op.poses[i],
                                 demo.op.poses[i + 1], ++segmentId, &chunks);
                if (r.status != ZMapSweepStatus::Applied) {
                    postFinished(generation, false,
                                 QStringLiteral("第 %1 段失败：%2")
                                     .arg(i + 1)
                                     .arg(QString::fromStdString(r.message)),
                                 false);
                    return;
                }
                ++i;
                ++completed;
            }
            if (i == frameFirst) {
                postFinished(generation, true,
                             QStringLiteral("已暂停：%1/%2 段")
                                 .arg(completed)
                                 .arg(kTriangleRingSegments),
                             true);
                return;
            }
            postStatus(generation,
                       QStringLiteral("三轴铣三角：第 %1/%2 段…")
                           .arg(completed)
                           .arg(kTriangleRingSegments));
            if (!finalOnly) {
                std::vector<ScrubChangedChunk> changed =
                    settleAnimationFrame(rebuild, model, chunks, visible);
                postSimulationFrame(generation, buildPageBatch(visible, false),
                                    demo.op.poses[i]);
                postTimelineStep(
                    generation, completed,
                    std::make_shared<std::vector<ScrubChangedChunk>>(std::move(changed)),
                    demo.op.poses[i], toolPtr);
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
            postSimulationFrame(generation, buildPageBatch(visible, true),
                                demo.op.poses.back(), toolPtr);
            postSweptVolume(generation, swept, sweptSteps);
        }

        postChunkSimplify(
            generation,
            std::make_shared<const std::map<ChunkCoord, ChunkMesh>>(
                std::move(visible)),
            makeChunkParamsForModel(effectiveSamplingStepMm(model), model.bounds(),
                                    true));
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

void SimulationController::runWorkerCombined(std::uint64_t generation, double dexelStep,
                                             bool finalOnly,
                                             SimulationModelKind modelKind)
{
    try {
        postStatus(generation,
                   QStringLiteral("准备毛坯（%1 %2 mm）…")
                       .arg(modelKind == SimulationModelKind::TriDexel
                                ? QStringLiteral("Tri-Dexel")
                                : QStringLiteral("Z-MAP"))
                       .arg(dexelStep));

        ThreeAxisCombinedDemo demo = buildThreeAxisCombinedDemo(dexelStep);
        std::vector<DemoOperation> ops = {
            demo.circleOp, demo.squareOp, demo.triangleOp,
            demo.flatLineOp, demo.ballLineOp, demo.ballHoleOp};
        const std::vector<QString> names = {
            QStringLiteral("铣圆"), QStringLiteral("铣方"), QStringLiteral("铣三角"),
            QStringLiteral("平底刀直线"), QStringLiteral("球头刀直线"),
            QStringLiteral("球头下刀")};

        ZMapModel& model = demo.stock;
        m_stockBoundsWorker = model.bounds();

        ChunkManager chunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, kChunkSize, 1},
                            GeometryTolerance{});
        const Aabb stockAabb = model.bounds();
        std::map<ChunkCoord, ChunkMesh> visible =
            buildStockTileMeshes(makeBoxStockMesh(stockAabb), stockAabb, kChunkSize);

        const ToolMesh flatTool =
            revolveProfileWithTolerance(demo.circleOp.profile, 0.005);
        const ToolMesh ballTool =
            revolveProfileWithTolerance(demo.ballLineOp.profile, 0.005);
        const auto flatToolPtr =
            std::make_shared<const TriMesh>(buildToolDisplayMesh(flatTool.mesh));
        const auto ballToolPtr =
            std::make_shared<const TriMesh>(buildToolDisplayMesh(ballTool.mesh));
        std::vector<std::shared_ptr<const TriMesh>> toolPtrs;
        toolPtrs.reserve(ops.size());
        for (const DemoOperation& op : ops) {
            toolPtrs.push_back(op.tool == DemoOperation::ToolKind::FlatEndMill
                                   ? flatToolPtr
                                   : ballToolPtr);
        }

        // 连续扫掠体：圆按层、方/三角按边拆分，避免闭合转角回退离散。
        TriMesh sweptMesh;
        std::vector<std::uint32_t> sweptStepTags;
        {
            SweptVolumeConfig cfg;
            cfg.ringsPerSegment = 8;
            cfg.angularSubdiv = 48;
            cfg.chordTolerance = std::clamp(dexelStep / 50.0, 0.002, 0.008);
            SweptVolumeBuilder builder(cfg);
            std::uint32_t stepBase = 0;
            for (std::size_t opIndex = 0; opIndex < ops.size(); ++opIndex) {
                const DemoOperation& op = ops[opIndex];
                const ToolMesh& tool =
                    op.tool == DemoOperation::ToolKind::FlatEndMill ? flatTool : ballTool;
                TriMesh opMesh;
                auto addPiece = [&](const std::vector<ToolPose>& piece) {
                    TriMesh pieceMesh;
                    const SweptVolumeMesh sv = builder.build(op.profile, piece);
                    if (!sv.fallbackRecommended && !sv.mesh.triangles.empty())
                        pieceMesh = sv.mesh;
                    else
                        appendSweptEnvelope(pieceMesh, tool.mesh, piece);
                    appendMesh(opMesh, pieceMesh);
                };
                if (opIndex == 0) {
                    const int n = demo.circleSegmentsPerLayer;
                    const std::vector<ToolPose> layer1(op.poses.begin(),
                                                       op.poses.begin() + n + 1);
                    const std::vector<ToolPose> layer2(op.poses.begin() + n + 1,
                                                       op.poses.end());
                    addPiece(layer1);
                    addPiece(layer2);
                } else if (opIndex == 1 || opIndex == 2) {
                    const int sides = opIndex == 1 ? 4 : 3;
                    const int n = opIndex == 1 ? demo.squareSegmentsPerSide
                                               : demo.triangleSegmentsPerSide;
                    for (int k = 0; k < sides; ++k) {
                        const auto begin = op.poses.begin() + k * n;
                        addPiece(std::vector<ToolPose>(begin, begin + n + 1));
                    }
                } else {
                    addPiece(op.poses);
                }
                if (opMesh.triangles.empty())
                    appendSweptEnvelope(opMesh, tool.mesh, op.poses);
                const std::vector<std::uint32_t> steps =
                    sweptTriangleSteps(opMesh, op.poses, stepBase);
                appendMesh(sweptMesh, opMesh);
                sweptStepTags.insert(sweptStepTags.end(), steps.begin(), steps.end());
                stepBase += static_cast<std::uint32_t>(op.poses.size() - 1);
            }
        }
        const auto swept = std::make_shared<const TriMesh>(std::move(sweptMesh));
        const auto sweptSteps = std::make_shared<const std::vector<std::uint32_t>>(
            std::move(sweptStepTags));

        if (modelKind == SimulationModelKind::TriDexel) {
            TriDexelDemoConfig cfg;
            cfg.spec = demo.spec;
            cfg.ops = ops;
            cfg.opNames = names;
            cfg.totalSteps = kCombinedTotalSegments;
            cfg.statusLabel = QStringLiteral("3 轴综合测试");
            cfg.finishLabel = QStringLiteral("3 轴综合测试仿真");
            cfg.maxLinearStep = 0.5;
            cfg.maxAngularStep = 0.05;
            cfg.sweptMesh = swept;
            cfg.sweptSteps = sweptSteps;
            runWorkerTriDexelDemo(generation, dexelStep, finalOnly, cfg);
            return;
        }

        if (!finalOnly) {
            postSimulationFrame(generation, buildPageBatch(visible, true),
                                ops.front().poses.front(), flatToolPtr);
            postSweptVolume(generation, swept, sweptSteps);
            postTimelineBegin(generation, m_stockBoundsWorker, makeScrubBaseline(visible),
                              makeScrubFrame(ops.front().poses.front(), flatToolPtr));
        }
        postProgress(generation, 0, kCombinedTotalSegments);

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
        ZMapSweepProcessor proc(&pool);

        int completed = 0;
        std::uint64_t segmentId = 0;
        for (std::size_t opIndex = 0; opIndex < ops.size(); ++opIndex) {
            const DemoOperation& op = ops[opIndex];
            const auto& toolPtr = toolPtrs[opIndex];
            const QString& name = names[opIndex];
            if (!finalOnly && opIndex > 0) {
                postSimulationFrame(generation, buildPageBatch(visible, false),
                                    op.poses.front(), toolPtr);
            }
            std::size_t i = 0;
            while (i + 1 < op.poses.size()) {
                if (m_cancel.load()) {
                    postFinished(generation, true,
                                 QStringLiteral("已暂停：%1/%2 段")
                                     .arg(completed)
                                     .arg(kCombinedTotalSegments),
                                 true);
                    return;
                }
                const std::size_t frameFirst = i;
                while (i + 1 < op.poses.size() && !m_cancel.load()) {
                    if (i > frameFirst) break;
                    const ZMapSweepResult r =
                        proc.process(model, op.profile, op.poses[i], op.poses[i + 1],
                                     ++segmentId, &chunks);
                    if (r.status != ZMapSweepStatus::Applied) {
                        postFinished(generation, false,
                                     QStringLiteral("%1 第 %2 段失败：%3")
                                         .arg(name)
                                         .arg(i + 1)
                                         .arg(QString::fromStdString(r.message)),
                                     false);
                        return;
                    }
                    ++i;
                    ++completed;
                }
                if (i == frameFirst) {
                    postFinished(generation, true,
                                 QStringLiteral("已暂停：%1/%2 段")
                                     .arg(completed)
                                     .arg(kCombinedTotalSegments),
                                 true);
                    return;
                }
                postStatus(generation,
                           QStringLiteral("3 轴综合测试·%1：第 %2/%3 段…")
                               .arg(name)
                               .arg(completed)
                               .arg(kCombinedTotalSegments));
                if (!finalOnly) {
                    std::vector<ScrubChangedChunk> changed =
                        settleAnimationFrame(rebuild, model, chunks, visible);
                    postSimulationFrame(generation, buildPageBatch(visible, false),
                                        op.poses[i]);
                    postTimelineStep(
                        generation, completed,
                        std::make_shared<std::vector<ScrubChangedChunk>>(
                            std::move(changed)),
                        op.poses[i], toolPtr);
                }
                postProgress(generation, completed, kCombinedTotalSegments);
                if (m_cancel.load()) {
                    postFinished(generation, true,
                                 QStringLiteral("已暂停：%1/%2 段")
                                     .arg(completed)
                                     .arg(kCombinedTotalSegments),
                                 true);
                    return;
                }
            }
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
            postSimulationFrame(generation, buildPageBatch(visible, true),
                                ops.back().poses.back(), toolPtrs.back());
            postSweptVolume(generation, swept, sweptSteps);
        }

        postChunkSimplify(
            generation,
            std::make_shared<const std::map<ChunkCoord, ChunkMesh>>(
                std::move(visible)),
            makeChunkParamsForModel(effectiveSamplingStepMm(model), model.bounds(),
                                    true));
        postFinished(generation, true,
                     QStringLiteral("三轴综合测试完成：同一毛坯上两层圆环/方环/三角环/"
                                    "平底刀直线/球头刀直线/球头下刀 6 工序，%1 段，"
                                    "最终版本 v%2")
                         .arg(kCombinedTotalSegments)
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

// NC 文件仿真:用户在界面上选择 NC 程序与毛坯 STL,刀具参数由对话框传入;
// 不限制 NC 行数。动画模式按仿真内核的批次预览并缓存时间轴供回放；
// 「只看结果」模式过程中不刷新网格，结束时只提交最终结果一次。
void SimulationController::runWorkerNcMilling(std::uint64_t generation,
                                              double dexelStep, double tolerance, bool finalOnly,
                                              SimulationModelKind modelKind)
{
    using namespace camx::sim;
    try {
        if (m_ncFilePath.isEmpty() || m_blankFilePath.isEmpty()) {
            postFinished(generation, false,
                         QStringLiteral("请先选择 NC 程序和毛坯 STL 文件"), false);
            return;
        }

        NcMillingJob job;
        job.collision = collisionInput(generation);
        job.ncPath = m_ncFilePath.toStdString();
        job.blankStlPath = m_blankFilePath.toStdString();
        job.dexelStep = dexelStep;
        job.toolDiameter = m_ncToolDiameter;
        job.toolLength = m_ncToolLength;
        job.toolCornerRadius = m_ncToolCornerRadius;
        job.tools[1] = NcToolSpec{m_ncToolDiameter, m_ncToolLength,
                                  m_ncToolCornerRadius};
        job.tools[2] = NcToolSpec{m_ncTool2Diameter, m_ncTool2Length,
                                  m_ncTool2CornerRadius};
        job.chunkSize = 20.0;
        if (modelKind == SimulationModelKind::TriDexel) job.cutTolerance = tolerance;
        job.arcSagittaTolerance = std::max(0.1, dexelStep * 0.5);
        job.arcMaxAngleDeg = 10.0;
        job.maxNcLines = 0; // 不限制 NC 行数
        job.previewPercentStep = 10.0;
        job.finalOnlyBatch = finalOnly;
        job.batchPerPreview = true;
        job.dataModel = modelKind;
        job.retainStock = false;
        job.retainFinalMesh = false;
        job.buildExportMesh = false;
        job.buildDisplayChunks = true;

        auto lastProgress = std::chrono::steady_clock::now();
        // NC 预览：刀具位姿只随预览帧一起提交；首次收到模板+起始位姿时单独原子提交，
        // 同时建立分页时间轴基线，后续每帧记录页增量供完成后回放/拖动进度条。
        ToolPose latestPose{};
        bool hasPose = false;
        std::shared_ptr<const TriMesh> pendingToolMesh;
        std::shared_ptr<const TriMesh> currentToolMesh;
        bool timelineStarted = false;
        bool hasInitialPages = false;
        Aabb initialStockBounds{};
        std::shared_ptr<ScrubBaseline> timelineBaseline;

        NcMillingCallbacks cb;
        cb.onPrecision = [this, generation](const PrecisionPlan& p) {
            QString report = QStringLiteral("目标 %1 mm · 网格 %2 / %3 / %4 mm · 估算 %5 MiB")
                .arg(p.target).arg(p.spacing.x, 0, 'g', 4).arg(p.spacing.y, 0, 'g', 4)
                .arg(p.spacing.z, 0, 'g', 4).arg(p.gridMiB, 0, 'f', 1);
            report += QStringLiteral(" · %1 T%2 行%3")
                .arg(QString::fromStdString(p.feature)).arg(p.limitingTool).arg(p.limitingLine);
            if (p.toolMeshLimited) report += QStringLiteral(" · 刀具网格达到采样上限");
            if (!p.error.empty()) report = QString::fromStdString(p.error);
            QMetaObject::invokeMethod(this, [this, generation, report] {
                if (generation != m_generation.load()) return;
                m_ncPrecisionReport = report;
                emit ncPrecisionReportChanged();
            }, Qt::QueuedConnection);
        };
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
            postStatus(generation, QStringLiteral("NC 仿真：%1/%2 块（%3%）")
                                      .arg(p.block)
                                      .arg(p.totalBlocks)
                                      .arg(p.percent));
        };
        size_t sent = 0;
        if (!finalOnly) cb.onContacts = [&](const auto& report,double step) {
            streamContacts(generation,report,sent,step);
        };
        std::shared_ptr<camx::playback::TriHistory> history;
        if (!finalOnly) {
            cb.onTriStock = [&](const TriDexelModel& model,const Aabb& bounds) {
                if (model.memoryBytes()>32ull*1024*1024) return;
                try {
                    history=std::make_shared<camx::playback::TriHistory>(model,bounds,job.chunkSize);
                } catch (const std::bad_alloc&) { return; }
                QMetaObject::invokeMethod(this,[this,generation,history] {
                    if (generation==m_generation.load()) m_triHistory=history;
                },Qt::QueuedConnection);
            };
            cb.onTriChange = [&](const auto& model,const auto& rays,const auto& bounds,
                                 double start,double end,const NcMove* moves,size_t count,
                                 const NcToolSpec& tool) {
                if (!history || history->disabled) return;
                try {
                    history->record(model,rays,bounds,start,end,moves,count,tool);
                } catch (const std::bad_alloc&) { history->disabled=true; }
            };
        }
        cb.onPath = [&](const auto& moves,double step,bool box,SimulationModelKind actual) {
            QMetaObject::invokeMethod(this,[this,generation,moves=std::vector<NcMove>(moves),step,box,actual,check=job.collision.enabled]() mutable {
                if (generation != m_generation.load()) return;
                m_path = std::move(moves);
                m_previewPitch = step;
                m_zMapPreview = box && actual==SimulationModelKind::ZMap;
                m_checkDuringPlayback = check;
            },Qt::QueuedConnection);
        };
        cb.onPreview = [this, generation](
                           const NcMillingProgress& p,
                           const std::shared_ptr<const TriMesh>& mesh) {
            postFrame(generation, mesh, p.percent == 0);
            return !m_cancel.load();
        };
        cb.onPreviewPages = [this, generation, &latestPose, &hasPose,
                             &timelineStarted, &hasInitialPages, &initialStockBounds,
                             &timelineBaseline, &currentToolMesh](
                                const NcMillingProgress& p,
                                const ChunkPageBatch& pages) {
            const bool isInitial = !timelineStarted && !hasInitialPages &&
                                   pages.replaceAll;
            std::shared_ptr<std::vector<ScrubChangedChunk>> changed;
            if (isInitial) {
                initialStockBounds = pages.stockBounds;
                timelineBaseline = std::make_shared<ScrubBaseline>();
                for (const auto& ck : pages.chunks) {
                    if (ck.second && !ck.second->empty())
                        (*timelineBaseline)[ck.first] = ck.second;
                }
                hasInitialPages = true;
            } else {
                // 回放时间轴改为 Chunk 级增量（每帧只保存变化的小 Chunk 快照），
                // 避免整页合并网格常驻导致内存预算压缩掉早期时间轴。
                changed = std::make_shared<std::vector<ScrubChangedChunk>>();
                changed->reserve(pages.chunks.size());
                for (const auto& ck : pages.chunks) {
                    if (!ck.second) continue;
                    changed->push_back(ScrubChangedChunk{ck.first, ck.second});
                }
            }
            PageBatch batch;
            batch.stockBounds = pages.stockBounds;
            batch.pages = pages.pages;
            batch.removals = pages.removals;
            batch.replaceAll = pages.replaceAll;
            batch.fit = pages.fit;
            if (hasPose) {
                postSimulationFrame(generation, std::move(batch), latestPose,
                                    currentToolMesh);
                if (timelineStarted && changed) {
                    postTimelineStep(generation, static_cast<int>(p.block),
                                     std::move(changed), latestPose,
                                     currentToolMesh);
                }
            } else {
                postPageBatch(generation, std::move(batch));
            }
            return !m_cancel.load();
        };
        cb.onStockMesh = [this, generation](const TriMesh& mesh) {
            auto ref = std::make_shared<TriMesh>(mesh);
            QMetaObject::invokeMethod(
                this,
                [this, generation, ref]() {
                    if (generation != m_generation.load()) return;
                    m_previewStock = ref;
                    if (m_viewport)
                        m_viewport->simulationSetStockReferenceMesh(*ref);
                    if (m_secondaryViewport)
                        m_secondaryViewport->simulationSetStockReferenceMesh(*ref);
                },
                Qt::QueuedConnection);
        };
        ToolMeshes toolMeshes;
        int toolNumber = 1;
        cb.onToolNumber = [&](int number) { toolNumber = number; };
        cb.onToolMesh = [&](const TriMesh& mesh) {
            if (auto previous=toolMeshes.find(toolNumber); previous!=toolMeshes.end()) {
                pendingToolMesh=currentToolMesh=previous->second;
                return;
            }
            auto it = job.tools.find(toolNumber);
            const auto spec = it == job.tools.end() ? job.tools.at(1) : it->second;
            auto ptr = std::make_shared<const TriMesh>(assemblyMesh(mesh,
                assemblySections(job.collision,toolNumber,spec.diameter,spec.length)));
            registerTool(generation,toolNumber,spec.diameter,spec.length,spec.cornerRadius,job.collision,ptr);
            toolMeshes[toolNumber] = ptr;
            pendingToolMesh = ptr;
            currentToolMesh = ptr;
        };
        cb.onToolPose = [this, generation, &latestPose, &hasPose, &pendingToolMesh,
                         &currentToolMesh, &timelineStarted, &hasInitialPages,
                         &initialStockBounds, &timelineBaseline](const ToolPose& pose) {
            latestPose = pose;
            if (!hasPose) {
                // 首个位姿：与刀具模板在同一次 GUI 提交里替换并摆位。
                if (pendingToolMesh) {
                    postSimulationFrame(generation, PageBatch{}, pose, pendingToolMesh);
                    if (hasInitialPages && timelineBaseline) {
                        postTimelineBegin(
                            generation, initialStockBounds,
                            std::shared_ptr<const ScrubBaseline>(std::move(timelineBaseline)),
                            makeScrubFrame(pose, currentToolMesh));
                        timelineStarted = true;
                        hasInitialPages = false;
                    }
                } else {
                    postToolPose(generation, pose);
                }
            }
            hasPose = true;
        };
        cb.cancelled = [this] { return m_cancel.load(); };

        NcMillingSummary r = runNcMillingJob(job, cb);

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

        if (job.collision.enabled)
            postCollisions(generation, std::move(r.collisions), std::move(toolMeshes), r.effectiveDexelStep);
        const QString ncName = QFileInfo(m_ncFilePath).fileName();
        QString summary =
            QStringLiteral("NC 仿真完成（%7）：%1，%2/%3 块，%4 次切削调用，"
                           "%5 圆弧小段，仿真 %6 秒")
                .arg(ncName)
                .arg(r.processedBlocks)
                .arg(r.totalBlocks)
                .arg(r.appliedMoves)
                .arg(r.arcChords)
                .arg(QString::number(r.simulationSeconds, 'f', 1))
                .arg(r.exportTwoPointFiveAxis ? QStringLiteral("Z-MAP") : QStringLiteral("Tri-Dexel"));
        if (r.analyticArcs || r.analyticRoundedLines)
            summary += QStringLiteral("，解析圆弧 %1 段，球头/圆角直线 %2 段")
                           .arg(r.analyticArcs).arg(r.analyticRoundedLines);
        if (!r.message.empty())
            summary += QStringLiteral("；") + QString::fromStdString(r.message);
        {
            ChunkSimplifyParams cp;
            cp.chunkOrigin = r.exportChunkOrigin;
            cp.chunkSize = r.exportChunkSize;
            cp.layoutBounds = r.exportLayoutBounds;
            cp.twoPointFiveAxis = r.exportTwoPointFiveAxis;
            cp.dexelStepMm =
                r.effectiveDexelStep > 0.0 ? r.effectiveDexelStep : dexelStep;
            postChunkSimplify(
                generation,
                std::make_shared<const std::map<ChunkCoord, ChunkMesh>>(
                    std::move(r.displayChunks)),
                cp);
        }
        postFinished(generation, true, summary, false);
    } catch (const std::exception& e) {
        postFinished(generation, false,
                     QStringLiteral("仿真异常：%1").arg(QString::fromUtf8(e.what())),
                     false);
    } catch (...) {
        postFinished(generation, false, QStringLiteral("仿真异常：未知错误"), false);
    }
}

// 机床仿真材料去除：沿工件坐标系刀具位姿段执行 Z-MAP / Tri-Dexel 材料去除，
// 分页刷新毛坯并建立与普通仿真一致的回放时间轴（机床部件运动由
// MachineSimulationController 跟随本控制器的 displayStep 驱动）。没有毛坯时
// 仍建立位姿时间轴（仅刀具运动显示），使两种模式与同框视口共享同一份状态。
void SimulationController::runWorkerMachineCutting(
    std::uint64_t generation, std::shared_ptr<const camx::sim::TriMesh> stockMesh,
    std::vector<camx::sim::MachineCutSegment> segments, int totalSamples,
    std::vector<int> segmentSamples, std::vector<camx::sim::ToolPose> samplePoses,
    std::vector<std::shared_ptr<const camx::sim::TriMesh>> sampleToolMeshes,
    bool fitInitial, double dexelStep, bool finalOnly,
    camx::sim::SimulationModelKind modelKind)
{
    using namespace camx::sim;
    try {
        const int totalSteps = std::max(1, totalSamples - 1);
        auto poseAt = [&](int step) -> ToolPose {
            if (samplePoses.empty()) return ToolPose{};
            const int idx =
                std::clamp(step, 0, static_cast<int>(samplePoses.size()) - 1);
            return samplePoses[static_cast<std::size_t>(idx)];
        };
        auto meshAt = [&](int step) -> std::shared_ptr<const TriMesh> {
            if (sampleToolMeshes.empty()) return nullptr;
            const int idx = std::clamp(step, 0,
                                       static_cast<int>(sampleToolMeshes.size()) - 1);
            return sampleToolMeshes[static_cast<std::size_t>(idx)];
        };

        const auto publishPath = [&] {
            if (finalOnly || samplePoses.size()<2) return;
            QMetaObject::invokeMethod(this,[this,generation,samplePoses,sampleToolMeshes]() mutable {
                if (generation!=m_generation.load()) return;
                m_machinePoses=std::move(samplePoses);
                m_machineTools=std::move(sampleToolMeshes);
            },Qt::QueuedConnection);
        };
        // ---- 无毛坯：仅生成刀具位姿时间轴（不做材料去除）----
        if (!stockMesh || stockMesh->triangles.empty() || segments.empty()) {
            publishPath();
            postStatus(generation, QStringLiteral("机床轨迹回放（无毛坯）…"));
            postSimulationFrame(generation, PageBatch{}, poseAt(0), meshAt(0));
            postNcTimelineBegin(generation, Aabb{}, {}, poseAt(0), meshAt(0));
            for (int step = 1; step <= totalSteps; ++step) {
                if (m_cancel.load()) {
                    postFinished(generation, true,
                                 QStringLiteral("已暂停：%1 / %2 步").arg(step - 1).arg(totalSteps),
                                 true);
                    return;
                }
                postSimulationFrame(generation, PageBatch{}, poseAt(step), meshAt(step));
                postNcTimelineFrame(generation, step, {}, {}, poseAt(step), meshAt(step));
                postProgress(generation, step, totalSteps);
            }
            postFinished(generation, true,
                         QStringLiteral("机床轨迹回放完成：%1 步（无毛坯）").arg(totalSteps),
                         false);
            return;
        }

        MachineCuttingJob job;
        if (!segments.empty() && segments.front().line != 0)
            job.collision = collisionInput(generation);
        ToolMeshes toolMeshes;
        if (job.collision.enabled || (!segments.empty() && segments.front().line)) {
            for (std::size_t i = 0; i < segments.size(); ++i) {
                const auto& seg = segments[i];
                const int id = seg.toolNumber;
                if (!toolMeshes.count(id)) {
                    const auto& spec = seg.tool;
                    const auto profile = spec.cornerRadius <= 0
                        ? makeFlatEndProfile(spec.diameter,spec.length)
                        : spec.cornerRadius >= .5*spec.diameter
                            ? makeBallEndProfile(spec.diameter,spec.length)
                            : makeCornerRadiusProfile(spec.diameter,spec.cornerRadius,spec.length);
                    const auto mesh = revolveProfileWithTolerance(profile,.01).mesh;
                    toolMeshes[id] = std::make_shared<const TriMesh>(assemblyMesh(mesh,
                        assemblySections(job.collision,id,spec.diameter,spec.length)));
                    registerTool(generation,id,spec.diameter,spec.length,spec.cornerRadius,job.collision,toolMeshes[id]);
                }
                const int k = segmentSamples.at(i);
                if (k >= 0 && k < int(sampleToolMeshes.size())) sampleToolMeshes[k] = toolMeshes[id];
            }
            if (sampleToolMeshes.size()>1) sampleToolMeshes[0] = sampleToolMeshes[1];
        }
        publishPath();
        job.stockMesh = std::move(stockMesh);
        job.segments = std::move(segments);
        job.segmentSamples = std::move(segmentSamples);
        job.totalSamples = totalSamples;
        job.dexelStep = dexelStep;
        job.chunkSize = 20.0;
        job.dataModel = modelKind;
        job.finalOnly = finalOnly;
        job.fitInitial = fitInitial;
        job.buildDisplayChunks = true;

        bool timelineStarted = false;
        std::chrono::steady_clock::time_point lastStatus = std::chrono::steady_clock::now();

        MachineCuttingCallbacks cb;
        size_t sent = 0;
        if (!finalOnly) cb.onContacts = [&](const auto& report,double step) {
            streamContacts(generation,report,sent,step);
        };
        cb.onStatus = [this, generation](const std::string& text) {
            postStatus(generation, QString::fromStdString(text));
        };
        cb.onProgress = [this, generation, &lastStatus](const MachineCuttingProgress& p) {
            const auto now = std::chrono::steady_clock::now();
            if (p.percent != 100 &&
                std::chrono::duration<double>(now - lastStatus).count() < 0.2)
                return;
            lastStatus = now;
            postStatus(generation, QStringLiteral("机床切削仿真：%1 / %2 步（%3%）")
                                        .arg(p.step)
                                        .arg(p.totalSteps)
                                        .arg(p.percent));
        };
        cb.onPreviewPages = [this, generation, &timelineStarted, &poseAt, &meshAt, &job](
                                const MachineCuttingProgress& p,
                                const ChunkPageBatch& pages) -> bool {
            std::map<ChunkCoord, std::shared_ptr<const TriMesh>> pageMap;
            for (const ChunkPageMesh& page : pages.pages) {
                if (page.mesh) pageMap[page.key] = page.mesh;
            }
            std::set<ChunkCoord> removals(pages.removals.begin(), pages.removals.end());
            const ToolPose pose = poseAt(p.step);
            const std::shared_ptr<const TriMesh> toolMesh = meshAt(p.step);

            const bool isInitial = !timelineStarted && pages.replaceAll;
            if (isInitial) {
                PageBatch batch;
                batch.stockBounds = pages.stockBounds;
                batch.pages = pages.pages;
                batch.removals = pages.removals;
                batch.replaceAll = true;
                batch.fit = pages.fit;
                postSimulationFrame(generation, std::move(batch), pose, toolMesh);
                postNcTimelineBegin(generation, pages.stockBounds, std::move(pageMap),
                                    pose, toolMesh);
                timelineStarted = true;
                postProgress(generation, p.step, p.totalSteps);
                return !m_cancel.load();
            }
            // finalOnly 心跳：空增量只推进进度/显示步，不刷新毛坯页，但同步刀具位姿。
            const bool heartbeatOnly =
                pages.pages.empty() && pages.removals.empty() && !pages.replaceAll;
            if (heartbeatOnly && job.finalOnly) {
                postSimulationFrame(generation, PageBatch{}, pose, toolMesh);
                postProgress(generation, p.step, p.totalSteps);
                return !m_cancel.load();
            }
            PageBatch batch;
            batch.stockBounds = pages.stockBounds;
            batch.pages = pages.pages;
            batch.removals = pages.removals;
            batch.replaceAll = false;
            batch.fit = false;
            postSimulationFrame(generation, std::move(batch), pose, toolMesh);
            postProgress(generation, p.step, p.totalSteps);
            postNcTimelineFrame(generation, p.step, std::move(pageMap),
                                std::move(removals), pose, toolMesh);
            return !m_cancel.load();
        };
        cb.cancelled = [this] { return m_cancel.load(); };

        MachineCuttingSummary r = runMachineCuttingJob(job, cb);
        if (r.cancelled) {
            postFinished(generation, true,
                         QStringLiteral("已暂停：机床切削 %1 / %2 步")
                             .arg(r.finalStep)
                             .arg(totalSteps),
                         true);
            return;
        }
        if (!r.ok) {
            postFinished(generation, false, QString::fromStdString(r.message), false);
            return;
        }

        if (job.collision.enabled)
            postCollisions(generation, std::move(r.collisions), std::move(toolMeshes), r.effectiveDexelStep);
        QString summary =
            QStringLiteral("机床切削仿真完成：%1，%2 个采样步，%3 段（%4 段成功）")
                .arg(r.usedTriDexel ? QStringLiteral("Tri-Dexel")
                                    : QStringLiteral("Z-MAP"))
                .arg(r.finalStep)
                .arg(r.totalSegments)
                .arg(r.appliedSegments);
        if (r.rejectedSegments > 0)
            summary += QStringLiteral("，%1 段失败").arg(r.rejectedSegments);
        if (!r.message.empty())
            summary += QStringLiteral("；") + QString::fromStdString(r.message);

        if (job.buildDisplayChunks && !r.displayChunks.empty()) {
            ChunkSimplifyParams cp;
            cp.chunkOrigin = r.exportChunkOrigin;
            cp.chunkSize = r.exportChunkSize;
            cp.layoutBounds = r.exportLayoutBounds;
            cp.twoPointFiveAxis = r.exportTwoPointFiveAxis;
            cp.dexelStepMm = r.effectiveDexelStep > 0.0 ? r.effectiveDexelStep : dexelStep;
            postChunkSimplify(
                generation,
                std::make_shared<const std::map<ChunkCoord, ChunkMesh>>(
                    std::move(r.displayChunks)),
                cp);
        }
        postFinished(generation, true, summary, false);
    } catch (const std::exception& e) {
        postFinished(generation, false,
                     QStringLiteral("机床切削仿真异常：%1").arg(QString::fromUtf8(e.what())),
                     false);
    } catch (...) {
        postFinished(generation, false, QStringLiteral("机床切削仿真异常：未知错误"),
                     false);
    }
}
