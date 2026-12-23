// S 件五轴仿真流水线耗时基准(用于回答「仿真过程中哪个环节最慢」)。
//
// 复刻 GUI SimulationController 的流程:实心 Tri-Dexel 毛坯 → 60 段真五轴 S 刀路 →
// 每段 MotionSegmentProcessor(事务布尔) → 脏 Chunk 重建 → 可见网格合并。
// 统计各阶段累计耗时,输出百分占比。用法:bench_s_pipeline [dexelStep=1.0]。

#include "Sim/Chunk/async_chunk_builder.h"
#include "Sim/Chunk/chunk_manager.h"
#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Chunk/chunk_snapshot.h"
#include "Sim/Chunk/segment_rebuild_pipeline.h"
#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Common/process_cpu_meter.h"
#include "Sim/Common/task_pool.h"
#include "Sim/NC/tool_pose_interpolator.h"
#include "Sim/Pipeline/batch_sweep_processor.h"
#include "Sim/Render/stock_display_mesh.h"
#include "Sim/Demo/three_axis_demo.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Pipeline/motion_segment_processor.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <thread>
#include <vector>

namespace {

using namespace camx::sim;
using Clock = std::chrono::steady_clock;

constexpr int kSegments = 60;
constexpr double kChunkSize = 10.0;
constexpr double kPi = 3.14159265358979323846;

double g_snapshotMs = 0.0; // 供阶段诊断：快照创建累计耗时

double msSince(Clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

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
        const double a = -0.35 * std::cos(k * (x - x0));
        const double b = 0.35 * std::sin(k * (x - x0));
        const Vec3 dir{std::sin(b) * std::cos(a), -std::sin(a),
                       std::cos(a) * std::cos(b)};
        poses.push_back(makeToolPose({x, y, zCut}, dir));
    }
    return poses;
}

TriMesh mergeVisible(const std::map<ChunkCoord, ChunkMesh>& visible) {
    TriMesh out;
    std::size_t verts = 0, tris = 0;
    for (const auto& kv : visible) {
        if (kv.second.empty() || kv.second.indices.size() % 3 != 0) continue;
        verts += kv.second.vertices.size();
        tris += kv.second.indices.size() / 3;
    }
    out.vertices.reserve(verts);
    out.triangles.reserve(tris);
    for (const auto& kv : visible) {
        const ChunkMesh& cm = kv.second;
        if (cm.empty() || cm.indices.size() % 3 != 0) continue;
        const std::uint32_t base = static_cast<std::uint32_t>(out.vertices.size());
        for (const MeshVertex& v : cm.vertices)
            out.vertices.push_back(Vec3{v.px, v.py, v.pz});
        for (std::size_t k = 0; k + 2 < cm.indices.size(); k += 3) {
            out.triangles.push_back({base + cm.indices[k], base + cm.indices[k + 1],
                                     base + cm.indices[k + 2]});
        }
    }
    return out;
}

std::size_t rebuildDirty(const TriDexelModel& model, ChunkManager& chunks,
                         std::map<ChunkCoord, ChunkMesh>& visible) {
    std::size_t rebuilt = 0;
    for (const ChunkRebuildRequest& req : chunks.consumeDirtyChunks()) {
        const ChunkSnapshot snap = chunks.createSnapshot(model, req.coord);
        const ChunkMesh mesh = chunks.rebuild(snap);
        const PublishResult pr = chunks.publish(req.coord, mesh, snap.sourceVersion);
        if (pr == PublishResult::Accepted) visible[req.coord] = mesh;
        chunks.markUploaded(req.coord, snap.sourceVersion);
        ++rebuilt;
    }
    return rebuilt;
}

// 与 GUI 控制器一致的并行初始重建:快照重建走 AsyncChunkBuilder,发布串行。
std::size_t rebuildDirtyParallel(const TriDexelModel& model, ChunkManager& chunks,
                                 std::map<ChunkCoord, ChunkMesh>& visible,
                                 int maxWorkers) {
    const std::vector<ChunkRebuildRequest> reqs = chunks.consumeDirtyChunks();
    if (reqs.empty()) return 0;

    const unsigned hc = std::thread::hardware_concurrency();
    const int workers = static_cast<int>(
        std::min<unsigned>(static_cast<unsigned>(std::max(1, maxWorkers)),
                           std::max<unsigned>(1u, hc == 0 ? 4u : hc)));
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
        const Clock::time_point tSnap = Clock::now();
        ChunkSnapshot snap = chunks.createSnapshot(model, req.coord);
        g_snapshotMs += msSince(tSnap);
        if (!builder.submit(std::move(snap))) {
            builder.stop();
            return collected;
        }
        for (ChunkBuildOutput& out : builder.tryCollect()) publishOne(out);
    }
    while (collected < reqs.size())
        for (ChunkBuildOutput& out : builder.waitCollect(50)) publishOne(out);
    return collected;
}

void run(double step, int maxWorkers, bool finalOnly) {
    std::printf("=== S pipeline, Dexel %.2f mm, chunk %.0f mm, %d segments, workers %d, "
                "finalOnly %d ===\n",
                step, kChunkSize, kSegments, maxWorkers, finalOnly ? 1 : 0);

    const Clock::time_point tFill0 = Clock::now();
    TriDexelModel model =
        makeSolidStock(RectangularStockSpec{200.0, 80.0, 40.0}, step);
    const Clock::time_point tFill1 = Clock::now();
    const double fillMs =
        std::chrono::duration<double, std::milli>(tFill1 - tFill0).count();

    ChunkManager chunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, kChunkSize, 1},
                        GeometryTolerance{});
    const Aabb stockAabb = triDexelModelAabb(model);
    std::map<ChunkCoord, ChunkMesh> visible = buildStockChunkMeshes(
        makeBoxStockMesh(stockAabb), Vec3{0.0, 0.0, 0.0}, kChunkSize);

    const ToolProfile profile = makeBallEndProfile(6.0, 20.0);
    const ToolMesh tool = revolveProfile(profile, 32, 8);
    const std::vector<ToolPose> poses = makeSPoses(kSegments);

    if (finalOnly) {
        ProcessCpuMeter cpu;
        cpu.start();
        const Clock::time_point t0 = Clock::now();

        TaskPool pool(static_cast<unsigned>(maxWorkers), 64);
        BatchOperation op;
        op.profile = profile;
        op.tool = tool;
        op.poses = poses;
        BatchSweepOptions bopts;
        bopts.tryWholePath = false;
        bopts.continuous = true;
        bopts.useGpu = false;
        bopts.sampleBatchSegments = 256;
        BatchSweepProcessor batch(GeometryTolerance{}, bopts);
        ProcessCpuMeter batchCpu;
        batchCpu.start();
        const Clock::time_point tBatch = Clock::now();
        const BatchSweepResult br =
            batch.apply(model, {op}, pool, &chunks);
        const double batchMs = msSince(tBatch);
        if (!br.ok) {
            std::printf("finalOnly batch failed: %s\n", br.message.c_str());
            return;
        }
        // 只重建切削 dirty Chunk；未切削 Chunk 使用毛坯直显网格。
        ProcessCpuMeter rebuildCpu;
        rebuildCpu.start();
        const Clock::time_point tRebuild = Clock::now();
        const std::size_t rebuilt =
            rebuildDirtyParallel(model, chunks, visible, maxWorkers);
        const double rebuildMs = msSince(tRebuild);
        const TriMesh finalMesh = mergeVisible(visible);
        const double wallMs = msSince(t0);
        std::printf("PHASE batchMs=%.1f batchCpu=%.3f rebuildMs=%.1f rebuildCpu=%.3f\n",
                    batchMs, batchCpu.utilization(), rebuildMs,
                    rebuildCpu.utilization());
        {
            const unsigned logical = ProcessCpuMeter::logicalProcessorCount();
            const unsigned physical = ProcessCpuMeter::physicalCoreCount();
            const double util = cpu.utilization();
            std::printf("PERF_S_CPU_UTIL=%.3f PERF_S_PHYSICAL_UTIL=%.3f "
                        "PERF_S_WALL_MS=%.1f PERF_S_LOGICAL=%u PERF_S_PHYS=%u "
                        "PERF_S_SNAPSHOT_MS=%.1f\n",
                        util, std::min(1.0, util * logical / physical), wallMs,
                        logical, physical, g_snapshotMs);
        }
        std::printf("FinalOnly: sampledSegments=%zu changedRays=%zu rebuilt=%zu tris=%zu\n",
                    br.sampledSegments, br.changedRays, rebuilt,
                    finalMesh.triangles.size());
        return;
    }

    // 初始毛坯直接用直显网格，不再做 945 个 Chunk 的全量重建。
    const std::size_t initChunks = visible.size();
    const Clock::time_point tInit0 = Clock::now();
    const TriMesh initial = mergeVisible(visible);
    const Clock::time_point tInit1 = Clock::now();
    const double initRebuildMs = 0.0;
    const double initMergeMs =
        std::chrono::duration<double, std::milli>(tInit1 - tInit0).count();

    MotionSegmentOptions opts;
    opts.interpolation.maxLinearStep = 1.0;
    opts.interpolation.maxAngularStep = 0.05;
    opts.useGpu = true;

    TaskPool pool(static_cast<unsigned>(maxWorkers), 64);
    SegmentRebuildPipeline rebuild(
        pool,
        [&chunks](const ChunkSnapshot& snap) { return chunks.rebuild(snap); }, 64);
    MotionSegmentProcessor proc(GeometryTolerance{}, opts, &pool);
    ProcessCpuMeter cpu;
    cpu.start();
    const Clock::time_point tRun0 = Clock::now();
    {
        std::vector<SweptVolumeMesh> meshes(static_cast<std::size_t>(kSegments));
        pool.parallelFor(0, kSegments, [&](int b, int e) {
            for (int i = b; i < e; ++i) {
                const ToolPoseSet set = ToolPoseInterpolator::interpolate(
                    poses[static_cast<std::size_t>(i)],
                    poses[static_cast<std::size_t>(i) + 1], opts.interpolation);
                meshes[static_cast<std::size_t>(i)] =
                    SweptVolumeBuilder(opts.sweptVolume).build(profile, set.poses);
            }
        });
        auto cache =
            std::make_shared<std::map<std::uint64_t, SweptVolumeMesh>>();
        for (int i = 0; i < kSegments; ++i) {
            const SweptVolumeMesh& m = meshes[static_cast<std::size_t>(i)];
            if (!m.fallbackRecommended && !m.mesh.triangles.empty())
                cache->emplace(static_cast<std::uint64_t>(i + 1), m);
        }
        proc.setSweptMeshCache(std::move(cache));
    }

    double processMs = 0, interpMs = 0, aabbMs = 0, sampleMs[3] = {0, 0, 0};
    double validateMs = 0, booleanMs = 0, chunkMarkMs = 0;
    double rebuildMs = 0, mergeMs = 0;
    std::size_t changedRays = 0, rebuiltChunks = 0;

    for (int i = 0; i < kSegments; ++i) {
        const Clock::time_point t0 = Clock::now();
        const MotionSegmentResult r =
            proc.process(model, profile, tool, poses[static_cast<std::size_t>(i)],
                         poses[static_cast<std::size_t>(i) + 1],
                         static_cast<std::uint64_t>(i + 1), &chunks);
        const Clock::time_point t1 = Clock::now();
        processMs += msSince(t0);
        interpMs += r.stats.interpolateMs;
        aabbMs += r.stats.aabbMs;
        for (int a = 0; a < 3; ++a) sampleMs[a] += r.stats.samplingMs[a];
        validateMs += r.stats.validateMs;
        booleanMs += r.stats.booleanMs;
        chunkMarkMs += r.stats.chunkMarkMs;
        changedRays += r.stats.changedRayCount;

        // 与动画路径一致：每段等待 dirty Chunk 重建并发布后再进入下一段，
        // 保证显示帧与刀具位姿同步（不再把重建延迟到后续段）。
        rebuiltChunks += rebuild.settleDirty(model, chunks, visible).size();
        rebuildMs += msSince(t1);
    }
    for (;;) {
        rebuild.submitDirty(model, chunks);
        rebuild.waitAll();
        rebuild.collect(chunks, visible);
        if (rebuild.idle() && chunks.dirtyCount() == 0) break;
    }
    {
        const Clock::time_point tMerge = Clock::now();
        const TriMesh frame = mergeVisible(visible);
        (void)frame;
        mergeMs += msSince(tMerge);
    }
    const Clock::time_point tRun1 = Clock::now();

    const double totalRun = msSince(tRun0);
    const double cpuUtil = cpu.utilization();
    const double accounted = processMs + rebuildMs + mergeMs;
    const auto pct = [&](double v) { return accounted > 0 ? 100.0 * v / accounted : 0.0; };
    {
        const unsigned logical = ProcessCpuMeter::logicalProcessorCount();
        const unsigned physical = ProcessCpuMeter::physicalCoreCount();
        std::printf("PERF_S_CPU_UTIL=%.3f PERF_S_PHYSICAL_UTIL=%.3f "
                    "PERF_S_WALL_MS=%.1f PERF_S_LOGICAL=%u PERF_S_PHYS=%u "
                    "PERF_S_SNAPSHOT_MS=%.1f\n",
                    cpuUtil, std::min(1.0, cpuUtil * logical / physical), totalRun,
                    logical, physical, g_snapshotMs);
    }

    std::printf("\nStock fill: %.1f ms\n", fillMs);
    std::printf("Initial stock rebuild (parallel): %.1f ms (%zu chunks), "
                "merge %.1f ms, %zu tris\n",
                initRebuildMs, initChunks, initMergeMs, initial.triangles.size());
    std::printf("\nPer-segment totals (%.1f ms wall):\n", totalRun);
    std::printf("  process (MotionSegmentProcessor) : %8.1f ms  %5.1f%%\n", processMs,
                pct(processMs));
    std::printf("    interpolate                    : %8.1f ms  %5.1f%%\n", interpMs,
                pct(interpMs));
    std::printf("    swept AABB                     : %8.1f ms  %5.1f%%\n", aabbMs,
                pct(aabbMs));
    std::printf("    sampling X                     : %8.1f ms  %5.1f%%\n", sampleMs[0],
                pct(sampleMs[0]));
    std::printf("    sampling Y                     : %8.1f ms  %5.1f%%\n", sampleMs[1],
                pct(sampleMs[1]));
    std::printf("    sampling Z                     : %8.1f ms  %5.1f%%\n", sampleMs[2],
                pct(sampleMs[2]));
    std::printf("    validate                       : %8.1f ms  %5.1f%%\n", validateMs,
                pct(validateMs));
    std::printf("    boolean (3-axis)               : %8.1f ms  %5.1f%%\n", booleanMs,
                pct(booleanMs));
    std::printf("    chunk marking                  : %8.1f ms  %5.1f%%\n", chunkMarkMs,
                pct(chunkMarkMs));
    std::printf("  dirty chunk rebuild              : %8.1f ms  %5.1f%%  (%zu chunks)\n",
                rebuildMs, pct(rebuildMs), rebuiltChunks);
    std::printf("  visible mesh merge               : %8.1f ms  %5.1f%%\n", mergeMs,
                pct(mergeMs));
    std::printf("  changed rays: %zu\n", changedRays);
    std::printf("  accounted: %.1f ms, unaccounted: %.1f ms\n", accounted,
                totalRun - accounted);
}

} // namespace

int main(int argc, char** argv) {
    double step = 1.0;
    if (argc > 1) {
        step = std::atof(argv[1]);
        if (step <= 0.0) step = 1.0;
    }
    int workers = 8;
    if (argc > 2) {
        workers = std::atoi(argv[2]);
        if (workers < 1) workers = 1;
    }
    bool finalOnly = false;
    if (argc > 3) finalOnly = std::atoi(argv[3]) != 0;
    run(step, workers, finalOnly);
    return 0;
}
