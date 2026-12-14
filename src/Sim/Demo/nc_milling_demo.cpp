#include "Sim/Demo/nc_milling_demo.h"

#include "Sim/Chunk/async_chunk_builder.h"
#include "Sim/Chunk/chunk_manager.h"
#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Chunk/chunk_snapshot.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Common/task_pool.h"
#include "Sim/Pipeline/batch_sweep_processor.h"
#include "Sim/Render/stock_display_mesh.h"
#include "Sim/NC/nc_program.h"
#include "Sim/NC/tool_pose_interpolator.h"
#include "Sim/Pipeline/motion_segment_processor.h"
#include "Sim/Stock/mesh_stock.h"
#include "Sim/Stock/stl_reader.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <map>
#include <thread>
#include <utility>
#include <vector>

namespace camx::sim {

namespace {

using Clock = std::chrono::steady_clock;

double secondsSince(Clock::time_point t0) {
    return std::chrono::duration<double>(Clock::now() - t0).count();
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
            out.triangles.push_back(
                {base + cm.indices[k], base + cm.indices[k + 1], base + cm.indices[k + 2]});
        }
    }
    return out;
}

std::size_t rebuildDirtyParallel(const TriDexelModel& model, ChunkManager& chunks,
                                 std::map<ChunkCoord, ChunkMesh>& visible) {
    const std::vector<ChunkRebuildRequest> reqs = chunks.consumeDirtyChunks();
    if (reqs.empty()) return 0;

    const unsigned hc = std::max(1u, std::thread::hardware_concurrency());
    const int workers =
        static_cast<int>(std::max(1u, std::min<unsigned>(16u, hc - 1)));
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
        if (!builder.submit(chunks.createSnapshot(model, req.coord))) {
            builder.stop();
            return collected;
        }
        for (ChunkBuildOutput& out : builder.tryCollect()) publishOne(out);
    }
    while (collected < reqs.size())
        for (ChunkBuildOutput& out : builder.waitCollect(50)) publishOne(out);
    return collected;
}

void status(const NcMillingCallbacks& cb, const std::string& text) {
    if (cb.onStatus) cb.onStatus(text);
}

} // namespace

NcMillingSummary runNcMillingJob(const NcMillingJob& job,
                                 const NcMillingCallbacks& callbacks) {
    NcMillingSummary summary;
    try {
        if (job.ncPath.empty() || job.blankStlPath.empty()) {
            summary.message = "NC 或毛坯 STL 路径为空";
            return summary;
        }
        if (!(job.dexelStep > 0.0) || !(job.chunkSize > 0.0) || !(job.toolDiameter > 0.0) ||
            !(job.toolLength > 0.0)) {
            summary.message = "仿真参数非法（步长/Chunk/刀具尺寸必须为正）";
            return summary;
        }

        // ---- 1. 解析 NC ----
        status(callbacks, "解析 NC 程序…");
        const NcProgram program = parseNcFile(job.ncPath, job.maxNcLines);
        if (!program.ok) {
            summary.message = program.error;
            return summary;
        }
        if (program.hasRotaryMotion) {
            summary.message = "NC 包含非零 A/C 旋转轴，本案例仅支持三轴（G43.4 + A0/C0）";
            return summary;
        }
        std::size_t totalBlocks = program.moves.size();
        if (job.maxBlocks > 0) totalBlocks = std::min(totalBlocks, job.maxBlocks);
        if (totalBlocks == 0) {
            summary.message = "NC 中没有可仿真的运动段";
            return summary;
        }
        summary.totalBlocks = totalBlocks;

        // ---- 2. 读取 STL 并装料 ----
        status(callbacks, "读取毛坯 STL…");
        const StlReadResult stl = readStlFile(job.blankStlPath);
        if (!stl.ok) {
            summary.message = stl.error;
            return summary;
        }

        status(callbacks, "生成 Tri-Dexel 毛坯…");
        const Clock::time_point tStock = Clock::now();
        MeshStockResult stockResult = makeStockFromMesh(stl.mesh, job.dexelStep);
        summary.stockBuildSeconds = secondsSince(tStock);
        if (!stockResult.ok) {
            summary.message = stockResult.error;
            return summary;
        }
        TriDexelModel model = std::move(stockResult.model);
        const Aabb stockAabb = triDexelModelAabb(model);
        if (stockAabb.empty()) {
            summary.message = "毛坯包围盒为空";
            return summary;
        }

        ChunkManager chunks(ChunkManagerConfig{stockAabb.min, job.chunkSize, 1},
                            GeometryTolerance{});
        // 未切削区域直接用毛坯 STL 直显，避免 0.5 mm 大工件首帧重建数千个 Chunk。
        std::map<ChunkCoord, ChunkMesh> visible =
            buildStockChunkMeshes(stl.mesh, stockAabb.min, job.chunkSize);
        summary.initialChunks = visible.size();
        status(callbacks, "生成毛坯显示网格…");
        ChunkPageBuilder pageBuilder;
        pageBuilder.reset(stockAabb);
        if (callbacks.onPreviewPages) {
            const NcMillingProgress p{0, totalBlocks, 0};
            if (!callbacks.onPreviewPages(p, pageBuilder.build(visible, true))) {
                summary.cancelled = true;
                return summary;
            }
        } else if (callbacks.onPreview) {
            const auto initial = std::make_shared<const TriMesh>(mergeVisible(visible));
            if (!callbacks.onPreview({0, totalBlocks, 0}, initial)) {
                summary.cancelled = true;
                return summary;
            }
        }
        if (callbacks.cancelled && callbacks.cancelled()) {
            summary.cancelled = true;
            return summary;
        }

        // ---- 3. 刀具与处理器 ----
        const ToolProfile profile = makeFlatEndProfile(job.toolDiameter, job.toolLength);
        const ToolMesh tool = revolveProfileWithTolerance(
            profile, std::clamp(job.dexelStep * 0.02, 0.005, 0.05));
        // 5 轴/大刀具按刀半径与弦高自适应：长直线少插点，姿态变化按角度保证精度。
        const InterpolationConfig adaptiveInterp = adaptiveInterpolationForTool(
            job.toolDiameter * 0.5, std::max(0.02, job.dexelStep * 0.1),
            std::min(8.0, job.toolDiameter * 0.25), 0.05);
        summary.toolMesh = tool.mesh;
        if (callbacks.onToolMesh) callbacks.onToolMesh(tool.mesh);

        const Vec3 toolAxis{0.0, 0.0, 1.0};
        if (callbacks.onToolPose && !program.moves.empty())
            callbacks.onToolPose(makeToolPose(program.moves.front().start, toolAxis));

        MotionSegmentOptions options;
        options.interpolation = adaptiveInterp;
        options.useGpu = true;
        options.preferAnalyticCorrection = true;
        options.sweepGeometry = SweepGeometry::Discrete;
        options.roiFastPath = true; // 大毛坯 + 大量运动段：只处理 ROI 射线
        MotionSegmentProcessor proc(GeometryTolerance{}, options);
        summary.gpuAvailable = proc.gpuAvailable();
        if (!summary.gpuAvailable)
            status(callbacks, "GPU 采样不可用，使用 CPU 精确回退（会非常慢）");

        ArcFlattenOptions flatten;
        flatten.sagittaTolerance = job.arcSagittaTolerance > 0.0
                                       ? job.arcSagittaTolerance
                                       : std::max(0.05, job.dexelStep * 0.5);
        flatten.maxAngleRad = 3.14159265358979323846 / 180.0 *
                              std::clamp(job.arcMaxAngleDeg, 0.1, 90.0);

        const double stockTop = stockAabb.max.z;
        const double previewStep = std::clamp(job.previewPercentStep, 1.0, 100.0);
        double nextPreviewPercent = previewStep;

        const bool useBatch = job.finalOnlyBatch;
        if (useBatch) {
            // 只看最终结果：每个直线/圆弧弦作为一个 BatchOperation；一个 operation
            // 的完整位姿集一次 GPU 实例化采样（凸扫掠体，单区间假设成立），
            // 全部 operation 合成并集掩码后只做一次布尔。
            std::vector<BatchOperation> ops;
            std::size_t applied = 0;
            for (std::size_t mi = 0; mi < totalBlocks; ++mi) {
                const NcMove& move = program.moves[mi];
                const bool rapidAboveStock =
                    move.kind == NcMoveKind::Rapid &&
                    std::min(move.start.z, move.end.z) > stockTop + 1e-9;
                if (rapidAboveStock || (!job.includeRapids && move.kind == NcMoveKind::Rapid))
                    continue;
                if (callbacks.cancelled && callbacks.cancelled()) {
                    summary.cancelled = true;
                    return summary;
                }
                if (move.kind == NcMoveKind::Arc) {
                    const std::vector<Vec3> pts = flattenArc(move, flatten);
                    for (std::size_t k = 0; k + 1 < pts.size(); ++k) {
                        ops.push_back(BatchOperation{
                            profile, tool,
                            {makeToolPose(pts[k], toolAxis),
                             makeToolPose(pts[k + 1], toolAxis)}});
                    }
                } else {
                    ops.push_back(BatchOperation{
                        profile, tool,
                        {makeToolPose(move.start, toolAxis),
                         makeToolPose(move.end, toolAxis)}});
                }
                ++applied;
            }

            TaskPool pool(std::max(1u, std::thread::hardware_concurrency() - 1), 64);
            BatchSweepOptions bopts;
            bopts.tryWholePath = false;
            bopts.continuous = false; // NC 走离散刀具/位姿采样
            bopts.useGpu = job.toolDiameter > 12.0;
            bopts.gpuGroupSampling = job.toolDiameter > 12.0;
            bopts.interpolation = adaptiveInterp;
            bopts.sampleBatchSegments = 64;
            bopts.progress = [&](int done, int total) {
                if (callbacks.onProgress)
                    callbacks.onProgress({static_cast<std::size_t>(done),
                                          static_cast<std::size_t>(total),
                                          total > 0 ? 100 * done / total : 0});
                return !(callbacks.cancelled && callbacks.cancelled());
            };
            BatchSweepProcessor batch(GeometryTolerance{}, bopts);
            const Clock::time_point tSim = Clock::now();
            const BatchSweepResult br = batch.apply(model, ops, pool, &chunks);
            summary.simulationSeconds = secondsSince(tSim);
            if (!br.ok) {
                if (br.message == "cancelled") summary.cancelled = true;
                else summary.message = br.message;
                return summary;
            }
            const Clock::time_point tRebuild = Clock::now();
            rebuildDirtyParallel(model, chunks, visible);
            summary.rebuildSeconds = secondsSince(tRebuild);
            NcMillingProgress p{totalBlocks, totalBlocks, 100};
            if (callbacks.onPreviewPages) {
                ChunkPageBuilder pageBuilder;
                pageBuilder.reset(stockAabb);
                const ChunkPageBatch pages = pageBuilder.build(visible, true);
                callbacks.onPreviewPages(p, pages);
            } else if (callbacks.onPreview) {
                const auto mesh = std::make_shared<const TriMesh>(mergeVisible(visible));
                callbacks.onPreview(p, mesh);
            }
            summary.ok = true;
            summary.processedBlocks = totalBlocks;
            summary.appliedMoves = applied;
            summary.arcChords = br.sampledSegments;
            summary.finalChunks = visible.size();
            if (job.retainFinalMesh) summary.finalMesh = mergeVisible(visible);
            if (job.retainStock) summary.stock = std::move(model);
            return summary;
        }

        auto emitPreview = [&](const NcMillingProgress& p, bool fit) -> bool {
            if (callbacks.onPreviewPages) {
                return callbacks.onPreviewPages(p, pageBuilder.build(visible, fit));
            }
            if (!callbacks.onPreview) return true;
            const auto mesh = std::make_shared<const TriMesh>(mergeVisible(visible));
            return callbacks.onPreview(p, mesh);
        };

        if (job.batchPerPreview) {
            // 每个预览区间内按 32 个运动块子批提交 GPU 分组异步采样；
            // 预览点再并行重建 dirty Chunk。CPU 的并集/布尔/重建与 GPU 重叠。
            TaskPool pool(std::max(1u, std::thread::hardware_concurrency() - 1), 64);
            BatchSweepOptions bopts;
            bopts.tryWholePath = false;
            bopts.continuous = false;
            bopts.useGpu = job.toolDiameter > 12.0;
            bopts.gpuGroupSampling = job.toolDiameter > 12.0;
            bopts.interpolation = adaptiveInterp;
            bopts.sampleBatchSegments = 64;
            BatchSweepProcessor batch(GeometryTolerance{}, bopts);

            auto appendOps = [&](const NcMove& move,
                                 std::vector<BatchOperation>& out) -> std::size_t {
                if (move.kind == NcMoveKind::Arc) {
                    const std::vector<Vec3> pts = flattenArc(move, flatten);
                    for (std::size_t k = 0; k + 1 < pts.size(); ++k) {
                        out.push_back(BatchOperation{
                            profile, tool,
                            {makeToolPose(pts[k], toolAxis),
                             makeToolPose(pts[k + 1], toolAxis)}});
                    }
                    return pts.size() > 1 ? pts.size() - 1 : 0;
                }
                out.push_back(BatchOperation{
                    profile, tool,
                    {makeToolPose(move.start, toolAxis),
                     makeToolPose(move.end, toolAxis)}});
                return 1;
            };

            std::size_t processed = 0;
            std::size_t applied = 0;
            std::size_t chords = 0;
            double simSeconds = 0.0;
            double rebuildSeconds = 0.0;
            double nextPreviewPercent = previewStep;
            std::vector<BatchOperation> ops;
            constexpr std::size_t kMovesPerBatch = 32;

            auto applyOps = [&]() -> bool {
                if (ops.empty()) return true;
                const Clock::time_point t0 = Clock::now();
                const BatchSweepResult br = batch.apply(model, ops, pool, &chunks);
                simSeconds += secondsSince(t0);
                ops.clear();
                if (!br.ok) {
                    summary.message = br.message;
                    return false;
                }
                return true;
            };

            for (std::size_t mi = 0; mi < totalBlocks; ++mi) {
                if (callbacks.cancelled && callbacks.cancelled()) {
                    summary.cancelled = true;
                    return summary;
                }
                const NcMove& move = program.moves[mi];
                const bool rapidAboveStock =
                    move.kind == NcMoveKind::Rapid &&
                    std::min(move.start.z, move.end.z) > stockTop + 1e-9;
                if (rapidAboveStock ||
                    (!job.includeRapids && move.kind == NcMoveKind::Rapid)) {
                    ++summary.skippedRapids;
                } else {
                    chords += appendOps(move, ops);
                    ++applied;
                }
                processed = mi + 1;
                const int percent = static_cast<int>(
                    100.0 * static_cast<double>(processed) /
                    static_cast<double>(totalBlocks));
                if (callbacks.onProgress)
                    callbacks.onProgress({processed, totalBlocks, percent});
                if (callbacks.onToolPose) callbacks.onToolPose(makeToolPose(move.end, toolAxis));

                const bool previewDue =
                    (processed < totalBlocks && percent >= nextPreviewPercent) ||
                    processed == totalBlocks;
                if (ops.size() >= kMovesPerBatch && !previewDue) {
                    if (!applyOps()) return summary;
                }
                if (previewDue) {
                    if (!applyOps()) return summary;
                    const Clock::time_point tRebuild = Clock::now();
                    rebuildDirtyParallel(model, chunks, visible);
                    rebuildSeconds += secondsSince(tRebuild);
                    if (!emitPreview({processed, totalBlocks, percent}, false)) {
                        summary.cancelled = true;
                        return summary;
                    }
                    while (nextPreviewPercent <= static_cast<double>(percent))
                        nextPreviewPercent += previewStep;
                }
            }

            summary.simulationSeconds = simSeconds;
            summary.rebuildSeconds = rebuildSeconds;
            summary.totalBlocks = totalBlocks;
            summary.processedBlocks = processed;
            summary.appliedMoves = applied;
            summary.arcChords = chords;
            summary.finalChunks = visible.size();
            if (job.retainFinalMesh) summary.finalMesh = mergeVisible(visible);
            if (job.retainStock) summary.stock = std::move(model);
            summary.ok = true;
            return summary;
        }

        std::size_t processed = 0;
        std::uint64_t segmentId = 0;
        double rebuildSeconds = 0.0;
        const Clock::time_point tSim = Clock::now();

        for (std::size_t i = 0; i < totalBlocks; ++i) {
            if (callbacks.cancelled && callbacks.cancelled()) {
                summary.cancelled = true;
                return summary;
            }

            const NcMove& move = program.moves[i];
            const ToolPose startPose = makeToolPose(move.start, toolAxis);
            const ToolPose endPose = makeToolPose(move.end, toolAxis);

            auto applyResult = [&](const MotionSegmentResult& r) {
                ++summary.processCalls;
                summary.poseSamples += r.stats.poseCount;
                for (int a = 0; a < 3; ++a) {
                    if (r.stats.gpuPath[a]) ++summary.gpuAxisCalls;
                    if (r.stats.fallback[a]) ++summary.fallbackAxisCalls;
                    summary.samplingSeconds[a] += r.stats.samplingMs[a] / 1000.0;
                }
                summary.interpSeconds += r.stats.interpolateMs / 1000.0;
                summary.validateSeconds += r.stats.validateMs / 1000.0;
                summary.booleanSeconds += r.stats.booleanMs / 1000.0;
                summary.chunkMarkSeconds += r.stats.chunkMarkMs / 1000.0;

                if (r.status == MotionSegmentStatus::Applied) {
                    ++summary.appliedMoves;
                    if (!r.changedRays.empty())
                        chunks.markDirty(model, r.changedRays, model.version);
                } else if (r.status == MotionSegmentStatus::NoInteraction) {
                    ++summary.appliedMoves;
                } else {
                    ++summary.rejectedMoves;
                    if (summary.message.empty()) summary.message = r.message;
                }
            };

            const bool rapidAboveStock =
                move.kind == NcMoveKind::Rapid &&
                std::min(move.start.z, move.end.z) > stockTop + 1e-9;
            if (rapidAboveStock || (!job.includeRapids && move.kind == NcMoveKind::Rapid)) {
                ++summary.skippedRapids;
            } else if (move.kind == NcMoveKind::Arc) {
                const std::vector<Vec3> points = flattenArc(move, flatten);
                for (std::size_t k = 0; k + 1 < points.size(); ++k) {
                    if (callbacks.cancelled && callbacks.cancelled()) {
                        summary.cancelled = true;
                        return summary;
                    }
                    const MotionSegmentResult r = proc.process(
                        model, profile, tool, makeToolPose(points[k], toolAxis),
                        makeToolPose(points[k + 1], toolAxis), ++segmentId, nullptr);
                    ++summary.arcChords;
                    applyResult(r);
                }
            } else {
                const MotionSegmentResult r =
                    proc.process(model, profile, tool, startPose, endPose, ++segmentId,
                                 nullptr);
                applyResult(r);
            }

            processed = i + 1;
            summary.processedBlocks = processed;
            const int percent =
                static_cast<int>(100.0 * static_cast<double>(processed) /
                                 static_cast<double>(totalBlocks));
            if (callbacks.onProgress)
                callbacks.onProgress({processed, totalBlocks, percent});
            if (callbacks.onToolPose) callbacks.onToolPose(endPose);

            if (processed < totalBlocks && percent >= nextPreviewPercent) {
                const Clock::time_point tRebuild = Clock::now();
                rebuildDirtyParallel(model, chunks, visible);
                rebuildSeconds += secondsSince(tRebuild);
                if (!emitPreview({processed, totalBlocks, percent},
                                 percent == 0)) {
                    summary.cancelled = true;
                    return summary;
                }
                while (nextPreviewPercent <= static_cast<double>(percent))
                    nextPreviewPercent += previewStep;
            }
        }

        summary.simulationSeconds = secondsSince(tSim) - rebuildSeconds;

        if (callbacks.cancelled && callbacks.cancelled()) {
            summary.cancelled = true;
            return summary;
        }

        // ---- 4. 最终重建与预览 ----
        status(callbacks, "重建最终网格…");
        const Clock::time_point tFinal = Clock::now();
        rebuildDirtyParallel(model, chunks, visible);
        rebuildSeconds += secondsSince(tFinal);
        summary.rebuildSeconds = rebuildSeconds;
        summary.finalChunks = visible.size();
        emitPreview({processed, totalBlocks, 100}, false);
        if (job.retainFinalMesh) summary.finalMesh = mergeVisible(visible);
        if (job.retainStock) summary.stock = std::move(model);

        summary.ok = true;
        return summary;
    } catch (const std::exception& e) {
        summary.ok = false;
        summary.message = std::string("仿真异常：") + e.what();
        return summary;
    } catch (...) {
        summary.ok = false;
        summary.message = "仿真异常：未知错误";
        return summary;
    }
}

} // namespace camx::sim
