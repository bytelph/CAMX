#include "Sim/Demo/nc_milling_demo.h"

#include "Nc/nc_dialect.h"
#include "Sim/Chunk/async_chunk_builder.h"
#include "Sim/Chunk/chunk_manager.h"
#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Chunk/chunk_snapshot.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Common/task_pool.h"
#include "Sim/Export/export_mesh_capture.h"
#include "Sim/NC/nc_program.h"
#include "Sim/NC/tool_pose_interpolator.h"
#include "Sim/Pipeline/motion_segment_processor.h"
#include "Sim/Render/chunk_edge_stitch.h"
#include "Sim/Render/stock_display_mesh.h"
#include "Sim/Stock/mesh_stock.h"
#include "Sim/Stock/stl_reader.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"
#include "Sim/ZMap/zmap_model.h"
#include "Sim/ZMap/zmap_surface.h"
#include "Sim/ZMap/zmap_sweep.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <map>
#include <set>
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

template <typename Model>
std::size_t rebuildDirtyParallel(const Model& model, ChunkManager& chunks,
                                 std::map<ChunkCoord, ChunkMesh>& visible,
                                 const Vec3& chunkOrigin, double chunkSize) {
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
    std::vector<ChunkCoord> rebuilt;
    rebuilt.reserve(reqs.size());
    auto publishOne = [&](ChunkBuildOutput& out) {
        ++collected;
        if (!out.ok) {
            chunks.markFailed(out.coord);
            return;
        }
        const PublishResult pr = chunks.publish(out.coord, out.mesh, out.sourceVersion);
        if (pr == PublishResult::Accepted) {
            visible[out.coord] = std::move(out.mesh);
            rebuilt.push_back(out.coord);
        }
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
    // 重建密网格块与相邻初始毛坯块(2 三角形大面片)共享块边界时插入邻块顶点，
    // 消除 T 型接缝/锯齿/漏洞。
    stitchStockChunkBoundaries(visible, rebuilt, chunkOrigin, chunkSize);
    return collected;
}

void status(const NcMillingCallbacks& cb, const std::string& text) {
    if (cb.onStatus) cb.onStatus(text);
}

// D/L/R 参数 → 回转刀具母线：R=0 平底刀；R=D/2 球头刀；中间为圆柱下端圆角刀。
ToolProfile makeNcToolProfile(const NcToolSpec& spec) {
    const double radius = spec.diameter * 0.5;
    const double r = std::clamp(spec.cornerRadius, 0.0, radius);
    if (r <= 1e-9) return makeFlatEndProfile(spec.diameter, spec.length);
    if (r >= radius - 1e-9) return makeBallEndProfile(spec.diameter, spec.length);
    return makeCornerRadiusProfile(spec.diameter, r, spec.length);
}

bool validToolSpec(const NcToolSpec& spec) {
    return spec.diameter > 0.0 && spec.length > 0.0 &&
           spec.cornerRadius >= 0.0 &&
           spec.cornerRadius <= spec.diameter * 0.5 + 1e-9;
}

NcToolSpec toolSpecFor(const NcMillingJob& job, int toolId) {
    const auto it = job.tools.find(toolId);
    if (it != job.tools.end()) return it->second;
    NcToolSpec spec;
    spec.diameter = job.toolDiameter;
    spec.length = job.toolLength;
    spec.cornerRadius = job.toolCornerRadius;
    return spec;
}

struct NcToolRuntime {
    NcToolSpec spec;
    ToolProfile profile;
    ToolMesh toolMesh;
};

// 按 NC 实际用到的 T 号构建刀具表（每个刀号只建一次）。
std::map<int, NcToolRuntime> buildToolRuntimes(const NcMillingJob& job,
                                               const NcProgram& program,
                                               std::size_t totalBlocks,
                                               double dexelStep) {
    std::set<int> used;
    for (std::size_t i = 0; i < totalBlocks && i < program.moves.size(); ++i)
        used.insert(program.moves[i].tool);
    if (used.empty()) used.insert(1);
    std::map<int, NcToolRuntime> out;
    for (int id : used) {
        NcToolRuntime rt;
        rt.spec = toolSpecFor(job, id);
        rt.profile = makeNcToolProfile(rt.spec);
        rt.toolMesh = revolveProfileWithTolerance(
            rt.profile, std::clamp(dexelStep * 0.02, 0.005, 0.05));
        out.emplace(id, std::move(rt));
    }
    return out;
}

double minUsedToolDiameter(const std::map<int, NcToolRuntime>& tools) {
    double minD = 1e300;
    for (const auto& kv : tools) minD = std::min(minD, kv.second.spec.diameter);
    return std::isfinite(minD) ? minD : 33.0;
}

} // namespace

NcMillingSummary runNcMillingJob(const NcMillingJob& jobIn,
                                 const NcMillingCallbacks& callbacks) {
    NcMillingJob job = jobIn;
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
        if (!validToolSpec(NcToolSpec{job.toolDiameter, job.toolLength,
                                      job.toolCornerRadius})) {
            summary.message = "刀具参数非法（需满足 D>0、L>0、0 ≤ R ≤ D/2）";
            return summary;
        }
        for (const auto& kv : job.tools) {
            if (!validToolSpec(kv.second)) {
                summary.message = "T" + std::to_string(kv.first) +
                                  " 刀具参数非法（需满足 D>0、L>0、0 ≤ R ≤ D/2）";
                return summary;
            }
        }

        // ---- 1. 解析 NC(多方言解析模块自动识别:标准 G 代码 / 海德汉等)----
        status(callbacks, "解析 NC 程序…");
        const camx::nc::Program ncProgram =
            camx::nc::DialectRegistry::instance().parseFile(job.ncPath);
        NcProgram program;
        if (!ncProgram.ok) {
            program.ok = false;
            program.error = ncProgram.error;
        } else {
            program = ncProgramFromNc(ncProgram, job.maxNcLines);
        }
        if (!program.ok) {
            summary.message = program.error;
            return summary;
        }
        if (program.hasRotaryMotion) {
            summary.message = "NC 包含非零旋转轴（A/B/C），本三轴材料去除路径不支持；"
                              "多轴/五轴程序请使用机床仿真";
            return summary;
        }
        std::size_t totalBlocks = program.moves.size();
        if (job.maxBlocks > 0) totalBlocks = std::min(totalBlocks, job.maxBlocks);
        if (totalBlocks == 0) {
            summary.message = "NC 中没有可仿真的运动段";
            return summary;
        }
        summary.totalBlocks = totalBlocks;
        // 仿真计算与视图更新解耦：每帧 8 ms 预算处理尽量多 NC 块，帧末统一重建一次。
        constexpr double kFrameBudgetMs = 8.0;

        // ---- 2. 读取 STL 并装料（三轴 Z-MAP 高度场）----
        status(callbacks, "读取毛坯 STL…");
        const StlReadResult stl = readStlFile(job.blankStlPath);
        if (!stl.ok) {
            summary.message = stl.error;
            return summary;
        }
        if (callbacks.onStockMesh) callbacks.onStockMesh(stl.mesh);
        if (job.adaptGridToSmallTool) {
            double minD = 1e300;
            for (std::size_t i = 0; i < totalBlocks && i < program.moves.size(); ++i)
                minD = std::min(minD, toolSpecFor(job, program.moves[i].tool).diameter);
            if (std::isfinite(minD) && minD > 0.0) {
                const double cand = std::clamp(minD / 10.0, 0.05, job.dexelStep);
                if (cand < job.dexelStep - 1e-12) {
                    const Aabb b = stl.mesh.boundingBox();
                    const double nx = (b.max.x - b.min.x) / cand + 1.0;
                    const double ny = (b.max.y - b.min.y) / cand + 1.0;
                    if (nx > 0.0 && ny > 0.0 && nx * ny <= job.maxAdaptiveGridNodes)
                        job.dexelStep = cand;
                }
            }
        }
        summary.effectiveDexelStep = job.dexelStep;

        if (job.dataModel == SimulationModelKind::TriDexel) {
            // ---- Tri-Dexel 三轴分支（用户在下拉框选择 Tri-Dexel）----
            status(callbacks, "生成 Tri-Dexel 毛坯…");
            const Clock::time_point tStockTri = Clock::now();
            MeshStockResult stockResult = makeStockFromMesh(stl.mesh, job.dexelStep);
            summary.stockBuildSeconds = secondsSince(tStockTri);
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
            summary.exportChunkOrigin = stockAabb.min;
            summary.exportChunkSize = job.chunkSize;
            summary.exportLayoutBounds = stockAabb;
            summary.exportTwoPointFiveAxis = false;
            ChunkManager chunks(ChunkManagerConfig{stockAabb.min, job.chunkSize, 1},
                                GeometryTolerance{});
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
                const auto initial =
                    std::make_shared<const TriMesh>(mergeVisible(visible));
                if (!callbacks.onPreview({0, totalBlocks, 0}, initial)) {
                    summary.cancelled = true;
                    return summary;
                }
            }
            if (callbacks.cancelled && callbacks.cancelled()) {
                summary.cancelled = true;
                return summary;
            }
            // 首帧毛坯直显后开启显示侧修棱（只作用于显示页，不改 Tri-Dexel 真值）。
            pageBuilder.setChunkSize(job.chunkSize);
            pageBuilder.setStockReferenceMesh(stl.mesh);

            std::map<int, NcToolRuntime> tools =
                buildToolRuntimes(job, program, totalBlocks, job.dexelStep);
            int activeTool = program.moves.empty() ? tools.begin()->first
                                                   : program.moves.front().tool;
            const NcToolRuntime& firstToolRt = tools.at(activeTool);
            summary.toolMesh = firstToolRt.toolMesh.mesh;
            if (callbacks.onToolMesh) callbacks.onToolMesh(firstToolRt.toolMesh.mesh);

            const Vec3 toolAxis{0.0, 0.0, 1.0};
            if (callbacks.onToolPose && !program.moves.empty())
                callbacks.onToolPose(
                    makeToolPose(program.moves.front().start, toolAxis));

            const double minToolDiameter = minUsedToolDiameter(tools);
            const InterpolationConfig adaptiveInterp = adaptiveInterpolationForTool(
                minToolDiameter * 0.5, std::max(0.02, job.dexelStep * 0.1),
                std::min(8.0, minToolDiameter * 0.25), 0.05);
            MotionSegmentOptions options;
            options.interpolation = adaptiveInterp;
            options.useGpu = true;
            options.preferAnalyticCorrection = true;
            options.sweepGeometry = SweepGeometry::Discrete;
            options.roiFastPath = true;

            const unsigned hc = std::max(1u, std::thread::hardware_concurrency());
            TaskPool pool(hc > 1 ? hc - 1 : 1, 64);
            MotionSegmentProcessor proc(GeometryTolerance{}, options, &pool);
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

            auto emitPreview = [&](const NcMillingProgress& p, bool fit) -> bool {
                if (callbacks.onPreviewPages)
                    return callbacks.onPreviewPages(p, pageBuilder.build(visible, fit));
                if (!callbacks.onPreview) return true;
                const auto mesh = std::make_shared<const TriMesh>(mergeVisible(visible));
                return callbacks.onPreview(p, mesh);
            };

            std::size_t processed = 0;
            std::uint64_t segmentId = 0;
            double simSeconds = 0.0;
            double rebuildSeconds = 0.0;
            auto returnCancelled = [&]() -> NcMillingSummary {
                summary.cancelled = true;
                summary.processedBlocks = processed;
                summary.simulationSeconds = simSeconds;
                summary.rebuildSeconds = rebuildSeconds;
                return summary;
            };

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
                if (r.status == MotionSegmentStatus::Applied ||
                    r.status == MotionSegmentStatus::NoInteraction) {
                    ++summary.appliedMoves;
                } else {
                    ++summary.rejectedMoves;
                    if (summary.message.empty()) summary.message = r.message;
                }
            };

            // 只看结果：过程中不重建/刷新网格，仅在全部运动完成后重建并刷新一次。
            std::size_t i = 0;
            while (i < totalBlocks) {
                if (callbacks.cancelled && callbacks.cancelled())
                    return returnCancelled();
                const Clock::time_point frameStart = Clock::now();
                const std::size_t frameFirst = i;
                // 8 ms 预算内尽量多扫掠 Tri-Dexel 射线；帧末统一重建一次 dirty Chunk。
                while (i < totalBlocks) {
                    if (i > frameFirst) {
                        const double elapsedMs =
                            std::chrono::duration<double, std::milli>(Clock::now() -
                                                                     frameStart)
                                .count();
                        if (elapsedMs >= kFrameBudgetMs) break;
                    }
                    if (callbacks.cancelled && callbacks.cancelled())
                        return returnCancelled();
                    const NcMove& move = program.moves[i];
                    const auto toolIt = tools.find(move.tool);
                    const NcToolRuntime& rt =
                        toolIt != tools.end() ? toolIt->second : firstToolRt;
                    if (move.tool != activeTool) {
                        activeTool = move.tool;
                        if (callbacks.onToolMesh)
                            callbacks.onToolMesh(rt.toolMesh.mesh);
                    }
                    const ToolPose startPose = makeToolPose(move.start, toolAxis);
                    const ToolPose endPose = makeToolPose(move.end, toolAxis);
                    const bool rapidAboveStock =
                        move.kind == NcMoveKind::Rapid &&
                        std::min(move.start.z, move.end.z) > stockTop + 1e-9;
                    if (rapidAboveStock ||
                        (!job.includeRapids && move.kind == NcMoveKind::Rapid)) {
                        ++summary.skippedRapids;
                    } else if (move.kind == NcMoveKind::Arc) {
                        const std::vector<Vec3> points = flattenArc(move, flatten);
                        for (std::size_t k = 0; k + 1 < points.size(); ++k) {
                            if (callbacks.cancelled && callbacks.cancelled())
                                return returnCancelled();
                            const Clock::time_point t0 = Clock::now();
                            const MotionSegmentResult r = proc.process(
                                model, rt.profile, rt.toolMesh,
                                makeToolPose(points[k], toolAxis),
                                makeToolPose(points[k + 1], toolAxis), ++segmentId,
                                &chunks);
                            simSeconds += secondsSince(t0);
                            ++summary.arcChords;
                            applyResult(r);
                        }
                    } else {
                        const Clock::time_point t0 = Clock::now();
                        const MotionSegmentResult r = proc.process(
                            model, rt.profile, rt.toolMesh, startPose, endPose,
                            ++segmentId, &chunks);
                        simSeconds += secondsSince(t0);
                        applyResult(r);
                    }
                    ++i;
                    processed = i;
                    summary.processedBlocks = processed;
                    const int percent =
                        static_cast<int>(100.0 * static_cast<double>(processed) /
                                         static_cast<double>(totalBlocks));
                    if (callbacks.onProgress)
                        callbacks.onProgress({processed, totalBlocks, percent});
                    if (callbacks.onToolPose) callbacks.onToolPose(endPose);
                }
                const bool frameUpdate =
                    !job.finalOnlyBatch && i < totalBlocks && i > frameFirst;
                if (frameUpdate) {
                    const Clock::time_point tRebuild = Clock::now();
                    rebuildDirtyParallel(model, chunks, visible, stockAabb.min,
                                         job.chunkSize);
                    rebuildSeconds += secondsSince(tRebuild);
                    const int percent =
                        static_cast<int>(100.0 * static_cast<double>(processed) /
                                         static_cast<double>(totalBlocks));
                    if (!emitPreview({processed, totalBlocks, percent}, false))
                        return returnCancelled();
                }
            }
            if (callbacks.cancelled && callbacks.cancelled())
                return returnCancelled();

            status(callbacks, "重建最终网格…");
            const Clock::time_point tFinal = Clock::now();
            rebuildDirtyParallel(model, chunks, visible, stockAabb.min, job.chunkSize);
            rebuildSeconds += secondsSince(tFinal);
            emitPreview({processed, totalBlocks, 100}, false);

            summary.simulationSeconds = simSeconds;
            summary.rebuildSeconds = rebuildSeconds;
            summary.finalChunks = visible.size();
            summary.processedBlocks = processed;
            if (job.retainFinalMesh) summary.finalMesh = mergeVisible(visible);
            if (job.buildExportMesh) summary.exportMesh = reconstructTriDexelExportMesh(model);
            if (job.retainStock) summary.triDexelStock = std::move(model);
            if (job.buildDisplayChunks) summary.displayChunks = std::move(visible);
            summary.ok = true;
            return summary;
        }

        status(callbacks, "生成 Z-MAP 毛坯…");
        const Clock::time_point tStock = Clock::now();
        ZMapStockResult stockResult = makeZMapStockFromMesh(stl.mesh, job.dexelStep);
        summary.stockBuildSeconds = secondsSince(tStock);
        if (!stockResult.ok) {
            summary.message = stockResult.error;
            return summary;
        }
        ZMapModel model = std::move(stockResult.model);
        const Aabb stockAabb = model.bounds();
        if (stockAabb.empty()) {
            summary.message = "毛坯包围盒为空";
            return summary;
        }
        summary.exportChunkOrigin = stockAabb.min;
        summary.exportChunkSize = job.chunkSize;
        summary.exportLayoutBounds = stockAabb;
        summary.exportTwoPointFiveAxis = true;
        ChunkManager chunks(ChunkManagerConfig{stockAabb.min, job.chunkSize, 1},
                            GeometryTolerance{});
        // 未切削区域直接用毛坯 STL 直显（2.5D XY tile 键）。
        std::map<ChunkCoord, ChunkMesh> visible =
            buildStockTileMeshes(stl.mesh, stockAabb, job.chunkSize);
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

        // ---- 3. 刀具与 Z-MAP 扫掠处理器（支持 T1/T2 多刀换刀）----
        std::map<int, NcToolRuntime> tools =
            buildToolRuntimes(job, program, totalBlocks, job.dexelStep);
        int activeTool = program.moves.empty() ? tools.begin()->first
                                               : program.moves.front().tool;
        const NcToolRuntime& firstToolRt = tools.at(activeTool);
        summary.toolMesh = firstToolRt.toolMesh.mesh;
        if (callbacks.onToolMesh) callbacks.onToolMesh(firstToolRt.toolMesh.mesh);

        const Vec3 toolAxis{0.0, 0.0, 1.0};
        if (callbacks.onToolPose && !program.moves.empty())
            callbacks.onToolPose(makeToolPose(program.moves.front().start, toolAxis));

        const unsigned hc = std::max(1u, std::thread::hardware_concurrency());
        TaskPool pool(hc > 1 ? hc - 1 : 1, 64);
        ZMapSweepProcessor proc(&pool);
        summary.gpuAvailable = false; // 三轴 Z-MAP 由 CPU 高度场解析扫掠

        ArcFlattenOptions flatten;
        flatten.sagittaTolerance = job.arcSagittaTolerance > 0.0
                                       ? job.arcSagittaTolerance
                                       : std::max(0.05, job.dexelStep * 0.5);
        flatten.maxAngleRad = 3.14159265358979323846 / 180.0 *
                              std::clamp(job.arcMaxAngleDeg, 0.1, 90.0);

        const double stockTop = stockAabb.max.z;
        // 帧末统一重建一次 dirty tile 并回调一次预览（一帧可跨大量 NC 运动块）。

        auto emitPreview = [&](const NcMillingProgress& p, bool fit) -> bool {
            if (callbacks.onPreviewPages) {
                return callbacks.onPreviewPages(p, pageBuilder.build(visible, fit));
            }
            if (!callbacks.onPreview) return true;
            const auto mesh = std::make_shared<const TriMesh>(mergeVisible(visible));
            return callbacks.onPreview(p, mesh);
        };

        std::size_t processed = 0;
        std::uint64_t segmentId = 0;
        std::size_t applied = 0;
        std::size_t chords = 0;
        double simSeconds = 0.0;
        double rebuildSeconds = 0.0;

        auto applySegment = [&](const ToolProfile& profile, const ToolPose& startPose,
                                const ToolPose& endPose) {
            const Clock::time_point t0 = Clock::now();
            const ZMapSweepResult r = proc.process(model, profile, startPose, endPose,
                                                   ++segmentId);
            const double dt = secondsSince(t0);
            simSeconds += dt;
            summary.booleanSeconds += dt;
            ++summary.processCalls;
            summary.poseSamples += 1;
            if (r.status == ZMapSweepStatus::Applied) {
                ++applied;
                if (r.changedCells > 0) {
                    const Clock::time_point tMark = Clock::now();
                    chunks.markDirtyZMap(r.changedRegion, model.version);
                    summary.chunkMarkSeconds += secondsSince(tMark);
                }
            } else if (r.status == ZMapSweepStatus::NoInteraction) {
                ++applied;
            } else {
                ++summary.rejectedMoves;
                if (summary.message.empty())
                    summary.message = r.message.empty() ? "Z-MAP 扫掠失败" : r.message;
            }
        };

        auto returnCancelled = [&]() -> NcMillingSummary {
            summary.cancelled = true;
            summary.processedBlocks = processed;
            summary.appliedMoves = applied;
            summary.arcChords = chords;
            summary.simulationSeconds = simSeconds;
            summary.rebuildSeconds = rebuildSeconds;
            return summary;
        };

        // 只看结果：过程中不重建/刷新网格，仅在全部运动完成后重建并刷新一次。
        std::size_t i = 0;
        while (i < totalBlocks) {
            if (callbacks.cancelled && callbacks.cancelled())
                return returnCancelled();
            const Clock::time_point frameStart = Clock::now();
            const std::size_t frameFirst = i;
            // 本帧 8 ms 预算内尽量多处理 NC 运动块：只改写 Z-MAP 高度并标记 dirty。
            while (i < totalBlocks) {
                if (i > frameFirst) {
                    const double elapsedMs =
                        std::chrono::duration<double, std::milli>(Clock::now() - frameStart)
                            .count();
                    if (elapsedMs >= kFrameBudgetMs) break;
                }
                if (callbacks.cancelled && callbacks.cancelled())
                    return returnCancelled();
                const NcMove& move = program.moves[i];
                const auto toolIt = tools.find(move.tool);
                const NcToolRuntime& rt =
                    toolIt != tools.end() ? toolIt->second : firstToolRt;
                if (move.tool != activeTool) {
                    activeTool = move.tool;
                    if (callbacks.onToolMesh) callbacks.onToolMesh(rt.toolMesh.mesh);
                }
                const ToolPose startPose = makeToolPose(move.start, toolAxis);
                const ToolPose endPose = makeToolPose(move.end, toolAxis);
                const bool rapidAboveStock =
                    move.kind == NcMoveKind::Rapid &&
                    std::min(move.start.z, move.end.z) > stockTop + 1e-9;
                if (rapidAboveStock ||
                    (!job.includeRapids && move.kind == NcMoveKind::Rapid)) {
                    ++summary.skippedRapids;
                } else if (move.kind == NcMoveKind::Arc) {
                    const std::vector<Vec3> points = flattenArc(move, flatten);
                    for (std::size_t k = 0; k + 1 < points.size(); ++k) {
                        if (callbacks.cancelled && callbacks.cancelled())
                            return returnCancelled();
                        applySegment(rt.profile, makeToolPose(points[k], toolAxis),
                                     makeToolPose(points[k + 1], toolAxis));
                        ++chords;
                    }
                } else {
                    applySegment(rt.profile, startPose, endPose);
                }
                ++i;
                processed = i;
                summary.processedBlocks = processed;
                const int percent =
                    static_cast<int>(100.0 * static_cast<double>(processed) /
                                     static_cast<double>(totalBlocks));
                if (callbacks.onProgress)
                    callbacks.onProgress({processed, totalBlocks, percent});
                if (callbacks.onToolPose) callbacks.onToolPose(endPose);
            }

            // 帧末：动画模式最多重建一次 dirty tile、最多刷新一次视图；
            // 只看结果模式跳过所有中间重建/刷新，收尾时统一提交最终网格。
            const bool frameUpdate =
                !job.finalOnlyBatch && i < totalBlocks && i > frameFirst;
            if (frameUpdate) {
                const Clock::time_point tRebuild = Clock::now();
                rebuildDirtyParallel(model, chunks, visible, stockAabb.min,
                                     job.chunkSize);
                rebuildSeconds += secondsSince(tRebuild);
                const int percent =
                    static_cast<int>(100.0 * static_cast<double>(processed) /
                                     static_cast<double>(totalBlocks));
                if (!emitPreview({processed, totalBlocks, percent}, false))
                    return returnCancelled();
            }
        }

        if (callbacks.cancelled && callbacks.cancelled())
            return returnCancelled();

        // ---- 4. 最终重建与预览（收尾帧）----
        status(callbacks, "重建最终网格…");
        const Clock::time_point tFinal = Clock::now();
        rebuildDirtyParallel(model, chunks, visible, stockAabb.min, job.chunkSize);
        rebuildSeconds += secondsSince(tFinal);

        emitPreview({processed, totalBlocks, 100}, false);
        if (job.retainFinalMesh) summary.finalMesh = mergeVisible(visible);
        if (job.buildExportMesh) summary.exportMesh = reconstructZMapExportMesh(model);
        if (job.retainStock) summary.stock = std::move(model);

        summary.simulationSeconds = simSeconds;
        summary.rebuildSeconds = rebuildSeconds;
        summary.finalChunks = visible.size();
        summary.processedBlocks = processed;
        summary.appliedMoves = applied;
        summary.arcChords = chords;
        if (job.buildDisplayChunks) summary.displayChunks = std::move(visible);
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
