#include "Sim/Machine/machine_cutting.h"

#include "Sim/Chunk/async_chunk_builder.h"
#include "Sim/Chunk/chunk_manager.h"
#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Chunk/chunk_snapshot.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Common/task_pool.h"
#include "Sim/Pipeline/motion_segment_processor.h"
#include "Sim/Render/chunk_edge_stitch.h"
#include "Sim/Render/stock_display_mesh.h"
#include "Sim/Stock/mesh_stock.h"
#include "Sim/Tool/revolved_profile.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"
#include "Sim/ZMap/zmap_model.h"
#include "Sim/ZMap/zmap_sweep.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <map>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

namespace camx::sim {

namespace {

using Clock = std::chrono::steady_clock;

constexpr double kFrameBudgetMs = 8.0;

bool validToolSpec(const MachineCutToolSpec& spec) {
    return spec.diameter > 0.0 && spec.length > 0.0 &&
           std::isfinite(spec.diameter) && std::isfinite(spec.length) &&
           std::isfinite(spec.cornerRadius) && spec.cornerRadius >= 0.0 &&
           spec.cornerRadius <= spec.diameter * 0.5 + 1e-9;
}

ToolProfile makeToolProfile(const MachineCutToolSpec& spec) {
    const double radius = spec.diameter * 0.5;
    const double r = std::clamp(spec.cornerRadius, 0.0, radius);
    if (r <= 1e-9) return makeFlatEndProfile(spec.diameter, spec.length);
    if (r >= radius - 1e-9) return makeBallEndProfile(spec.diameter, spec.length);
    return makeCornerRadiusProfile(spec.diameter, r, spec.length);
}

struct ToolRuntime {
    ToolProfile profile;
    ToolMesh mesh;
};

bool isVerticalZ(const ToolPose& pose, double eps = 1e-6) {
    const Vec3 a = pose.toolAxis.normalized();
    return std::fabs(a.x) <= eps && std::fabs(a.y) <= eps && a.z > 0.0;
}

template <typename Model>
void rebuildDirtyParallel(const Model& model, ChunkManager& chunks,
                          std::map<ChunkCoord, ChunkMesh>& visible,
                          const Vec3& chunkOrigin, double chunkSize) {
    const std::vector<ChunkRebuildRequest> reqs = chunks.consumeDirtyChunks();
    if (reqs.empty()) return;
    const unsigned hc = std::max(1u, std::thread::hardware_concurrency());
    const int workers = static_cast<int>(std::max(1u, std::min<unsigned>(16u, hc - 1)));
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
            return;
        }
        for (ChunkBuildOutput& out : builder.tryCollect()) publishOne(out);
    }
    while (collected < reqs.size())
        for (ChunkBuildOutput& out : builder.waitCollect(50)) publishOne(out);
    stitchStockChunkBoundaries(visible, rebuilt, chunkOrigin, chunkSize);
}

void status(const MachineCuttingCallbacks& cb, const std::string& text) {
    if (cb.onStatus) cb.onStatus(text);
}

int stepForSegment(const MachineCuttingJob& job, std::size_t index) {
    if (index < job.segmentSamples.size()) return job.segmentSamples[index];
    return static_cast<int>(index) + 1;
}

int totalStepsForJob(const MachineCuttingJob& job) {
    if (job.totalSamples > 0) return std::max(1, job.totalSamples - 1);
    if (!job.segmentSamples.empty()) {
        int mx = 1;
        for (int s : job.segmentSamples) mx = std::max(mx, s);
        return mx;
    }
    return std::max(1, static_cast<int>(job.segments.size()));
}

int percentFor(int step, int total) {
    if (total <= 0) return 0;
    return std::clamp(static_cast<int>(100.0 * static_cast<double>(step) /
                                       static_cast<double>(total)),
                      0, 100);
}

} // namespace

MachineCuttingSummary runMachineCuttingJob(const MachineCuttingJob& jobIn,
                                           const MachineCuttingCallbacks& callbacks) {
    MachineCuttingJob job = jobIn;
    MachineCuttingSummary summary;
    try {
        if (!job.stockMesh || job.stockMesh->vertices.empty() ||
            job.stockMesh->triangles.empty()) {
            summary.message = "毛坯网格为空";
            return summary;
        }
        if (job.segments.empty()) {
            summary.message = "没有可仿真的切削运动段";
            return summary;
        }
        if (!(job.dexelStep > 0.0) || !std::isfinite(job.dexelStep) || !(job.chunkSize > 0.0)) {
            summary.message = "仿真参数非法（步长/Chunk 必须为正）";
            return summary;
        }
        for (const MachineCutSegment& seg : job.segments) {
            if (!validToolSpec(seg.tool)) {
                summary.message = "刀具参数非法（需满足 D>0、L>0、0 ≤ R ≤ D/2）";
                return summary;
            }
        }

        const int totalSteps = totalStepsForJob(job);
        summary.totalSegments = job.segments.size();
        summary.effectiveDexelStep = job.dexelStep;

        // 数据模型：三轴默认 Z-MAP；只要任一位姿非竖直 +Z 或用户选 Tri-Dexel，
        // 都走 Tri-Dexel（与普通仿真五轴/多轴策略一致）。
        bool allVertical = job.dataModel != SimulationModelKind::TriDexel;
        if (allVertical) {
            for (const MachineCutSegment& seg : job.segments) {
                if (!isVerticalZ(seg.start) || !isVerticalZ(seg.end)) {
                    allVertical = false;
                    break;
                }
            }
        }
        const bool useTriDexel = !allVertical;
        summary.usedTriDexel = useTriDexel;

        // 工具运行时缓存（按 D/L/R 去重）。
        std::map<std::tuple<double, double, double>, ToolRuntime> tools;
        auto toolFor = [&](const MachineCutToolSpec& spec) -> const ToolRuntime& {
            const auto key = std::make_tuple(spec.diameter, spec.length, spec.cornerRadius);
            auto it = tools.find(key);
            if (it != tools.end()) return it->second;
            ToolRuntime rt;
            rt.profile = makeToolProfile(spec);
            rt.mesh = revolveProfileWithTolerance(rt.profile, 0.005);
            return tools.emplace(key, std::move(rt)).first->second;
        };

        auto cancelled = [&]() {
            return callbacks.cancelled && callbacks.cancelled();
        };

        if (useTriDexel) {
            // ---- Tri-Dexel 分支 ----
            status(callbacks, "生成 Tri-Dexel 毛坯…");
            MeshStockResult stockResult = makeStockFromMesh(*job.stockMesh, job.dexelStep);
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
            summary.stockBounds = stockAabb;
            summary.exportChunkOrigin = stockAabb.min;
            summary.exportChunkSize = job.chunkSize;
            summary.exportLayoutBounds = stockAabb;
            summary.exportTwoPointFiveAxis = false;

            ChunkManager chunks(ChunkManagerConfig{stockAabb.min, job.chunkSize, 1},
                                GeometryTolerance{});
            std::map<ChunkCoord, ChunkMesh> visible =
                buildStockChunkMeshes(*job.stockMesh, stockAabb.min, job.chunkSize);

            ChunkPageBuilder pageBuilder;
            pageBuilder.reset(stockAabb);
            if (callbacks.onPreviewPages) {
                const MachineCuttingProgress p{0, totalSteps, 0};
                if (!callbacks.onPreviewPages(p, pageBuilder.build(visible, job.fitInitial))) {
                    summary.cancelled = true;
                    return summary;
                }
            }
            if (cancelled()) {
                summary.cancelled = true;
                return summary;
            }
            // 首帧毛坯直显后开启显示侧修棱：重建页里毛坯面与切削面的交线沿原
            // 毛坯曲面投影修顺，消除弯曲毛坯(如圆柱壁)上的 lattice 台阶。
            pageBuilder.setChunkSize(job.chunkSize);
            pageBuilder.setStockReferenceMesh(*job.stockMesh);

            double minD = 1e300;
            for (const MachineCutSegment& seg : job.segments)
                minD = std::min(minD, seg.tool.diameter);
            const InterpolationConfig adaptiveInterp = adaptiveInterpolationForTool(
                std::max(1e-3, minD * 0.5), std::max(0.02, job.dexelStep * 0.1),
                std::min(8.0, std::max(1e-3, minD * 0.25)), 0.05);
            // 与普通仿真 S 件一致：使用连续扫掠几何（避免离散 GPU 路径在刀位之间
            // 残留/漏切）；ROI 快速路径与事务全量布尔输出等价，但避免每段复制整个
            // Tri-Dexel 模型，五轴长程序速度提升明显。连续扫掠网格分批预构建缓存。
            MotionSegmentOptions options;
            options.interpolation = adaptiveInterp;
            options.useGpu = true;
            options.preferAnalyticCorrection = true;
            options.sweepGeometry = SweepGeometry::Continuous;
            options.roiFastPath = true;
            options.sweptVolume.chordTolerance =
                std::clamp(job.dexelStep / 50.0, 0.002, 0.008);
            // 五轴/近水平刀轴:封闭扫掠体顶面,避免开放顶面穿过毛坯漏切。
            options.sweptVolume.capTop = true;

            const unsigned hc = std::max(1u, std::thread::hardware_concurrency());
            TaskPool pool(hc > 1 ? hc - 1 : 1, 64);
            const std::size_t totalSegs = job.segments.size();
            // 预先构建刀具运行缓存(单线程,避免并行阅读时插入导致数据竞争)。
            for (const MachineCutSegment& seg : job.segments) (void)toolFor(seg.tool);

            MotionSegmentProcessor proc(GeometryTolerance{}, options, &pool);

            // 连续扫掠网格分批并行预构建:避免一次性缓存数万段(数 GB 内存 + 启动
            // 阶段长时间卡在“生成 Tri-Dexel 毛坯”)。每批只保留当前批网格(含回退
            // 结果,供 process 复用而不再逐段重复构建),处理完即释放。
            constexpr std::size_t kSweepBatchSegments = 128;
            std::shared_ptr<const std::map<std::uint64_t, SweptVolumeMesh>> sweptCache;
            std::size_t cacheStart = ~std::size_t{0};
            std::size_t cacheEnd = 0;
            auto ensureSweepCache = [&](std::size_t idx) {
                if (idx >= cacheStart && idx < cacheEnd) return;
                cacheStart = (idx / kSweepBatchSegments) * kSweepBatchSegments;
                cacheEnd = std::min(totalSegs, cacheStart + kSweepBatchSegments);
                const std::size_t count = cacheEnd - cacheStart;
                std::vector<SweptVolumeMesh> meshes(count);
                pool.parallelFor(0, static_cast<int>(count), [&](int b, int e) {
                    for (int j = b; j < e; ++j) {
                        const MachineCutSegment& seg =
                            job.segments[cacheStart + static_cast<std::size_t>(j)];
                        const ToolRuntime& rt = toolFor(seg.tool);
                        const ToolPoseSet set = ToolPoseInterpolator::interpolate(
                            seg.start, seg.end, options.interpolation);
                        meshes[static_cast<std::size_t>(j)] =
                            SweptVolumeBuilder(options.sweptVolume)
                                .build(rt.profile, set.poses);
                    }
                });
                auto cache = std::make_shared<std::map<std::uint64_t, SweptVolumeMesh>>();
                for (std::size_t j = 0; j < count; ++j) {
                    cache->emplace(static_cast<std::uint64_t>(cacheStart + j + 1),
                                   std::move(meshes[j]));
                }
                sweptCache = std::move(cache);
                proc.setSweptMeshCache(sweptCache);
            };

            std::size_t processed = 0;
            auto applyResult = [&](const MotionSegmentResult& r) {
                if (r.status == MotionSegmentStatus::Applied ||
                    r.status == MotionSegmentStatus::NoInteraction) {
                    ++summary.appliedSegments;
                } else {
                    ++summary.rejectedSegments;
                    if (summary.message.empty()) summary.message = r.message;
                }
            };

            std::size_t i = 0;
            const std::size_t n = job.segments.size();
            while (i < n) {
                if (cancelled()) {
                    summary.cancelled = true;
                    summary.processedSegments = processed;
                    summary.finalStep = processed > 0 ? stepForSegment(job, processed - 1) : 0;
                    return summary;
                }
                const Clock::time_point frameStart = Clock::now();
                const std::size_t frameFirst = i;
                while (i < n) {
                    if (i > frameFirst) {
                        const double elapsedMs =
                            std::chrono::duration<double, std::milli>(Clock::now() -
                                                                     frameStart)
                                .count();
                        if (elapsedMs >= kFrameBudgetMs) break;
                    }
                    if (cancelled()) {
                        summary.cancelled = true;
                        summary.processedSegments = processed;
                        summary.finalStep =
                            processed > 0 ? stepForSegment(job, processed - 1) : 0;
                        return summary;
                    }
                    ensureSweepCache(i);
                    const MachineCutSegment& seg = job.segments[i];
                    const ToolRuntime& rt = toolFor(seg.tool);
                    const MotionSegmentResult r = proc.process(
                        model, rt.profile, rt.mesh, seg.start, seg.end,
                        static_cast<std::uint64_t>(i) + 1, &chunks);
                    applyResult(r);
                    ++i;
                    processed = i;
                    summary.processedSegments = processed;
                }
                if (i == frameFirst) break;
                const int step = stepForSegment(job, i - 1);
                summary.finalStep = step;
                const MachineCuttingProgress p{step, totalSteps, percentFor(step, totalSteps)};
                if (job.finalOnly) {
                    if (i < n) {
                        ChunkPageBatch heartbeat;
                        heartbeat.stockBounds = stockAabb;
                        if (callbacks.onPreviewPages && !callbacks.onPreviewPages(p, heartbeat)) {
                            summary.cancelled = true;
                            return summary;
                        }
                    }
                } else {
                    rebuildDirtyParallel(model, chunks, visible, stockAabb.min,
                                         job.chunkSize);
                    if (callbacks.onPreviewPages &&
                        !callbacks.onPreviewPages(p, pageBuilder.build(visible, false))) {
                        summary.cancelled = true;
                        return summary;
                    }
                }
                if (callbacks.onProgress) callbacks.onProgress(p);
            }
            if (cancelled()) {
                summary.cancelled = true;
                summary.processedSegments = processed;
                return summary;
            }

            status(callbacks, "重建最终网格…");
            rebuildDirtyParallel(model, chunks, visible, stockAabb.min, job.chunkSize);
            const MachineCuttingProgress finalP{totalSteps, totalSteps, 100};
            if (callbacks.onPreviewPages &&
                !callbacks.onPreviewPages(finalP, pageBuilder.build(visible, false))) {
                summary.cancelled = true;
                return summary;
            }
            if (callbacks.onProgress) callbacks.onProgress(finalP);

            summary.finalStep = totalSteps;
            summary.processedSegments = processed;
            if (job.buildDisplayChunks) summary.displayChunks = std::move(visible);
            summary.ok = true;
            return summary;
        }

        // ---- Z-MAP 分支（三轴）----
        status(callbacks, "生成 Z-MAP 毛坯…");
        ZMapStockResult stockResult = makeZMapStockFromMesh(*job.stockMesh, job.dexelStep);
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
        summary.stockBounds = stockAabb;
        summary.exportChunkOrigin = stockAabb.min;
        summary.exportChunkSize = job.chunkSize;
        summary.exportLayoutBounds = stockAabb;
        summary.exportTwoPointFiveAxis = true;

        ChunkManager chunks(ChunkManagerConfig{stockAabb.min, job.chunkSize, 1},
                            GeometryTolerance{});
        std::map<ChunkCoord, ChunkMesh> visible =
            buildStockTileMeshes(*job.stockMesh, stockAabb, job.chunkSize);

        ChunkPageBuilder pageBuilder;
        pageBuilder.reset(stockAabb);
        if (callbacks.onPreviewPages) {
            const MachineCuttingProgress p{0, totalSteps, 0};
            if (!callbacks.onPreviewPages(p, pageBuilder.build(visible, job.fitInitial))) {
                summary.cancelled = true;
                return summary;
            }
        }
        if (cancelled()) {
            summary.cancelled = true;
            return summary;
        }

        const unsigned hc = std::max(1u, std::thread::hardware_concurrency());
        TaskPool pool(hc > 1 ? hc - 1 : 1, 64);
        ZMapSweepProcessor proc(&pool);

        std::size_t processed = 0;
        std::uint64_t segmentId = 0;
        auto applySegment = [&](const MachineCutSegment& seg) {
            const ToolRuntime& rt = toolFor(seg.tool);
            const ZMapSweepResult r =
                proc.process(model, rt.profile, seg.start, seg.end, ++segmentId);
            if (r.status == ZMapSweepStatus::Applied) {
                ++summary.appliedSegments;
                if (r.changedCells > 0) chunks.markDirtyZMap(r.changedRegion, model.version);
            } else if (r.status == ZMapSweepStatus::NoInteraction) {
                ++summary.appliedSegments;
            } else {
                ++summary.rejectedSegments;
                if (summary.message.empty())
                    summary.message = r.message.empty() ? "Z-MAP 扫掠失败" : r.message;
            }
        };

        std::size_t i = 0;
        const std::size_t n = job.segments.size();
        while (i < n) {
            if (cancelled()) {
                summary.cancelled = true;
                summary.processedSegments = processed;
                summary.finalStep = processed > 0 ? stepForSegment(job, processed - 1) : 0;
                return summary;
            }
            const Clock::time_point frameStart = Clock::now();
            const std::size_t frameFirst = i;
            while (i < n) {
                if (i > frameFirst) {
                    const double elapsedMs =
                        std::chrono::duration<double, std::milli>(Clock::now() - frameStart)
                            .count();
                    if (elapsedMs >= kFrameBudgetMs) break;
                }
                if (cancelled()) {
                    summary.cancelled = true;
                    summary.processedSegments = processed;
                    summary.finalStep =
                        processed > 0 ? stepForSegment(job, processed - 1) : 0;
                    return summary;
                }
                applySegment(job.segments[i]);
                ++i;
                processed = i;
                summary.processedSegments = processed;
            }
            if (i == frameFirst) break;
            const int step = stepForSegment(job, i - 1);
            summary.finalStep = step;
            const MachineCuttingProgress p{step, totalSteps, percentFor(step, totalSteps)};
            if (job.finalOnly) {
                if (i < n) {
                    ChunkPageBatch heartbeat;
                    heartbeat.stockBounds = stockAabb;
                    if (callbacks.onPreviewPages && !callbacks.onPreviewPages(p, heartbeat)) {
                        summary.cancelled = true;
                        return summary;
                    }
                }
            } else {
                rebuildDirtyParallel(model, chunks, visible, stockAabb.min,
                                     job.chunkSize);
                if (callbacks.onPreviewPages &&
                    !callbacks.onPreviewPages(p, pageBuilder.build(visible, false))) {
                    summary.cancelled = true;
                    return summary;
                }
            }
            if (callbacks.onProgress) callbacks.onProgress(p);
        }
        if (cancelled()) {
            summary.cancelled = true;
            summary.processedSegments = processed;
            return summary;
        }

        status(callbacks, "重建最终网格…");
        rebuildDirtyParallel(model, chunks, visible, stockAabb.min, job.chunkSize);
        const MachineCuttingProgress finalP{totalSteps, totalSteps, 100};
        if (callbacks.onPreviewPages &&
            !callbacks.onPreviewPages(finalP, pageBuilder.build(visible, false))) {
            summary.cancelled = true;
            return summary;
        }
        if (callbacks.onProgress) callbacks.onProgress(finalP);

        summary.finalStep = totalSteps;
        summary.processedSegments = processed;
        if (job.buildDisplayChunks) summary.displayChunks = std::move(visible);
        summary.ok = true;
        return summary;
    } catch (const std::exception& e) {
        summary.ok = false;
        summary.message = std::string("机床切削仿真异常：") + e.what();
        return summary;
    } catch (...) {
        summary.ok = false;
        summary.message = "机床切削仿真异常：未知错误";
        return summary;
    }
}

} // namespace camx::sim
