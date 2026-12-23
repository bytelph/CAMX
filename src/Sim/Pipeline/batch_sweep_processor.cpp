#include "Sim/Pipeline/batch_sweep_processor.h"

#include "Sim/Chunk/chunk_manager.h"
#include "Sim/Common/task_pool.h"
#include "Sim/Dexel/tri_dexel_boolean.h"
#include "Sim/Sweep/sweep_depth_sampler.h"
#include "Sim/Sweep/sweep_gpu.h"
#include "Sim/Sweep/sweep_gpu_corrected.h"
#include "Sim/Sweep/sweep_interval_classifier.h"
#include "Sim/Sweep/sweep_mask.h"
#include "Sim/Sweep/sweep_result_validation.h"
#include "Sim/Sweep/swept_aabb.h"
#include "Sim/Sweep/swept_mesh_depth_sampler.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <deque>
#include <cmath>
#include <exception>
#include <limits>
#include <memory>
#include <utility>

namespace camx::sim {
namespace {

std::size_t modelMemoryBytes(const TriDexelModel& model) {
    std::size_t bytes = sizeof(TriDexelModel);
    for (DexelAxis axis : kAllAxes) bytes += model.grid(axis).memoryBytes();
    return bytes;
}

std::vector<ToolPose> expandPoses(const std::vector<ToolPose>& poses,
                                  const InterpolationConfig& cfg) {
    if (poses.size() < 2) return poses;
    std::vector<ToolPose> out;
    out.reserve(poses.size() * 2);
    for (std::size_t i = 0; i + 1 < poses.size(); ++i) {
        const ToolPoseSet set =
            ToolPoseInterpolator::interpolate(poses[i], poses[i + 1], cfg);
        const std::size_t begin = (i == 0) ? 0 : 1; // 去掉与上一段重复的首点
        for (std::size_t k = begin; k < set.poses.size(); ++k)
            out.push_back(set.poses[k]);
    }
    return out;
}

void unionAabb(Aabb& dst, bool& have, const Aabb& src) {
    if (src.empty()) return;
    if (!have) {
        dst = src;
        have = true;
        return;
    }
    dst.min.x = std::min(dst.min.x, src.min.x);
    dst.min.y = std::min(dst.min.y, src.min.y);
    dst.min.z = std::min(dst.min.z, src.min.z);
    dst.max.x = std::max(dst.max.x, src.max.x);
    dst.max.y = std::max(dst.max.y, src.max.y);
    dst.max.z = std::max(dst.max.z, src.max.z);
}

struct UndoRay {
    int u = 0;
    int v = 0;
    DexelIntervals before;
};

struct RangeData {
    std::vector<UndoRay> undo;
    std::vector<ChangedDexelRay> changed;
    Aabb region{};
    bool haveRegion = false;
};

void rollback(const std::array<std::vector<RangeData>, 3>& data, TriDexelModel& model) {
    for (std::size_t a = data.size(); a-- > 0;) {
        DexelGrid& grid = model.grid(static_cast<DexelAxis>(a));
        const std::vector<RangeData>& ranges = data[a];
        for (std::size_t r = ranges.size(); r-- > 0;) {
            const std::vector<UndoRay>& undo = ranges[r].undo;
            for (std::size_t k = undo.size(); k-- > 0;) {
                grid.mutableRay(undo[k].u, undo[k].v) = undo[k].before;
            }
        }
    }
}

} // namespace

BatchSweepProcessor::BatchSweepProcessor(const GeometryTolerance& tol,
                                         const BatchSweepOptions& opts)
    : tol_(tol), opts_(opts) {}

MaskApplyResult subtractMask(TriDexelModel& model, const SweepMask& mask,
                             TaskPool& pool, const GeometryTolerance& tol) {
    MaskApplyResult result;
    std::array<std::vector<RangeData>, 3> allData;

    for (int ai = 0; ai < 3; ++ai) {
        const DexelAxis axis = static_cast<DexelAxis>(ai);
        DexelGrid& grid = model.grid(axis);
        std::vector<RangeData>& ranges = allData[static_cast<std::size_t>(ai)];
        ranges.resize(static_cast<std::size_t>(std::max(0, grid.tilesV)));
        std::atomic<bool> failed{false};

        try {
            // 按 tile 行分区：每个线程只物化/写自己的 tile 行，未切削 tile 不分配
            // 逐射线数据，避免大工件 materializeAll 的内存爆炸。
            pool.parallelFor(0, grid.tilesV, [&](int tvBegin, int tvEnd) {
                RangeData& rd = ranges[static_cast<std::size_t>(tvBegin)];
                for (int tv = tvBegin; tv < tvEnd; ++tv) {
                    const int vBegin = tv * DexelGrid::kTileSize;
                    const int vEnd =
                        std::min(grid.vCount, vBegin + DexelGrid::kTileSize);
                for (int v = vBegin; v < vEnd; ++v) {
                    for (int u = 0; u < grid.uCount; ++u) {
                        const DexelIntervals& maskIv = mask.grid(axis).ray(u, v);
                        if (maskIv.empty()) continue;

                        const DexelIntervals& before = grid.ray(u, v);
                        DexelIntervals after = subtractIntervals(before, maskIv, tol);
                        if (intervalsEqual(before, after, tol.intervalMergeEpsilon))
                            continue;

                        const DexelIntervals removed =
                            subtractIntervals(before, after, tol);
                        rd.undo.push_back({u, v, before});
                        grid.mutableRay(u, v) = std::move(after);

                        const Aabb b =
                            removedRayWorldBounds(grid, axis, u, v, removed);
                        rd.changed.push_back({axis, static_cast<std::uint32_t>(u),
                                              static_cast<std::uint32_t>(v), b});
                        unionAabb(rd.region, rd.haveRegion, b);
                    }
                }
                }
            });
        } catch (const std::exception& e) {
            failed.store(true);
            result.error = e.what();
        } catch (...) {
            failed.store(true);
            result.error = "unknown exception in parallel mask subtract";
        }

        if (failed.load()) {
            rollback(allData, model);
            result.ok = false;
            result.changedRays.clear();
            return result;
        }
    }

    Aabb region{};
    bool haveRegion = false;
    for (const std::vector<RangeData>& ranges : allData) {
        for (const RangeData& rd : ranges) {
            result.changedRays.insert(result.changedRays.end(), rd.changed.begin(),
                                      rd.changed.end());
            unionAabb(region, haveRegion, rd.region);
        }
    }
    result.changedRegion = haveRegion ? region : Aabb{};

    model.version += 1;
    result.ok = true;
    return result;
}

BatchSweepResult BatchSweepProcessor::apply(TriDexelModel& model,
                                            const std::vector<BatchOperation>& ops,
                                            TaskPool& pool, ChunkManager* chunks) {
    BatchSweepResult result;
    result.beforeVersion = model.version;
    result.afterVersion = model.version;

    try {
        const std::size_t modelBytes = modelMemoryBytes(model);
        // 实心毛坯用 Solid tile 表示，模型内存很小；掩码必须逐射线物化，不能用
        // 2×模型内存做下限。默认给 256 MB 地板，显式预算仍可收紧（测试用）。
        const std::size_t maxMaskBytes =
            opts_.maxMaskBytes > 0
                ? opts_.maxMaskBytes
                : std::max<std::size_t>(modelBytes * 2, std::size_t{256} << 20);

        // 位姿展开是纯 CPU、按 operation 独立；大 NC 案例可并行，避免采样阶段
        // 只有一个线程做插值。
        std::vector<std::vector<ToolPose>> paths(ops.size());
        pool.parallelFor(0, static_cast<int>(ops.size()), [&](int b, int e) {
            for (int i = b; i < e; ++i)
                paths[static_cast<std::size_t>(i)] =
                    expandPoses(ops[static_cast<std::size_t>(i)].poses,
                                opts_.interpolation);
        });
        std::size_t totalSegments = 0;
        for (const auto& p : paths) {
            if (p.size() >= 2) totalSegments += p.size() - 1;
        }
        std::size_t done = 0;

        SweepMask mask(model, tol_);

        // 大刀具（NC）离散批量：GPU 逐段采样在调用线程串行提交，CPU 只做并集/校验。
        std::unique_ptr<SweepGpuCorrectedSampler> gpuCorrected;
        std::unique_ptr<SweepGpuSampler> gpuBasic;
        if (opts_.useGpu && !opts_.continuous) {
            if (opts_.gpuGroupSampling) {
                // 一组位姿一次实例化 draw（NC 大刀具）；修正采样器有位姿数上限。
                gpuBasic = std::make_unique<SweepGpuSampler>(tol_);
                if (!gpuBasic->available()) gpuBasic.reset();
            } else {
                gpuCorrected = std::make_unique<SweepGpuCorrectedSampler>(tol_);
                if (!gpuCorrected->available()) {
                    gpuCorrected.reset();
                    gpuBasic = std::make_unique<SweepGpuSampler>(tol_);
                    if (!gpuBasic->available()) gpuBasic.reset();
                }
            }
        }
        const bool gpuDiscrete = gpuCorrected != nullptr || gpuBasic != nullptr;
        if (opts_.useGpu && !opts_.continuous && !gpuDiscrete) {
            result.ok = false;
            result.message = "GPU sampling requested but unavailable";
            result.afterVersion = model.version;
            return result;
        }

        auto report = [&]() -> bool {
            if (!opts_.progress) return true;
            return opts_.progress(static_cast<int>(done), static_cast<int>(totalSegments));
        };

        bool groupSampledAll = false;
        if (opts_.gpuGroupSampling && gpuBasic) {
            // 多组在飞：一次提交 K 个 operation×3 轴，再依次 complete。
            // GPU 队列持续执行，CPU 在第一个组回读时，后续组已在 GPU 上。
            struct Job {
                std::size_t opIndex = 0;
                const BatchOperation* op = nullptr;
                const std::vector<ToolPose>* path = nullptr;
                Aabb swept{};
                std::array<SweepAsync, 3> async;
                std::size_t segCount = 0;
                bool skip = false;
            };
            const Aabb modelAabb = triDexelModelAabb(model);
            std::vector<Job> jobs;
            jobs.reserve(ops.size());
            for (std::size_t oi = 0; oi < ops.size(); ++oi) {
                if (paths[oi].size() < 2) continue;
                Job j;
                j.opIndex = oi;
                j.op = &ops[oi];
                j.path = &paths[oi];
                j.swept = computeSweptAabb(ops[oi].tool.bounds, paths[oi], 0.0);
                j.segCount = paths[oi].size() - 1;
                j.skip = j.swept.intersection(modelAabb).empty();
                jobs.push_back(j);
            }

            // 分组 GPU 依赖“单区间”假设。5 轴/姿态变化时必须逐段证明；
            // 未证明的路径回退逐段多区间，避免把中间空隙连起来。
            bool allProven = true;
            for (const Job& job : jobs) {
                if (job.skip) continue;
                if (!analyzeSweepIntervals(job.op->profile, *job.path)
                         .singleIntervalProven) {
                    allProven = false;
                    break;
                }
            }

            constexpr std::size_t kInFlightGroups = 10;
            struct GpuBatchGuard {
                SweepGpuSampler* sampler = nullptr;
                ~GpuBatchGuard() {
                    if (sampler != nullptr) sampler->endBatch();
                }
            };
            if (allProven) {
                // 整个分组阶段只 makeCurrent 一次；滚动队列保持 kInFlight 组在飞：
                // 每提交一组就完成最老的一组，GPU 队列不会在 CPU 回读时排空。
                gpuBasic->beginBatch();
                GpuBatchGuard ctxGuard{gpuBasic.get()};
                std::deque<std::size_t> inflight;
                std::array<std::vector<SweepDepthResult>, 3> pendingMask;
                std::size_t pendingGroups = 0;

                auto flushMask = [&]() -> bool {
                    if (pendingGroups == 0) return true;
                    mask.addBatch(pendingMask, pool);
                    for (auto& v : pendingMask) v.clear();
                    pendingGroups = 0;
                    if (mask.memoryBytes() > maxMaskBytes) {
                        result.ok = false;
                        result.message = "sweep mask memory limit exceeded";
                        result.afterVersion = model.version;
                        return false;
                    }
                    return true;
                };

                auto completeOne = [&](std::size_t ji) -> bool {
                    Job& job = jobs[ji];
                    for (DexelAxis axis : kAllAxes) {
                        SweepAsync& async = job.async[static_cast<std::size_t>(axis)];
                        if (async.pboSlot < 0 ||
                            !gpuBasic->complete(async, ~0ull, model.version)) {
                            const SweepGpuStats st = gpuBasic->stats();
                            result.ok = false;
                            result.message =
                                std::string("GPU group async readback failed at job ") +
                                std::to_string(ji) + " axis " + axisName(axis) +
                                " slot " + std::to_string(async.pboSlot) +
                                " fboBytes " + std::to_string(st.fboCurrentBytes) +
                                " fbos " + std::to_string(st.fboCreateCount) +
                                " gpu " + st.lastError;
                            result.afterVersion = model.version;
                            return false;
                        }
                        SweepDepthResult r = std::move(async.result);
                        r.triDexelBaseVersion = model.version;
                        r.motionSegmentId =
                            static_cast<std::uint64_t>(job.opIndex + 1);
                        if (!validateSweepDepthResult(r, model.grid(axis),
                                                      model.version, tol_)
                                 .ok) {
                            result.ok = false;
                            result.message = "GPU group validation failed";
                            result.afterVersion = model.version;
                            return false;
                        }
                        pendingMask[static_cast<std::size_t>(axis)].push_back(
                            std::move(r));
                    }
                    ++pendingGroups;
                    done += job.segCount;
                    result.sampledSegments += job.segCount;
                    result.sampledPoses += job.path->size();
                    if (!report()) {
                        result.ok = false;
                        result.message = "cancelled";
                        result.afterVersion = model.version;
                        return false;
                    }
                    if (pendingGroups >= 4) return flushMask();
                    return true;
                };

                for (std::size_t ji = 0; ji < jobs.size(); ++ji) {
                    Job& job = jobs[ji];
                    if (job.skip) {
                        done += job.segCount;
                        result.sampledSegments += job.segCount;
                        result.sampledPoses += job.path->size();
                        if (!report()) {
                            result.ok = false;
                            result.message = "cancelled";
                            result.afterVersion = model.version;
                            return result;
                        }
                        continue;
                    }
                    for (DexelAxis axis : kAllAxes) {
                        job.async[static_cast<std::size_t>(axis)] = gpuBasic->submit(
                            axis, model.grid(axis), job.swept, job.op->tool, *job.path,
                            {static_cast<std::uint64_t>(job.opIndex + 1),
                             model.version});
                    }
                    inflight.push_back(ji);
                    while (inflight.size() >= kInFlightGroups) {
                        const std::size_t oldest = inflight.front();
                        inflight.pop_front();
                        if (!completeOne(oldest)) return result;
                    }
                }
                while (!inflight.empty()) {
                    const std::size_t oldest = inflight.front();
                    inflight.pop_front();
                    if (!completeOne(oldest)) return result;
                }
                if (!flushMask()) return result;
            }
            groupSampledAll = allProven;
        }

        if (!groupSampledAll) {
        for (std::size_t oi = 0; oi < ops.size(); ++oi) {
            const BatchOperation& op = ops[oi];
            const std::vector<ToolPose>& path = paths[oi];
            if (path.size() < 2) continue;
            const std::size_t segCount = path.size() - 1;
            bool opSampled = false;

            // ---- 可选整条快路径 ----
            if (opts_.tryWholePath) {
                const SweptVolumeMesh sv =
                    SweptVolumeBuilder(opts_.sweptVolume).build(op.profile, path);
                // 整条快路径只接受闭合扫掠体；顶部开放的整条网格在逐段并集对比中
                // 会因开放边界配对产生差异，保守回退逐段并集。
                bool allowed = !sv.fallbackRecommended && !sv.mesh.triangles.empty() &&
                               sv.closed;
                if (allowed) {
                    long double tests = 0.0L;
                    for (DexelAxis axis : kAllAxes) {
                        tests += static_cast<long double>(model.grid(axis).rayCount()) *
                                 static_cast<long double>(sv.mesh.triangles.size());
                    }
                    if (tests > static_cast<long double>(opts_.maxWholePathTriangleTests))
                        allowed = false;
                }
                if (allowed) {
                    std::array<SweepDepthResult, 3> sampled;
                    bool ok = true;
                    const Aabb swept = sv.mesh.boundingBox();
                    for (DexelAxis axis : kAllAxes) {
                        SweptMeshDepthSampler sampler(tol_, &pool);
                        SweepDepthResult r =
                            sampler.sample(axis, model.grid(axis), swept, sv.mesh,
                                           path.back().toolAxis);
                        r.triDexelBaseVersion = model.version;
                        r.motionSegmentId = 0;
                        const SweepValidationReport rep = validateSweepDepthResult(
                            r, model.grid(axis), model.version, tol_);
                        if (!rep.ok) {
                            ok = false;
                            break;
                        }
                        sampled[static_cast<std::size_t>(axis)] = std::move(r);
                    }
                    if (ok) {
                        for (DexelAxis axis : kAllAxes)
                            mask.addResult(sampled[static_cast<std::size_t>(axis)]);
                        result.wholePathUsed = true;
                        result.sampledSegments += segCount;
                        result.sampledPoses += path.size();
                        done += segCount;
                        opSampled = true;
                        if (mask.memoryBytes() > maxMaskBytes) {
                            result.ok = false;
                            result.message = "sweep mask memory limit exceeded";
                            result.afterVersion = model.version;
                            return result;
                        }
                        if (!report()) {
                            result.ok = false;
                            result.message = "cancelled";
                            result.afterVersion = model.version;
                            return result;
                        }
                    } else {
                        result.fallbackSegments += segCount;
                    }
                } else {
                    result.fallbackSegments += segCount;
                }
            }

            if (!opSampled && opts_.gpuGroupSampling && gpuBasic &&
                analyzeSweepIntervals(op.profile, path).singleIntervalProven) {
                const Aabb swept = computeSweptAabb(op.tool.bounds, path, 0.0);
                std::array<SweepDepthResult, 3> sampled;
                bool ok = true;
                for (DexelAxis axis : kAllAxes) {
                    SweepDepthResult r =
                        gpuBasic->sample(axis, model.grid(axis), swept, op.tool, path,
                                         {static_cast<std::uint64_t>(oi + 1),
                                          model.version});
                    r.triDexelBaseVersion = model.version;
                    r.motionSegmentId = static_cast<std::uint64_t>(oi + 1);
                    if (!validateSweepDepthResult(r, model.grid(axis), model.version,
                                                  tol_)
                             .ok) {
                        ok = false;
                        break;
                    }
                    sampled[static_cast<std::size_t>(axis)] = std::move(r);
                }
                if (ok) {
                    for (DexelAxis axis : kAllAxes)
                        mask.addResult(sampled[static_cast<std::size_t>(axis)]);
                    result.wholePathUsed = true; // 复用统计：整组一次采样
                    result.sampledSegments += segCount;
                    result.sampledPoses += path.size();
                    done += segCount;
                    if (mask.memoryBytes() > maxMaskBytes) {
                        result.ok = false;
                        result.message = "sweep mask memory limit exceeded";
                        result.afterVersion = model.version;
                        return result;
                    }
                    if (!report()) {
                        result.ok = false;
                        result.message = "cancelled";
                        result.afterVersion = model.version;
                        return result;
                    }
                    opSampled = true;
                } else {
                    result.ok = false;
                    result.message = "GPU group sampling/validation failed";
                    result.afterVersion = model.version;
                    return result;
                }
            }

            if (opSampled) continue;

            // ---- 逐段并行采样 + 区间并集 ----
            std::vector<std::array<SweepDepthResult, 3>> segResults(segCount);
            std::vector<char> segValid(segCount, 0);
            std::vector<std::string> segErrors(segCount);

            auto sampleDiscreteCpu = [&](DexelAxis axis,
                                         const std::vector<ToolPose>& two,
                                         const Aabb& swept, int segIndex,
                                         SweepDepthResult& out) -> bool {
                SweepDepthSampler sampler(tol_, {}, nullptr);
                out = sampler.sample(axis, model.grid(axis), swept, op.tool, two);
                out.triDexelBaseVersion = model.version;
                out.motionSegmentId = static_cast<std::uint64_t>(segIndex + 1);
                out.fallbackUsed = true;
                return validateSweepDepthResult(out, model.grid(axis), model.version,
                                                tol_)
                    .ok;
            };

            const std::size_t batchSegs =
                std::max<std::size_t>(1, opts_.sampleBatchSegments);

            if (gpuDiscrete) {
                for (std::size_t base = 0; base < segCount; base += batchSegs) {
                    const std::size_t end = std::min(segCount, base + batchSegs);
                    for (std::size_t i = base; i < end; ++i) {
                        const std::vector<ToolPose> two{
                            path[i], path[i + 1]};
                        const Aabb swept = computeSweptAabb(op.tool.bounds, two, 0.0);
                        bool segOk = true;
                        for (DexelAxis axis : kAllAxes) {
                            SweepDepthResult r;
                            bool ok = false;
                            const SweepSubmitInfo info{
                                static_cast<std::uint64_t>(i + 1), model.version};
                            if (gpuCorrected) {
                                r = gpuCorrected->sample(axis, model.grid(axis), swept,
                                                         op.profile, op.tool, two,
                                                         info);
                            } else if (gpuBasic) {
                                r = gpuBasic->sample(axis, model.grid(axis), swept,
                                                     op.tool, two, info);
                            }
                            r.triDexelBaseVersion = model.version;
                            r.motionSegmentId = static_cast<std::uint64_t>(i + 1);
                            if (!r.rays.empty())
                                ok = validateSweepDepthResult(
                                         r, model.grid(axis), model.version, tol_)
                                         .ok;
                            if (!ok)
                                ok = sampleDiscreteCpu(axis, two, swept,
                                                       static_cast<int>(i), r);
                            if (!ok) {
                                segOk = false;
                                segErrors[i] = "GPU/CPU discrete sampling failed";
                                break;
                            }
                            segResults[i][static_cast<std::size_t>(axis)] =
                                std::move(r);
                        }
                        segValid[i] = segOk ? 1 : 0;
                    }

                    for (std::size_t i = base; i < end; ++i) {
                        if (!segValid[i]) {
                            result.ok = false;
                            result.message =
                                "segment sampling/validation failed at seg " +
                                std::to_string(i) + ": " + segErrors[i];
                            result.afterVersion = model.version;
                            return result;
                        }
                    }
                    std::array<std::vector<SweepDepthResult>, 3> axisBatch;
                    for (std::size_t i = base; i < end; ++i) {
                        for (DexelAxis axis : kAllAxes)
                            axisBatch[static_cast<std::size_t>(axis)].push_back(
                                std::move(segResults[i]
                                                   [static_cast<std::size_t>(axis)]));
                    }
                    mask.addBatch(axisBatch, pool);
                    done += end - base;
                    if (mask.memoryBytes() > maxMaskBytes) {
                        result.ok = false;
                        result.message = "sweep mask memory limit exceeded";
                        result.afterVersion = model.version;
                        return result;
                    }
                    if (!report()) {
                        result.ok = false;
                        result.message = "cancelled";
                        result.afterVersion = model.version;
                        return result;
                    }
                }

                result.sampledSegments += segCount;
                result.sampledPoses += path.size();
                result.fallbackSegments += segCount;
                continue;
            }
            for (std::size_t base = 0; base < segCount; base += batchSegs) {
                const std::size_t end = std::min(segCount, base + batchSegs);
                pool.parallelFor(static_cast<int>(base), static_cast<int>(end),
                                 [&](int b, int e) {
                    for (int i = b; i < e; ++i) {
                        const std::vector<ToolPose> two{
                            path[static_cast<std::size_t>(i)],
                            path[static_cast<std::size_t>(i) + 1]};
                        const Aabb swept = computeSweptAabb(op.tool.bounds, two, 0.0);
                        bool segOk = true;
                        for (DexelAxis axis : kAllAxes) {
                            SweepDepthResult r;
                            bool got = false;

                            if (opts_.continuous) {
                                const SweptVolumeMesh sv =
                                    SweptVolumeBuilder(opts_.sweptVolume)
                                        .build(op.profile, two);
                                if (!sv.fallbackRecommended &&
                                    !sv.mesh.triangles.empty()) {
                                    SweptMeshDepthSampler sampler(tol_, nullptr);
                                    r = sampler.sample(axis, model.grid(axis), swept,
                                                       sv.mesh, two.back().toolAxis);
                                    r.triDexelBaseVersion = model.version;
                                    r.motionSegmentId =
                                        static_cast<std::uint64_t>(i + 1);
                                    const SweepValidationReport rep =
                                        validateSweepDepthResult(
                                            r, model.grid(axis), model.version, tol_);
                                    got = rep.ok;
                                    if (!got && !rep.errors.empty())
                                        segErrors[static_cast<std::size_t>(i)] =
                                            std::string(axisName(axis)) + ": " +
                                            rep.errors.front();
                                }
                            }
                            if (!got) {
                                SweepDepthSampler sampler(tol_, {}, nullptr);
                                r = sampler.sample(axis, model.grid(axis), swept,
                                                   op.tool, two);
                                r.triDexelBaseVersion = model.version;
                                r.motionSegmentId = static_cast<std::uint64_t>(i + 1);
                                r.fallbackUsed = true;
                                const SweepValidationReport rep =
                                    validateSweepDepthResult(
                                        r, model.grid(axis), model.version, tol_);
                                got = rep.ok;
                                if (!got)
                                    segErrors[static_cast<std::size_t>(i)] =
                                        std::string(axisName(axis)) + " roi(" +
                                        std::to_string(r.u0) + "," +
                                        std::to_string(r.v0) + " " +
                                        std::to_string(r.width) + "x" +
                                        std::to_string(r.height) + " grid " +
                                        std::to_string(model.grid(axis).uCount) + "x" +
                                        std::to_string(model.grid(axis).vCount) + "): " +
                                        (rep.errors.empty() ? std::string("invalid")
                                                            : rep.errors.front());
                            }
                            if (!got) {
                                segOk = false;
                                break;
                            }
                            segResults[static_cast<std::size_t>(i)]
                                      [static_cast<std::size_t>(axis)] = std::move(r);
                        }
                        segValid[static_cast<std::size_t>(i)] = segOk ? 1 : 0;
                    }
                });

                for (std::size_t i = base; i < end; ++i) {
                    if (!segValid[i]) {
                        result.ok = false;
                        result.message = "segment sampling/validation failed at seg " +
                                         std::to_string(i) + ": " + segErrors[i];
                        result.afterVersion = model.version;
                        return result;
                    }
                }

                std::array<std::vector<SweepDepthResult>, 3> axisBatch;
                for (std::size_t i = base; i < end; ++i) {
                    for (DexelAxis axis : kAllAxes) {
                        axisBatch[static_cast<std::size_t>(axis)].push_back(
                            std::move(segResults[i][static_cast<std::size_t>(axis)]));
                    }
                }
                mask.addBatch(axisBatch, pool);

                done += end - base;
                if (mask.memoryBytes() > maxMaskBytes) {
                    result.ok = false;
                    result.message = "sweep mask memory limit exceeded";
                    result.afterVersion = model.version;
                    return result;
                }
                if (!report()) {
                    result.ok = false;
                    result.message = "cancelled";
                    result.afterVersion = model.version;
                    return result;
                }
            }

            result.sampledSegments += segCount;
            result.sampledPoses += path.size();
            result.fallbackSegments += segCount;
        }
        }

        if (mask.empty()) {
            result.ok = true;
            result.afterVersion = model.version;
            return result;
        }

        const MaskApplyResult applied = subtractMask(model, mask, pool, tol_);
        if (!applied.ok) {
            result.ok = false;
            result.message = applied.error;
            result.afterVersion = model.version;
            return result;
        }

        result.changedRays = applied.changedRays.size();
        result.changedRegion = applied.changedRegion;
        result.afterVersion = model.version;
        result.ok = true;

        if (chunks != nullptr && !applied.changedRays.empty()) {
            chunks->markDirty(model, applied.changedRays, model.version);
        }
        return result;
    } catch (const std::exception& e) {
        result.ok = false;
        result.message = e.what();
        result.afterVersion = model.version;
        return result;
    } catch (...) {
        result.ok = false;
        result.message = "unknown exception in batch sweep";
        result.afterVersion = model.version;
        return result;
    }
}

} // namespace camx::sim
