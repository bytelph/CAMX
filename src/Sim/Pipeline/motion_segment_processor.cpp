#include "Sim/Pipeline/motion_segment_processor.h"

#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/task_pool.h"
#include "Sim/Dexel/changed_region.h"
#include "Sim/Sweep/sweep_interval_classifier.h"
#include "Sim/Sweep/sweep_result_validation.h"
#include "Sim/Sweep/swept_aabb.h"
#include "Sim/Sweep/swept_mesh_depth_sampler.h"
#include "Sim/NC/tool_pose_interpolator.h"
#include "Sim/Sweep/swept_volume_builder.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <exception>
#include <string>
#include <utility>

namespace camx::sim {

namespace {

using Clock = std::chrono::steady_clock;

double msSince(Clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

bool anyCoverage(const SweepDepthResult& r) {
    for (const DexelIntervals& ivs : r.rays) {
        if (!ivs.empty()) return true;
    }
    return false;
}

} // namespace

MotionSegmentProcessor::MotionSegmentProcessor(const GeometryTolerance& tol,
                                               const MotionSegmentOptions& options,
                                               TaskPool* pool)
    : tol_(tol),
      options_(options),
      pool_(pool),
      cpu_(tol, SweepDepthSampler::Config{}, pool),
      meshSampler_(tol, pool),
      boolean_(tol) {
    // 连续扫掠网格补齐顶面:五轴刀轴接近水平时开放顶面会让 Dexel 射线出现奇数
    // 交点并被丢弃,造成漏切孔洞与不平整面片。
    options_.sweptVolume.capTop = true;
}

void MotionSegmentProcessor::ensureGpu() {
    if (!gpu_) {
        gpu_ = std::make_unique<SweepGpuSampler>(tol_);
    }
    if (!corrected_) {
        corrected_ = std::make_unique<SweepGpuCorrectedSampler>(tol_);
    }
}

bool MotionSegmentProcessor::gpuAvailable() {
    ensureGpu();
    return (gpu_ && gpu_->available()) || (corrected_ && corrected_->available());
}

SweepGpuStats MotionSegmentProcessor::gpuStats() const {
    return gpu_ ? gpu_->stats() : SweepGpuStats{};
}

MotionSegmentResult MotionSegmentProcessor::process(TriDexelModel& model,
                                                    const ToolProfile& profile,
                                                    const ToolMesh& tool,
                                                    const ToolPose& start,
                                                    const ToolPose& end,
                                                    std::uint64_t segmentId,
                                                    ChunkManager* chunks) {
    MotionSegmentResult result;
    try {
        const Clock::time_point t0 = Clock::now();
        const ToolPoseSet set =
            ToolPoseInterpolator::interpolate(start, end, options_.interpolation);
        result = processPoses(model, profile, tool, set.poses, segmentId, chunks);
        result.stats.interpolateMs = msSince(t0) - result.stats.aabbMs -
                                     result.stats.samplingMs[0] -
                                     result.stats.samplingMs[1] -
                                     result.stats.samplingMs[2] -
                                     result.stats.validateMs - result.stats.booleanMs -
                                     result.stats.chunkMarkMs;
        if (result.stats.interpolateMs < 0.0) result.stats.interpolateMs = 0.0;
    } catch (const std::exception& e) {
        result = MotionSegmentResult{};
        result.status = MotionSegmentStatus::Error;
        result.message = e.what();
        result.beforeVersion = result.afterVersion = model.version;
    }
    return result;
}

MotionSegmentResult MotionSegmentProcessor::processPoses(TriDexelModel& model,
                                                         const ToolProfile& profile,
                                                         const ToolMesh& tool,
                                                         const std::vector<ToolPose>& poses,
                                                         std::uint64_t segmentId,
                                                         ChunkManager* chunks) {
    MotionSegmentResult result;
    result.beforeVersion = result.afterVersion = model.version;
    result.stats.poseCount = poses.size();

    try {
        if (poses.empty()) {
            result.status = MotionSegmentStatus::NoInteraction;
            result.message = "empty pose set";
            return result;
        }

        const Clock::time_point tAabb = Clock::now();
        const Aabb swept = computeSweptAabb(tool.bounds, poses, options_.sweptAabbMargin);
        const Aabb modelAabb = triDexelModelAabb(model);
        const Aabb roi = swept.intersection(modelAabb);
        result.stats.aabbMs = msSince(tAabb);
        if (roi.empty()) {
            result.status = MotionSegmentStatus::NoInteraction;
            return result;
        }

        const SweepIntervalAnalysis analysis = analyzeSweepIntervals(profile, poses);
        const bool useGpuPath = analysis.singleIntervalProven && options_.useGpu;
        // 连续扫掠几何优先:单区间 GPU 路径是离散位姿的 min/max 近似,刀位之间会
        // 残留材料(论文 2.2 的连续包络才能消除)。只有显式选择 Discrete 时才走 GPU。
        const bool preferContinuous =
            options_.sweepGeometry == SweepGeometry::Continuous;

        // 连续扫掠网格按需构建一次(仅 CPU 多区间路径需要);失败则回退离散。
        SweptVolumeMesh sweptMesh;
        bool continuousBuilt = false;
        bool continuousOk = false;
        auto ensureContinuous = [&]() -> bool {
            if (!continuousBuilt) {
                continuousBuilt = true;
                if (options_.sweepGeometry == SweepGeometry::Continuous) {
                    bool fromCache = false;
                    if (sweptCache_) {
                        const auto it = sweptCache_->find(segmentId);
                        if (it != sweptCache_->end()) {
                            sweptMesh = it->second;
                            fromCache = true;
                        }
                    }
                    if (!fromCache) {
                        sweptMesh = SweptVolumeBuilder(options_.sweptVolume)
                                        .build(profile, poses);
                    }
                    continuousOk = !sweptMesh.fallbackRecommended &&
                                   !sweptMesh.mesh.triangles.empty();
                }
            }
            return continuousOk;
        };
        // 连续扫掠回退到逐位姿离散采样时(如刀轴持续微转的五轴段),加密位姿插值,
        // 避免粗步长离散并集在倾斜刀轴下留下锯齿/波峰状粗糙边缘。
        std::vector<ToolPose> refinedPoses;
        bool refinedBuilt = false;
        auto discretePoses = [&]() -> const std::vector<ToolPose>& {
            if (!refinedBuilt) {
                refinedBuilt = true;
                const double toolRadius =
                    std::max({std::fabs(tool.bounds.min.x), std::fabs(tool.bounds.max.x),
                              std::fabs(tool.bounds.min.y), std::fabs(tool.bounds.max.y)});
                if (options_.sweepGeometry == SweepGeometry::Continuous &&
                    poses.size() >= 2 && toolRadius > 1e-6) {
                    InterpolationConfig fine = options_.interpolation;
                    constexpr double kTargetChord = 0.02; // mm
                    const double lin = std::sqrt(8.0 * toolRadius * kTargetChord);
                    const double ang = std::max(1e-4, kTargetChord / toolRadius);
                    fine.maxLinearStep = std::min(fine.maxLinearStep, std::max(0.1, lin));
                    fine.maxAngularStep = std::min(fine.maxAngularStep, ang);
                    ToolPoseSet set = ToolPoseInterpolator::interpolate(
                        poses.front(), poses.back(), fine);
                    if (set.poses.size() > poses.size())
                        refinedPoses = std::move(set.poses);
                }
            }
            return refinedPoses.empty() ? poses : refinedPoses;
        };

        // 三轴共用同一模型版本。先排队三个 PBO，再逐轴等待，避免每次绘制前
        // 都等上一个方向回读完成。连续扫掠仍优先，失败才提交离散采样。
        std::array<SweepAsync, 3> pending{};
        bool correctedOk = false;
        if (useGpuPath && !(preferContinuous && ensureContinuous())) {
            ensureGpu();
            const auto& samples = discretePoses();
            correctedOk = options_.preferAnalyticCorrection && corrected_ &&
                corrected_->available() && profile.segments.size() <= 8 && samples.size() <= 64;
            const SweepSubmitInfo info{segmentId, model.version};
            for (int i = 0; i < 3; ++i) {
                const auto start = Clock::now();
                const auto axis = static_cast<DexelAxis>(i);
                if (correctedOk)
                    pending[i] = corrected_->submit(axis, model.grid(axis), swept, profile,
                                                    tool, samples, info);
                else if (gpu_ && gpu_->available())
                    pending[i] = gpu_->submit(axis, model.grid(axis), swept, tool, samples, info);
                result.stats.samplingMs[i] = msSince(start);
            }
        }
        std::array<SweepDepthResult, 3> results{};
        for (int i = 0; i < 3; ++i) {
            const DexelAxis axis = static_cast<DexelAxis>(i);
            const Clock::time_point tSample = Clock::now();
            SweepDepthResult res;
            bool gpuAccepted = false;
            bool continuousUsed = false;

            if (preferContinuous && ensureContinuous()) {
                continuousUsed = true;
                res = meshSampler_.sample(axis, model.grid(axis), swept, sweptMesh.mesh,
                                         poses.back().toolAxis);
                res.motionSegmentId = segmentId;
                res.triDexelBaseVersion = model.version;
                res.fallbackUsed = true;
                res.fallbackReason = "continuous swept volume";
                res.warnings.insert(res.warnings.end(), sweptMesh.warnings.begin(),
                                    sweptMesh.warnings.end());
            } else if (useGpuPath) {
                const std::vector<ToolPose>& samplePoses = discretePoses();
                auto& job = pending[i];
                if (job.pboSlot >= 0) {
                    const bool ready = correctedOk
                        ? corrected_->complete(job, ~0ull, model.version)
                        : gpu_->complete(job, ~0ull, model.version);
                    if (ready) res = std::move(job.result);
                }
                if (anyCoverage(res)) {
                    const SweepValidationReport rep = validateSweepDepthResult(
                        res, model.grid(axis), model.version, tol_);
                    gpuAccepted = rep.ok;
                }

                if (!gpuAccepted) {
                    res = cpu_.sample(axis, model.grid(axis), swept, tool, samplePoses);
                    res.motionSegmentId = segmentId;
                    res.triDexelBaseVersion = model.version;
                    res.fallbackUsed = true;
                    res.fallbackReason = "gpu result unavailable or invalid";
                    if (options_.sweepGeometry == SweepGeometry::Continuous &&
                        !sweptMesh.fallbackReason.empty()) {
                        res.fallbackReason +=
                            "; continuous fallback: " + sweptMesh.fallbackReason;
                    }
                }
            } else {
                res = cpu_.sample(axis, model.grid(axis), swept, tool, discretePoses());
                res.motionSegmentId = segmentId;
                res.triDexelBaseVersion = model.version;
                res.fallbackUsed = true;
                res.fallbackReason =
                    analysis.reason.empty() ? "gpu disabled" : analysis.reason;
                if (options_.sweepGeometry == SweepGeometry::Continuous &&
                    !sweptMesh.fallbackReason.empty()) {
                    res.fallbackReason += "; continuous fallback: " +
                                          sweptMesh.fallbackReason;
                }
            }

            result.stats.gpuPath[i] = gpuAccepted;
            result.stats.fallback[i] = !gpuAccepted;
            result.stats.continuous[i] = continuousUsed;
            result.stats.samplingMs[i] += msSince(tSample);
            results[static_cast<std::size_t>(i)] = std::move(res);
        }

        MotionSegmentResult applied =
            applySweepResults(model, results, segmentId, chunks);
        applied.stats.poseCount = poses.size();
        applied.stats.aabbMs = result.stats.aabbMs;
        for (int i = 0; i < 3; ++i) {
            applied.stats.samplingMs[i] = result.stats.samplingMs[i];
            applied.stats.gpuPath[i] = result.stats.gpuPath[i];
            applied.stats.fallback[i] = result.stats.fallback[i];
            applied.stats.continuous[i] = result.stats.continuous[i];
        }
        return applied;
    } catch (const std::exception& e) {
        result = MotionSegmentResult{};
        result.status = MotionSegmentStatus::Error;
        result.message = e.what();
        result.beforeVersion = result.afterVersion = model.version;
        result.stats.poseCount = poses.size();
        return result;
    }
}

MotionSegmentResult MotionSegmentProcessor::applySweepResults(
    TriDexelModel& model, const std::array<SweepDepthResult, 3>& results,
    std::uint64_t segmentId, ChunkManager* chunks) {
    (void)segmentId;
    MotionSegmentResult result;
    result.beforeVersion = result.afterVersion = model.version;

    try {
        // ---- 1. 三方向校验:任一失败 → Rejected,model 不变 ----
        const Clock::time_point tValidate = Clock::now();
        bool allOk = true;
        std::string firstError;
        for (int i = 0; i < 3; ++i) {
            const DexelAxis axis = static_cast<DexelAxis>(i);
            result.validation[i] = validateSweepDepthResult(
                results[static_cast<std::size_t>(i)], model.grid(axis), model.version, tol_);
            if (results[static_cast<std::size_t>(i)].axis != axis) {
                result.validation[i].ok = false;
                result.validation[i].errors.push_back("result axis mismatch");
            }
            if (!result.validation[i].ok) {
                allOk = false;
                if (firstError.empty() && !result.validation[i].errors.empty()) {
                    firstError = std::string(axisName(axis)) + ": " +
                                 result.validation[i].errors.front();
                }
            }
        }
        result.stats.validateMs = msSince(tValidate);
        if (!allOk) {
            result.status = MotionSegmentStatus::Rejected;
            result.message = firstError;
            return result;
        }

        // ---- 2a. ROI 就地快速路径 ----
        // 三方向校验已通过;只对 ROI 内非空射线就地做差。changedBounds 与完整路径
        // 共用 removedRayWorldBounds,因此输出与默认事务路径一致。
        if (options_.roiFastPath) {
            const Clock::time_point tBool = Clock::now();
            const double eps = tol_.intervalMergeEpsilon;
            std::vector<ChangedDexelRay> changed;
            Aabb region;
            bool haveRegion = false;

            // 事务前像日志:任何异常都把已改动的射线恢复,保持 model 原子性。
            struct UndoEntry {
                int axis;
                int u;
                int v;
                DexelIntervals before;
            };
            struct RangeData {
                std::vector<UndoEntry> undo;
                std::vector<ChangedDexelRay> changed;
                Aabb region{};
                bool haveRegion = false;
            };
            std::array<std::vector<RangeData>, 3> axisData;
            bool failed = false;
            std::string failure;

            try {
                for (int i = 0; i < 3; ++i) {
                    const DexelAxis axis = static_cast<DexelAxis>(i);
                    const SweepDepthResult& res = results[static_cast<std::size_t>(i)];
                    DexelGrid& grid = model.grid(axis);
                    const int w = std::min(res.width, std::max(0, grid.uCount - res.u0));
                    const int h = std::min(res.height, std::max(0, grid.vCount - res.v0));
                    std::vector<RangeData>& rows = axisData[static_cast<std::size_t>(i)];
                    // 校验阶段已统计非空射线。只拆分 ROI 覆盖的整行 Tile，
                    // 保证同一 Tile 的首次物化和写入始终由一个任务完成。
                    const auto covered = result.validation[i].coveredRays;
                    if (covered == 0) continue;
                    constexpr int tile = DexelGrid::kTileSize;
                    const int first = res.v0 / tile;
                    const int last = (res.v0 + h - 1) / tile + 1;
                    constexpr std::size_t kParallelRayThreshold = 4096;
                    const bool parallel = pool_ && last - first > 1 &&
                                          covered >= kParallelRayThreshold;
                    rows.resize(parallel ? last - first : 1);

                    auto processTileRows = [&](int tvBegin, int tvEnd) {
                        RangeData& rd = rows[static_cast<std::size_t>(tvBegin - first)];
                        for (int tv = tvBegin; tv < tvEnd; ++tv) {
                            const int vBegin = std::max(res.v0, tv * tile);
                            const int vEnd = std::min(res.v0 + h, (tv + 1) * tile);
                            for (int v = vBegin; v < vEnd; ++v) {
                                const int py = v - res.v0;
                                for (int px = 0; px < w; ++px) {
                                    const std::size_t idx =
                                        static_cast<std::size_t>(py) *
                                            static_cast<std::size_t>(res.width) +
                                        static_cast<std::size_t>(px);
                                    if (idx >= res.rays.size() || res.rays[idx].empty())
                                        continue;

                                    DexelIntervals sweepIv = res.rays[idx];
                                    sortAndMerge(sweepIv, eps);
                                    if (sweepIv.empty()) continue;

                                    const int u = res.u0 + px;
                                    const DexelIntervals& before = grid.ray(u, v);
                                    DexelIntervals after =
                                        subtractIntervals(before, sweepIv, tol_);
                                    if (intervalsEqual(before, after, eps)) continue;

                                    const DexelIntervals removed =
                                        subtractIntervals(before, after, tol_);
                                    rd.undo.push_back({i, u, v, before});
                                    grid.mutableRay(u, v) = std::move(after);
                                    const Aabb b =
                                        removedRayWorldBounds(grid, axis, u, v, removed);
                                    rd.changed.push_back(
                                        {axis, static_cast<std::uint32_t>(u),
                                         static_cast<std::uint32_t>(v), b});
                                    if (!rd.haveRegion) {
                                        rd.region = b;
                                        rd.haveRegion = true;
                                    } else {
                                        rd.region.min.x =
                                            std::min(rd.region.min.x, b.min.x);
                                        rd.region.min.y =
                                            std::min(rd.region.min.y, b.min.y);
                                        rd.region.min.z =
                                            std::min(rd.region.min.z, b.min.z);
                                        rd.region.max.x =
                                            std::max(rd.region.max.x, b.max.x);
                                        rd.region.max.y =
                                            std::max(rd.region.max.y, b.max.y);
                                        rd.region.max.z =
                                            std::max(rd.region.max.z, b.max.z);
                                    }
                                }
                            }
                        }
                    };

                    if (parallel) {
                        pool_->parallelFor(first, last, processTileRows);
                    } else {
                        processTileRows(first, last);
                    }
                }
            } catch (const std::exception& e) {
                failed = true;
                failure = e.what();
            } catch (...) {
                failed = true;
                failure = "unknown exception in parallel ROI subtract";
            }

            if (failed) {
                for (std::size_t a = axisData.size(); a-- > 0;) {
                    DexelGrid& grid = model.grid(static_cast<DexelAxis>(a));
                    std::vector<RangeData>& rows = axisData[a];
                    for (std::size_t r = rows.size(); r-- > 0;) {
                        const std::vector<UndoEntry>& undo = rows[r].undo;
                        for (std::size_t k = undo.size(); k-- > 0;) {
                            grid.mutableRay(undo[k].u, undo[k].v) =
                                std::move(undo[k].before);
                        }
                    }
                }
                result.status = MotionSegmentStatus::Error;
                result.message = failure;
                return result;
            }

            for (const std::vector<RangeData>& rows : axisData) {
                for (const RangeData& rd : rows) {
                    changed.insert(changed.end(), rd.changed.begin(), rd.changed.end());
                    if (!rd.haveRegion) continue;
                    if (!haveRegion) {
                        region = rd.region;
                        haveRegion = true;
                    } else {
                        region.min.x = std::min(region.min.x, rd.region.min.x);
                        region.min.y = std::min(region.min.y, rd.region.min.y);
                        region.min.z = std::min(region.min.z, rd.region.min.z);
                        region.max.x = std::max(region.max.x, rd.region.max.x);
                        region.max.y = std::max(region.max.y, rd.region.max.y);
                        region.max.z = std::max(region.max.z, rd.region.max.z);
                    }
                }
            }

            model.version = result.beforeVersion + 1;
            result.afterVersion = model.version;
            result.changedRays = std::move(changed);
            result.stats.changedRayCount = result.changedRays.size();
            if (haveRegion) {
                result.changedRegion = region;
            } else {
                result.changedRegion.min = Vec3{1.0, 0.0, 0.0};
                result.changedRegion.max = Vec3{0.0, -1.0, 0.0};
            }
            result.stats.booleanMs = msSince(tBool);

            if (chunks != nullptr) {
                const Clock::time_point tChunk = Clock::now();
                try {
                    chunks->markDirty(model, result.changedRays, model.version);
                    result.stats.dirtyChunkCount = chunks->pendingDirtyCount();
                } catch (const std::exception& e) {
                    result.message =
                        std::string("chunk marking failed: ") + e.what();
                }
                result.stats.chunkMarkMs = msSince(tChunk);
            }

            result.status = MotionSegmentStatus::Applied;
            return result;
        }

        // ---- 2. 构造扫掠网格并三方向事务布尔 ----
        TriDexelModel sweepModel;
        for (int i = 0; i < 3; ++i) {
            const DexelAxis axis = static_cast<DexelAxis>(i);
            sweepModel.grid(axis) = results[static_cast<std::size_t>(i)].toSweepGrid(
                model.grid(axis), tol_);
        }

        // 在副本上执行布尔与变化区域计算;全部成功后才提交到 model。这样预处理阶段的
        // 任何异常都不会让 model 处于「已提交但报 Error」的半状态。
        TriDexelModel working = model;
        const Clock::time_point tBool = Clock::now();
        const BooleanUpdateResult br = boolean_.subtract(working, sweepModel);
        result.stats.booleanMs = msSince(tBool);
        if (!br.ok) {
            result.status = MotionSegmentStatus::Error;
            result.message = br.error;
            return result;
        }

        // ---- 3. 变化区域 + 提交 ----
        result.changedRays = br.changedRays;
        result.changedRegion = computeChangedRegion(working, br.changedRays);
        result.stats.changedRayCount = br.changedRays.size();
        model = std::move(working);
        result.afterVersion = model.version;

        if (chunks != nullptr) {
            const Clock::time_point tChunk = Clock::now();
            try {
                chunks->markDirty(model, br.changedRays, model.version);
                result.stats.dirtyChunkCount = chunks->pendingDirtyCount();
            } catch (const std::exception& e) {
                // 材料真值已正确提交;仅显示缓存标记失败,不把事务降级为 Error。
                result.message = std::string("chunk marking failed: ") + e.what();
            }
            result.stats.chunkMarkMs = msSince(tChunk);
        }

        result.status = MotionSegmentStatus::Applied;
        return result;
    } catch (const std::exception& e) {
        result = MotionSegmentResult{};
        result.status = MotionSegmentStatus::Error;
        result.message = e.what();
        result.beforeVersion = result.afterVersion = model.version;
        return result;
    }
}

} // namespace camx::sim
