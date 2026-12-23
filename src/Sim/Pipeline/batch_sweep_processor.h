#pragma once

// FinalOnlyBatch：把多段扫掠先并成 SweepMask，再对全部射线做一次布尔。
// 减材单调：M \ (V1 ∪ ... ∪ Vn) 与逐段切削等价。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Dexel/changed_dexel_ray.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/NC/tool_pose_interpolator.h"
#include "Sim/Sweep/swept_volume_builder.h"
#include "Sim/Tool/revolved_profile.h"
#include "Sim/Tool/tool_mesh.h"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace camx::sim {

class ChunkManager;
class SweepMask;
class TaskPool;

struct BatchOperation {
    ToolProfile profile;
    ToolMesh tool;
    std::vector<ToolPose> poses; // 一段连续运动（相邻位姿构成段）
};

struct BatchSweepOptions {
    bool tryWholePath = false; // 整条扫掠体快路径；默认关闭，基准通过后启用
    std::size_t maxWholePathTriangleTests = 50000000;
    bool useGpu = false; // 仅单区间时启用（Task 9/11）
    // true: 一个 operation 的所有 poses 作为一次 GPU 实例化采样（NC 大刀具）。
    // false: 逐相邻位姿对采样（连续 S 件 / 小刀具离散回退）。
    bool gpuGroupSampling = false;
    bool continuous = true;
    InterpolationConfig interpolation{1.0, 0.05}; // 与逐段动画的段边界一致
    std::size_t sampleBatchSegments = 64;
    std::size_t maxMaskBytes = 0; // 0 = 模型内存 ×2
    SweptVolumeConfig sweptVolume;
    std::function<bool(int, int)> progress; // (done,total)；返回 false 取消
};

struct BatchSweepResult {
    bool ok = false;
    std::string message;
    std::size_t sampledSegments = 0;
    std::size_t sampledPoses = 0;
    std::size_t changedRays = 0;
    Aabb changedRegion;
    bool wholePathUsed = false;
    std::size_t fallbackSegments = 0;
    std::uint64_t beforeVersion = 0;
    std::uint64_t afterVersion = 0;
};

struct MaskApplyResult {
    bool ok = true;
    std::string error;
    std::vector<ChangedDexelRay> changedRays;
    Aabb changedRegion;
};

// 一次并行布尔：对掩码非空射线执行 subtractIntervals；成功时 version+1。
MaskApplyResult subtractMask(TriDexelModel& model, const SweepMask& mask,
                             TaskPool& pool, const GeometryTolerance& tol);

class BatchSweepProcessor {
public:
    explicit BatchSweepProcessor(const GeometryTolerance& tol = {},
                                 const BatchSweepOptions& opts = {});

    BatchSweepResult apply(TriDexelModel& model,
                           const std::vector<BatchOperation>& ops,
                           TaskPool& pool,
                           ChunkManager* chunks = nullptr);

private:
    GeometryTolerance tol_;
    BatchSweepOptions opts_;
};

} // namespace camx::sim
