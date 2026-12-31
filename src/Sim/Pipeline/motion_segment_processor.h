#pragma once

// 单个 NC 运动段的端到端处理器(设计 §9 / 方案 §15.1)。
//
// process():   位姿 SLERP 插值 → 扫掠 AABB → 三向采样 → 校验 → 事务布尔 →
//              变化区域 → Dirty Chunk 标记。
// processPoses: 跳过插值,直接处理已离散位姿(供 SweepBatch / 测试使用)。
// applySweepResults: 只做事务阶段(校验 + 布尔 + 变化区域 + Chunk)。
//
// 采样选择(设计 §9):分类器证明单区间且 useGpu 时优先 GPU(修正采样器 → 基础采样器),
// GPU 结果为空或校验失败则回退 CPU 精确多区间;否则直接用 CPU 精确多区间。
// 任一方向校验失败 → Rejected,且 TriDexelModel 完全不变(事务原子性)。

#include "Sim/Chunk/chunk_manager.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/tri_dexel_boolean.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Pipeline/motion_segment_types.h"
#include "Sim/Sweep/sweep_depth_sampler.h"
#include "Sim/Sweep/sweep_gpu.h"
#include "Sim/Sweep/sweep_gpu_corrected.h"
#include "Sim/Sweep/swept_mesh_depth_sampler.h"
#include "Sim/Tool/revolved_profile.h"
#include "Sim/Tool/tool_mesh.h"

#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <vector>

namespace camx::sim {

class TaskPool;

class MotionSegmentProcessor {
public:
    explicit MotionSegmentProcessor(const GeometryTolerance& tol = {},
                                    const MotionSegmentOptions& options = {},
                                    TaskPool* pool = nullptr);

    MotionSegmentResult process(TriDexelModel& model, const ToolProfile& profile,
                                const ToolMesh& tool, const ToolPose& start,
                                const ToolPose& end, std::uint64_t segmentId,
                                ChunkManager* chunks = nullptr);

    MotionSegmentResult processPoses(TriDexelModel& model, const ToolProfile& profile,
                                     const ToolMesh& tool,
                                     const std::vector<ToolPose>& poses,
                                     std::uint64_t segmentId,
                                     ChunkManager* chunks = nullptr);

    MotionSegmentResult applySweepResults(TriDexelModel& model,
                                          const std::array<SweepDepthResult, 3>& results,
                                          std::uint64_t segmentId,
                                          ChunkManager* chunks = nullptr);

    void setLinearStep(double step) { options_.interpolation.maxLinearStep = step; }
    const MotionSegmentOptions& options() const { return options_; }

    // 可选：预先并行构建的每段连续扫掠网格（按 segmentId 索引）。
    void setSweptMeshCache(
        std::shared_ptr<const std::map<std::uint64_t, SweptVolumeMesh>> cache) {
        sweptCache_ = std::move(cache);
    }

    bool gpuAvailable();
    SweepGpuStats gpuStats() const;

private:
    void ensureGpu();

    GeometryTolerance tol_;
    MotionSegmentOptions options_;
    std::shared_ptr<const std::map<std::uint64_t, SweptVolumeMesh>> sweptCache_;
    TaskPool* pool_ = nullptr;
    SweepDepthSampler cpu_;
    SweptMeshDepthSampler meshSampler_;
    TriDexelBoolean boolean_;
    std::unique_ptr<SweepGpuSampler> gpu_;
    std::unique_ptr<SweepGpuCorrectedSampler> corrected_;
};

} // namespace camx::sim
