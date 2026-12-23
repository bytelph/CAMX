#pragma once

// GPU 回转母线解析修正采样器(技术方案 §7.3 / 论文 §4.2.1 的轮廓修正,Phase 3)。
//
// 在 Phase 2 的 GPU 深度采样管线基础上,把母线段参数(std430 UBO)与每个位姿的逆矩阵
// 上传到着色器,片元着色器对回转母线段做解析求交,消除离散网格的弦误差。输出与 CPU
// 参考 AnalyticSweepDepthSampler 对照(§7.5),二者只在 float 精度内一致。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Sweep/sweep_depth_result.h"
#include "Sim/Sweep/sweep_gpu.h"
#include "Sim/Sweep/sweep_roi.h"
#include "Sim/Tool/revolved_profile.h"
#include "Sim/Tool/tool_mesh.h"

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace camx::sim {

class SweepGpuCorrectedSampler {
public:
    // tol 用于把读回的 [bottom, top] 判定为有效区间(minIntervalLength)。
    explicit SweepGpuCorrectedSampler(const GeometryTolerance& tol = {});
    ~SweepGpuCorrectedSampler();

    SweepGpuCorrectedSampler(const SweepGpuCorrectedSampler&) = delete;
    SweepGpuCorrectedSampler& operator=(const SweepGpuCorrectedSampler&) = delete;

    bool available() const;
    const std::string& error() const;

    // Instanced 模板/位姿缓冲统计(Phase 6 / 审计 #2)。
    SweepGpuStats stats() const;

    // 异步提交：绘制 + PBO 回读 + fence，立即返回。
    SweepAsync submit(DexelAxis axis, const DexelGrid& modelGrid, const Aabb& sweptAabb,
                      const ToolProfile& profile, const ToolMesh& tool,
                      const std::vector<ToolPose>& poses,
                      const SweepSubmitInfo& info = {});

    // 等待 fence 并解析区间；currentVersion 不一致则丢弃。
    bool complete(SweepAsync& async, std::uint64_t timeoutNanos = ~0ull,
                  std::optional<std::uint64_t> currentVersion = std::nullopt);

    // 兼容旧接口：submit + complete(~0ull)。
    SweepDepthResult sample(DexelAxis axis, const DexelGrid& modelGrid, const Aabb& sweptAabb,
                            const ToolProfile& profile, const ToolMesh& tool,
                            const std::vector<ToolPose>& poses,
                            const SweepSubmitInfo& info = {});

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace camx::sim
