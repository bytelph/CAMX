#pragma once

// CPU 解析修正参考采样器(技术方案 §7.3 的 CPU 对照、§17.2 的「修正后」基准,Phase 3)。
//
// 先按离散网格求候选区间(复用 SweepDepthSampler),再对每条被覆盖且已证明单区间的
// 射线、每个位姿、每个母线段用解析求交(见 Tool/analytic_surface.h)把离散深度修正到
// 解析表面;多区间射线保留栅格结果并计入 warning。GPU 修正后的深度与本采样器对照,
// 应只在 float 精度内一致(§7.5「GPU 结果与 CPU double 版本对照」)。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Sweep/sweep_depth_result.h"
#include "Sim/Sweep/sweep_roi.h"
#include "Sim/Tool/analytic_surface.h"
#include "Sim/Tool/tool_mesh.h"

namespace camx::sim {

class AnalyticSweepDepthSampler {
public:
    explicit AnalyticSweepDepthSampler(const GeometryTolerance& tol = {},
                                       const AnalyticConfig& cfg = {})
        : tol_(tol), cfg_(cfg) {}

    SweepDepthResult sample(DexelAxis axis, const DexelGrid& modelGrid, const Aabb& sweptAabb,
                            const ToolProfile& profile, const ToolMesh& tool,
                            const std::vector<ToolPose>& poses) const;

private:
    GeometryTolerance tol_;
    AnalyticConfig cfg_;
};

} // namespace camx::sim
