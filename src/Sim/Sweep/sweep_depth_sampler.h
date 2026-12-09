#pragma once

// CPU 参考扫掠深度采样(技术方案 §6.6 的 CPU 对照、§17.2 的基准)。
// 对每条 Dexel 射线与离散刀具网格逐三角形求交(Möller–Trumbore,双面),取最小/最大
// 深度作为 [bottom, top]。GPU 采样与它使用同一份离散网格/位姿,故二者应在容差内一致。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Sweep/sweep_depth_result.h"
#include "Sim/Sweep/sweep_roi.h"
#include "Sim/Tool/tool_mesh.h"

namespace camx::sim {

class SweepDepthSampler {
public:
    struct Config {
        int angularSubdiv = 48; // 回转角度细分(与网格生成一致,仅用于默认网格)
    };

    explicit SweepDepthSampler(const GeometryTolerance& tol = {}, const Config& cfg = {})
        : tol_(tol), cfg_(cfg) {}

    SweepDepthResult sample(DexelAxis axis, const DexelGrid& modelGrid, const Aabb& sweptAabb,
                            const ToolMesh& tool,
                            const std::vector<ToolPose>& poses) const;

private:
    GeometryTolerance tol_;
    Config cfg_;
};

} // namespace camx::sim
