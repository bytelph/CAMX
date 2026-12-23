#pragma once

// CPU 精确扫掠深度采样(技术方案 §6.6 的 CPU 对照、§17.2 的基准、设计 §6)。
// 对每条 Dexel 射线与离散刀具网格逐三角形求交(Möller–Trumbore,双面),按命中的
// 进入/离开朝向配对成零个或多个材料区间(支持一条射线穿过多个分离实体)。
// GPU 采样与它使用同一份离散网格/位姿,故二者应在容差内一致。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Sweep/sweep_depth_result.h"
#include "Sim/Sweep/sweep_roi.h"
#include "Sim/Tool/tool_mesh.h"

namespace camx::sim {

class TaskPool;

class SweepDepthSampler {
public:
    struct Config {
        int angularSubdiv = 48;          // 回转角度细分(与网格生成一致,仅用于默认网格)
        double hitClusterEpsilon = 1e-7; // 同深度命中聚簇容差(mm)
        double tangentEpsilon = 1e-9;    // |n·d| 下限:低于此值视为相切,丢弃
    };

    explicit SweepDepthSampler(const GeometryTolerance& tol = {}, const Config& cfg = {},
                               TaskPool* pool = nullptr)
        : tol_(tol), cfg_(cfg), pool_(pool) {}

    SweepDepthResult sample(DexelAxis axis, const DexelGrid& modelGrid, const Aabb& sweptAabb,
                            const ToolMesh& tool,
                            const std::vector<ToolPose>& poses) const;

private:
    GeometryTolerance tol_;
    Config cfg_;
    TaskPool* pool_ = nullptr;
};

} // namespace camx::sim
