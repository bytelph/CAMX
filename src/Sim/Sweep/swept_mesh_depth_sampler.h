#pragma once

// 连续扫掠网格 → Dexel 深度区间(论文算法 3-1)。
//
// 对每条 Dexel 射线与扫掠体三角网格做 Möller–Trumbore 求交,收集交点深度,
// 排序+去重后按连续成对形成 [begin,end] 区间。扫掠网格顶部可开放(高于毛坯):
// 只有当射线方向接近该开放边界法矢(刀轴)时,奇数交点才在远端补网格深度上界;
// 其余方向的奇数交点属于掠射/数值伪影,直接丢弃(补上界会误删材料)。
//
// Qt-free / OCCT-free。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Sweep/sweep_depth_result.h"
#include "Sim/Sweep/sweep_roi.h"

namespace camx::sim {

class TaskPool;

class SweptMeshDepthSampler {
public:
    explicit SweptMeshDepthSampler(const GeometryTolerance& tol = {},
                                   TaskPool* pool = nullptr)
        : tol_(tol), pool_(pool) {}

    // openNormal:扫掠网格开放边界的法矢(默认 +Z,即竖直刀轴)。
    SweepDepthResult sample(DexelAxis axis, const DexelGrid& modelGrid,
                            const Aabb& sweptAabb, const TriMesh& mesh,
                            const Vec3& openNormal = Vec3{0, 0, 1},
                            bool ballEnd = false) const;

private:
    GeometryTolerance tol_;
    TaskPool* pool_ = nullptr;
};

} // namespace camx::sim
