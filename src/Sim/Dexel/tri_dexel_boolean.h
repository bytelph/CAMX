#pragma once

// CPU Tri-Dexel 多区间布尔差(Phase 1,技术方案 §8)。
// 将扫掠体在某方向采样得到的区间集合从工件 Tri-Dexel 中减去(减材),记录实际变化
// 的射线,并以三方向事务方式原子提交(任一方向失败则整体回滚,§8.3)。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/changed_dexel_ray.h"
#include "Sim/Dexel/dexel_grid.h"

#include <cstdint>
#include <string>
#include <vector>

namespace camx::sim {

// 被移除区间 → 该射线的世界 AABB(u/v ±1 采样单元,深度取移除区间范围)。
// 供 TriDexelBoolean 与 ROI 就地快速路径共用，保证 changedBounds 完全一致。
Aabb removedRayWorldBounds(const DexelGrid& grid, DexelAxis axis, int u, int v,
                           const DexelIntervals& removed);

struct BooleanUpdateResult {
    bool ok = true;
    std::string error;                          // 非空表示失败原因
    std::vector<ChangedDexelRay> changedRays;   // 跨三方向、实际变化的射线
    std::uint64_t beforeVersion = 0;
    std::uint64_t afterVersion = 0;
};

class TriDexelBoolean {
public:
    explicit TriDexelBoolean(const GeometryTolerance& tol = {}) : tol_(tol) {}

    const GeometryTolerance& tolerance() const { return tol_; }

    // 对单方向网格就地执行差运算,记录实际变化的射线。
    // sweep 必须与 grid 同采样配置(否则返回 ok=false 且不改动 grid)。
    BooleanUpdateResult subtractAxis(DexelAxis axis, DexelGrid& grid,
                                     const DexelGrid& sweep);

    // 三方向原子提交:先在副本上执行三方向差,全部校验通过后提交并 version++。
    // 任一方向失败则整体回滚,model 保持不变。
    BooleanUpdateResult subtract(TriDexelModel& model, const TriDexelModel& sweep);

private:
    GeometryTolerance tol_;
};

} // namespace camx::sim
