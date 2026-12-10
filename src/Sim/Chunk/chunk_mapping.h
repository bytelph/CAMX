#pragma once

// Dexel Ray → Chunk 映射(技术方案 §10.4 / §10.5)。纯函数,无状态。
//
// 关键点(§10.5):一条 Dexel 射线沿深度方向可能穿过多个 Chunk,不能只按射线平面位置
// 分配单个 Chunk。因此变化射线映射为「平面位置 ±1 采样单元 × 深度区间」的世界 AABB,
// 再按 floor((p-origin)/chunkSize) 展开为覆盖的 chunk 坐标范围。
//
// 保守性(§10.5 第一版):区间为空的射线(被完全切穿)深度范围取该方向整个材料深度,
// 保证不漏更新(多标记若干空 chunk);后续 Phase 6 再做精确范围过滤。

#include "Sim/Chunk/chunk_coord.h"
#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Dexel/changed_dexel_ray.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Sweep/dexel_projection.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace camx::sim {

// 世界坐标 → chunk 坐标(floor)。
inline ChunkCoord worldToChunk(const Vec3& p, const Vec3& origin, double chunkSize) {
    return {static_cast<int>(std::floor((p.x - origin.x) / chunkSize)),
            static_cast<int>(std::floor((p.y - origin.y) / chunkSize)),
            static_cast<int>(std::floor((p.z - origin.z) / chunkSize))};
}

// 世界 AABB → chunk 坐标范围(含端点)。
inline ChunkCoordRange aabbToChunkRange(const Aabb& b, const Vec3& origin, double chunkSize) {
    return {worldToChunk(b.min, origin, chunkSize), worldToChunk(b.max, origin, chunkSize)};
}

// 单方向网格的深度(材料)范围:所有射线区间 begin/end 的并集。空网格 → dMin > dMax。
inline void axisDepthExtent(const DexelGrid& grid, double& dMin, double& dMax) {
    dMin = std::numeric_limits<double>::infinity();
    dMax = -std::numeric_limits<double>::infinity();
    grid.forEachRay([&](const DexelIntervals& ivs) {
        for (const DexelInterval& iv : ivs) {
            if (iv.begin < dMin) dMin = iv.begin;
            if (iv.end > dMax) dMax = iv.end;
        }
    });
}

// 变化射线 → 受影响的 world AABB 核心(调用方提供深度范围,避免重复扫描)。
// fullDepthMin/fullDepthMax:该方向整个网格的材料深度范围(用于空区间射线的保守回退)。
inline Aabb changedRayWorldAabb(const ChangedDexelRay& ray, const DexelGrid& grid,
                                double fullDepthMin, double fullDepthMax) {
    // 布尔差已给出「实际移除材料」的世界 AABB:直接使用,避免用剩余材料范围漏掉
    // 被切除区域(尤其整条射线被切空 / 角部切除)。
    if (!ray.changedBounds.empty()) {
        return ray.changedBounds;
    }
    const AxisProjection pr = axisProjection(ray.axis);
    const double u = grid.uMin + static_cast<double>(ray.u) * grid.du;
    const double v = grid.vMin + static_cast<double>(ray.v) * grid.dv;

    double dMin, dMax;
    const DexelIntervals& ivs = grid.ray(static_cast<int>(ray.u), static_cast<int>(ray.v));
    if (ivs.empty()) {
        dMin = fullDepthMin;
        dMax = fullDepthMax;
    } else {
        dMin = ivs.front().begin;
        dMax = ivs.front().end;
        for (const DexelInterval& iv : ivs) {
            dMin = std::min(dMin, iv.begin);
            dMax = std::max(dMax, iv.end);
        }
    }
    if (dMin > dMax) { // 该方向完全无材料
        Aabb e;
        e.min = Vec3{1.0, 0.0, 0.0};
        e.max = Vec3{0.0, -1.0, 0.0};
        return e;
    }

    const double uu[2] = {u - grid.du, u + grid.du};
    const double vv[2] = {v - grid.dv, v + grid.dv};
    Vec3 lo{0.0, 0.0, 0.0};
    Vec3 hi{0.0, 0.0, 0.0};
    lo[pr.uAxis] = uu[0];
    hi[pr.uAxis] = uu[1];
    lo[pr.vAxis] = vv[0];
    hi[pr.vAxis] = vv[1];
    lo[pr.depthAxis] = dMin;
    hi[pr.depthAxis] = dMax;
    return {lo, hi};
}

// 便捷重载:自行扫描该方向深度范围(空区间射线保守回退到全材料深度)。
inline Aabb changedRayWorldAabb(const ChangedDexelRay& ray, const DexelGrid& grid) {
    double dMin, dMax;
    axisDepthExtent(grid, dMin, dMax);
    return changedRayWorldAabb(ray, grid, dMin, dMax);
}

// 三向 Dexel 模型的 world AABB(用于全量重建 / 候选标记)。
inline Aabb triDexelModelAabb(const TriDexelModel& model) {
    Aabb b;
    bool first = true;
    for (DexelAxis axis : kAllAxes) {
        const DexelGrid& g = model.grid(axis);
        if (g.uCount < 1 || g.vCount < 1) continue;
        double dMin, dMax;
        axisDepthExtent(g, dMin, dMax);
        if (dMin > dMax) continue; // 该方向无材料

        const AxisProjection pr = axisProjection(axis);
        const double uLo = g.uMin;
        const double uHi = g.uMin + static_cast<double>(g.uCount - 1) * g.du;
        const double vLo = g.vMin;
        const double vHi = g.vMin + static_cast<double>(g.vCount - 1) * g.dv;
        Vec3 lo{0.0, 0.0, 0.0};
        Vec3 hi{0.0, 0.0, 0.0};
        lo[pr.uAxis] = uLo;
        hi[pr.uAxis] = uHi;
        lo[pr.vAxis] = vLo;
        hi[pr.vAxis] = vHi;
        lo[pr.depthAxis] = dMin;
        hi[pr.depthAxis] = dMax;

        if (first) {
            b.min = lo;
            b.max = hi;
            first = false;
        } else {
            b.min.x = std::min(b.min.x, lo.x);
            b.min.y = std::min(b.min.y, lo.y);
            b.min.z = std::min(b.min.z, lo.z);
            b.max.x = std::max(b.max.x, hi.x);
            b.max.y = std::max(b.max.y, hi.y);
            b.max.z = std::max(b.max.z, hi.z);
        }
    }
    if (first) {
        b.min = Vec3{0.0, 0.0, 0.0};
        b.max = Vec3{-1.0, -1.0, -1.0};
    }
    return b;
}

} // namespace camx::sim
