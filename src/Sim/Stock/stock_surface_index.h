#pragma once

// 原始毛坯曲面空间索引(Sim 层，Qt-free)。
//
// 用于把仿真重建出的显示网格区分为「仍是原始毛坯表面」(毛坯色) 与「切削后的
// 新表面」(切削色)，以及为显示侧修棱提供到原始毛坯曲面的最近点投影。
// 对异形毛坯(圆柱/半圆柱/自由曲面)不能只用包围盒 6 个面判断，而要对原始 STL
// 三角形做点-三角形距离 + 法向一致性查询。

#include "Sim/Common/sim_types.h"

#include <cstdint>
#include <unordered_map>
#include <vector>

namespace camx::sim {

class StockSurfaceIndex {
public:
    struct Tri {
        Vec3 a;
        Vec3 b;
        Vec3 c;
        Vec3 n; // 单位法向
    };

    // 按原始毛坯网格构建索引；tol 为点到原毛坯曲面距离容差。
    void build(const TriMesh& mesh, double tolerance);

    // 推荐容差:包围盒对角线的 1.5e-4，钳制在 [0.02, 0.2] mm。
    static double defaultTolerance(const TriMesh& mesh);

    // p 是否落在原始毛坯曲面上(距离 <= tolerance 且法向夹角余弦 >= 0.35)。
    bool onSurface(const Vec3& p, const Vec3& queryNormal) const;

    bool onSurface(const Vec3& p, const Vec3& queryNormal, Vec3* surfaceNormal) const;

    // 求 p 在原始毛坯曲面上的最近点；仅当最近距离 <= maxDist 时返回 true。
    bool closestPoint(const Vec3& p, Vec3& out, double maxDist) const;

    bool verticalHit(const Vec3& p, double lo, double hi, double& z) const;

    bool empty() const { return tris_.empty(); }
    double tolerance() const { return tolerance_; }
    const Aabb& bounds() const { return bounds_; }

private:
    static std::uint64_t bucketKey(int ix, int iy, int iz);
    static double pointTriangleDistSq(const Vec3& p, const Vec3& a, const Vec3& b,
                                      const Vec3& c);
    static Vec3 closestPointOnTriangle(const Vec3& p, const Vec3& a, const Vec3& b,
                                       const Vec3& c);

    std::vector<Tri> tris_;
    std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> buckets_;
    Vec3 origin_{0.0, 0.0, 0.0};
    double cell_ = 1.0;
    double tolerance_ = 1.0;
    Aabb bounds_{};
};

} // namespace camx::sim
