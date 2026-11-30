#include "Sim/sdf_grid.h"

#include "Sim/bvh.h"
#include "Sim/distance_field.h"
#include "Sim/sweep.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace camx::sim {

namespace {

// 点到 AABB 的距离(点在盒内时为 0)。
double distanceToAabb(const Aabb& b, const Vec3& p) {
    const double dx = std::max({b.min.x - p.x, 0.0, p.x - b.max.x});
    const double dy = std::max({b.min.y - p.y, 0.0, p.y - b.max.y});
    const double dz = std::max({b.min.z - p.z, 0.0, p.z - b.max.z});
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

} // namespace

void SdfGrid::initialize(const TriMesh& mesh, int resolution) {
    sdf_.clear();
    res_ = std::max(1, resolution);
    bounds_ = mesh.boundingBox();
    const Vec3 ext = bounds_.extent();
    const double side = std::max({ext.x, ext.y, ext.z});
    if (side <= 0.0) {
        res_ = 0;
        cell_ = 0.0;
        return;
    }
    bounds_.max = bounds_.min + Vec3(side, side, side);
    cell_ = side / double(res_);

    const std::size_t n = std::size_t(res_) + 1;
    const std::size_t total = n * n * n;
    sdf_.assign(total, 0.0);

    // 预建 BVH,把 O(点×三角) 的暴力点-三角距离 / 内外射线判定降到 O(点×log 三角)。
    // 每个网格点独立(写入互不重叠),扁平化为一维循环以便并行(OpenMP 可选)。
    // idx 的线性顺序与 index(i,j,k) 一致:i 为最高位,k 为最低位。
    const TriangleBvh bvh(mesh);
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (std::ptrdiff_t idx = 0; idx < std::ptrdiff_t(total); ++idx) {
        const std::ptrdiff_t nn = std::ptrdiff_t(n);
        const int i = int(idx / (nn * nn));
        const int j = int((idx / nn) % nn);
        const int k = int(idx % nn);
        sdf_[std::size_t(idx)] = bvh.signedDistance(gridPoint(i, j, k));
    }
}

std::size_t SdfGrid::index(int i, int j, int k) const {
    return (std::size_t(i) * std::size_t(res_ + 1) + std::size_t(j)) *
               std::size_t(res_ + 1) +
           std::size_t(k);
}

Vec3 SdfGrid::gridPoint(int i, int j, int k) const {
    return bounds_.min + Vec3(double(i) * cell_, double(j) * cell_, double(k) * cell_);
}

double SdfGrid::sampleSdf(const Vec3& p) const {
    if (sdf_.empty()) return std::numeric_limits<double>::infinity();
    const Vec3 mn = bounds_.min, mx = bounds_.max;
    if (p.x < mn.x || p.x > mx.x || p.y < mn.y || p.y > mx.y || p.z < mn.z ||
        p.z > mx.z) {
        return std::numeric_limits<double>::infinity();
    }

    const double fx = (p.x - mn.x) / cell_;
    const double fy = (p.y - mn.y) / cell_;
    const double fz = (p.z - mn.z) / cell_;

    int i = int(fx), j = int(fy), k = int(fz);
    i = std::clamp(i, 0, res_ - 1);
    j = std::clamp(j, 0, res_ - 1);
    k = std::clamp(k, 0, res_ - 1);
    const double tx = fx - i, ty = fy - j, tz = fz - k;

    auto lerp = [](double a, double b, double t) { return a + (b - a) * t; };
    const double c00 = lerp(value(i, j, k), value(i + 1, j, k), tx);
    const double c10 = lerp(value(i, j + 1, k), value(i + 1, j + 1, k), tx);
    const double c01 = lerp(value(i, j, k + 1), value(i + 1, j, k + 1), tx);
    const double c11 = lerp(value(i, j + 1, k + 1), value(i + 1, j + 1, k + 1), tx);
    const double c0 = lerp(c00, c10, ty);
    const double c1 = lerp(c01, c11, ty);
    return lerp(c0, c1, tz);
}

void SdfGrid::subtractSweptTool(const Tool& tool, const Posture& from,
                                const Posture& to, double stepSize) {
    if (sdf_.empty()) return;

    // CSG 差集:SDF = max(SDF_毛坯, -SDF_扫掠刀具)。
    // 窄带裁剪(P7):扫掠体包围盒之外、且到包围盒距离已超过当前 SDF 深度的点,刀具
    // 表面不会成为其新的最近表面(-sweptToolSdf <= v),结果不变,可安全跳过 —— 精确。
    const Aabb cutBounds = sweptToolBounds(tool, from, to, stepSize);

    const std::size_t n = std::size_t(res_) + 1;
    const std::size_t total = n * n * n;
#ifdef _OPENMP
#pragma omp parallel for schedule(dynamic)
#endif
    for (std::ptrdiff_t idx = 0; idx < std::ptrdiff_t(total); ++idx) {
        const std::ptrdiff_t nn = std::ptrdiff_t(n);
        const int i = int(idx / (nn * nn));
        const int j = int((idx / nn) % nn);
        const int k = int(idx % nn);
        const Vec3 p = gridPoint(i, j, k);
        double& v = sdf_[std::size_t(idx)];
        const double bd = distanceToAabb(cutBounds, p);
        if (bd > 0.0 && bd >= -v) continue;  // 包围盒外且不受影响
        const double s = sweptToolSdf(tool, from, to, stepSize, p);
        v = std::max(v, -s);
    }
}

} // namespace camx::sim
