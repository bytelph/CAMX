// 端点匹配判据回归(1.0 mm 粗网格台阶连桥问题)。
//
// 判据不允许把一条真实台阶(如铣槽 20→18)当成坡度连成一个斜 quad:
//   - 3+1 / 2+2 混合单元:台阶深度 2.0 = 2 × cell,旧判据(matchSlopeTolerance = 2.0,
//     按相邻 gap 链式聚类)会并成一簇;
//   - 非平面四角(边差 2.0 或双线性扭曲非零)即使相邻 gap 都小于容差也不能成面。
// 同时验证真正的连续斜面(边差 < 1.5 × cell)与 45° 对角平面
// (四角跨度 2×cell,但边差只有 1×cell)仍然生成 cap。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Surface/dexel_surface_reconstructor.h"
#include "Sim/Surface/surface_mesh.h"
#include "test_runner.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace {

using namespace camx::sim;

// 单个 1×1 cell 的 Z 向 Dexel:四角射线为 [0, endDepths[c]];
// 角序 c0=(0,0) c1=(1,0) c2=(0,1) c3=(1,1),与 emitCellCap 一致。
DexelGrid makeCellGrid(double step, const std::array<double, 4>& endDepths) {
    DexelGrid g;
    g.configure(2, 2, 0.0, 0.0, step, step);
    for (int c = 0; c < 4; ++c) {
        const int u = (c == 0 || c == 2) ? 0 : 1;
        const int v = c < 2 ? 0 : 1;
        g.mutableRay(u, v) = DexelIntervals{{0.0, endDepths[static_cast<std::size_t>(c)]}};
    }
    return g;
}

// 跨台阶的非竖直三角形:z 跨度 > maxSpan 且 |n_z| > 0.3。
std::size_t countBridging(const SurfaceMesh& mesh, double maxSpan = 1.5) {
    std::size_t n = 0;
    for (std::size_t i = 0; i < mesh.triangles.size(); ++i) {
        const auto& t = mesh.triangles[i];
        const Vec3 &a = mesh.positions[t[0]], &b = mesh.positions[t[1]],
                   &c = mesh.positions[t[2]];
        const double zmin = std::min({a.z, b.z, c.z});
        const double zmax = std::max({a.z, b.z, c.z});
        if (zmax - zmin > maxSpan && std::fabs(mesh.faceNormals[i].z) > 0.3) ++n;
    }
    return n;
}

} // namespace

int main() {
    const DexelSurfaceReconstructor rec(GeometryTolerance{});

    // 1) 3+1:三条 20、一条 18;1.0 mm 网格(台阶 = 2 × cell)不得连桥。
    {
        const DexelGrid g = makeCellGrid(1.0, {20.0, 20.0, 20.0, 18.0});
        const ReconstructionResult r = rec.reconstructAxis(g, DexelAxis::Z);
        CHECK(countBridging(r.mesh) == 0);
    }

    // 2) 2+2:对角切开,同样不得成为一张跨 18..20 的斜 quad。
    {
        const DexelGrid g = makeCellGrid(1.0, {18.0, 20.0, 18.0, 20.0});
        const ReconstructionResult r = rec.reconstructAxis(g, DexelAxis::Z);
        CHECK(countBridging(r.mesh) == 0);
    }

    // 3) 非平面四角:相邻 gap(0.6/0.8/0.6)都小于容差,但有一条 cell 边差 2.0、
    //    双线性扭曲非零;链式聚类不能把它串成一个斜面。
    {
        const DexelGrid g = makeCellGrid(1.0, {18.0, 19.4, 20.0, 18.6});
        const ReconstructionResult r = rec.reconstructAxis(g, DexelAxis::Z);
        CHECK(countBridging(r.mesh) == 0);
    }

    // 4) 连续斜面:边差 ≤ 0.6 < 1.5 × cell,仍应生成 2 个顶面三角形 + 2 个底面三角形。
    {
        const DexelGrid g = makeCellGrid(1.0, {18.6, 19.0, 19.4, 20.0});
        const ReconstructionResult r = rec.reconstructAxis(g, DexelAxis::Z);
        CHECK(r.mesh.triangles.size() == 4);
        std::size_t topTris = 0;
        for (std::size_t i = 0; i < r.mesh.triangles.size(); ++i) {
            const auto& t = r.mesh.triangles[i];
            const Vec3 &a = r.mesh.positions[t[0]], &b = r.mesh.positions[t[1]],
                       &c = r.mesh.positions[t[2]];
            const double zmin = std::min({a.z, b.z, c.z});
            const double zmax = std::max({a.z, b.z, c.z});
            if (zmin > 18.0 && zmax < 20.0 + 1e-9) ++topTris;
        }
        CHECK(topTris == 2);
    }

    // 5) 45° 对角平面(四角深度 20/19/19/18,跨度 2×cell):边差只有 1×cell,
    //    必须仍然成面——这是「只按簇宽收紧」会误伤、而边差 + 扭曲判据不会的案例。
    {
        const DexelGrid g = makeCellGrid(1.0, {20.0, 19.0, 19.0, 18.0});
        const ReconstructionResult r = rec.reconstructAxis(g, DexelAxis::Z);
        std::size_t topTris = 0;
        double minZ = 1e9, maxZ = -1e9;
        for (std::size_t i = 0; i < r.mesh.triangles.size(); ++i) {
            const auto& t = r.mesh.triangles[i];
            double zmin = 1e9, zmax = -1e9;
            for (int k = 0; k < 3; ++k) {
                const double z = r.mesh.positions[t[static_cast<std::size_t>(k)]].z;
                zmin = std::min(zmin, z);
                zmax = std::max(zmax, z);
            }
            if (zmin > 0.0) {
                ++topTris;
                minZ = std::min(minZ, zmin);
                maxZ = std::max(maxZ, zmax);
            }
        }
        CHECK(topTris == 2);
        CHECK_NEAR(minZ, 18.0, 1e-9);
        CHECK_NEAR(maxZ, 20.0, 1e-9);
    }

    return camx::test::reportAndExit();
}
