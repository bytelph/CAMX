// 统一边界拓扑表面重建(算法文档 V1.0 Phase 2/3)单元测试。
//
// 覆盖:统一 lattice 派生、8 角占用边界单元识别、网格边交点、边界环追踪、
// 约束三角剖分、全局顶点归并。夹具沿用 test_surface_reconstruction.cpp 的解析
// Tri-Dexel 构造(立方体 / 双板 / 球 / 圆柱 / 相位偏移)。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Surface/dexel_surface_reconstructor.h"
#include "Sim/Surface/surface_mesh.h"
#include "Sim/Surface/unified_boundary_surface.h"
#include "test_runner.h"

#include <cmath>
#include <cstdio>
#include <functional>
#include <vector>

namespace {

using namespace camx::sim;

std::vector<double> linspace(double lo, double hi, int n) {
    std::vector<double> s(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i)
        s[static_cast<std::size_t>(i)] = lo + (hi - lo) * static_cast<double>(i) / (n - 1.0);
    return s;
}

std::vector<double> uniform(double lo, double step, int n) {
    std::vector<double> s(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) s[static_cast<std::size_t>(i)] = lo + step * i;
    return s;
}

DexelGrid buildGrid(const std::vector<double>& su, const std::vector<double>& sv,
                    const std::function<DexelIntervals(double, double)>& f) {
    DexelGrid g;
    g.configure(static_cast<int>(su.size()), static_cast<int>(sv.size()), su.front(), sv.front(),
                su.size() > 1 ? su[1] - su[0] : 0.0, sv.size() > 1 ? sv[1] - sv[0] : 0.0);
    for (int j = 0; j < static_cast<int>(sv.size()); ++j)
        for (int i = 0; i < static_cast<int>(su.size()); ++i)
            g.mutableRay(i, j) = f(su[static_cast<std::size_t>(i)], sv[static_cast<std::size_t>(j)]);
    return g;
}

TriDexelModel makeModel(const std::vector<double>& sx, const std::vector<double>& sy,
                        const std::vector<double>& sz,
                        const std::function<DexelIntervals(double, double)>& zI,
                        const std::function<DexelIntervals(double, double)>& xI,
                        const std::function<DexelIntervals(double, double)>& yI) {
    TriDexelModel m;
    m.zGrid = buildGrid(sx, sy, zI);
    m.xGrid = buildGrid(sy, sz, xI);
    m.yGrid = buildGrid(sx, sz, yI);
    return m;
}

TriDexelModel makeCube(double lo, double hi, int n) {
    const std::vector<double> s = linspace(lo, hi, n);
    const auto all = [lo, hi](double, double) { return DexelIntervals{{lo, hi}}; };
    return makeModel(s, s, s, all, all, all);
}

TriDexelModel makeTwoSlabs(double a, double b, const std::vector<double>& sx,
                           const std::vector<double>& sy, const std::vector<double>& sz) {
    const auto zI = [a, b](double, double) { return DexelIntervals{{0.0, a}, {b, 1.0}}; };
    const auto inSlab = [a, b](double z) { return (z >= 0.0 && z <= a) || (z >= b && z <= 1.0); };
    const auto xI = [inSlab](double, double z) {
        return inSlab(z) ? DexelIntervals{{0.0, 1.0}} : DexelIntervals{};
    };
    const auto yI = [inSlab](double, double z) {
        return inSlab(z) ? DexelIntervals{{0.0, 1.0}} : DexelIntervals{};
    };
    return makeModel(sx, sy, sz, zI, xI, yI);
}

TriDexelModel makeSphere(const Vec3& c, double R, const std::vector<double>& sx,
                         const std::vector<double>& sy, const std::vector<double>& sz) {
    auto disk = [](double a, double b, double R) {
        const double d2 = R * R - a * a - b * b;
        if (d2 <= 0.0) return DexelIntervals{};
        const double d = std::sqrt(d2);
        return DexelIntervals{{-d, d}};
    };
    const auto zI = [c, R, disk](double x, double y) {
        const auto iv = disk(x - c.x, y - c.y, R);
        if (iv.empty()) return iv;
        return DexelIntervals{{c.z + iv[0].begin, c.z + iv[0].end}};
    };
    const auto xI = [c, R, disk](double y, double z) {
        const auto iv = disk(y - c.y, z - c.z, R);
        if (iv.empty()) return iv;
        return DexelIntervals{{c.x + iv[0].begin, c.x + iv[0].end}};
    };
    const auto yI = [c, R, disk](double x, double z) {
        const auto iv = disk(x - c.x, z - c.z, R);
        if (iv.empty()) return iv;
        return DexelIntervals{{c.y + iv[0].begin, c.y + iv[0].end}};
    };
    return makeModel(sx, sy, sz, zI, xI, yI);
}

TriDexelModel makeCylinder(double R, double z0, double z1, const std::vector<double>& sx,
                           const std::vector<double>& sy, const std::vector<double>& sz) {
    const auto zI = [R, z0, z1](double x, double y) {
        return (x * x + y * y <= R * R) ? DexelIntervals{{z0, z1}} : DexelIntervals{};
    };
    const auto lateral = [R](double q) {
        const double d2 = R * R - q * q;
        if (d2 < 0.0) return DexelIntervals{};
        const double d = std::sqrt(d2);
        return DexelIntervals{{-d, d}};
    };
    const auto xI = [&, z0, z1](double y, double z) {
        if (z < z0 || z > z1) return DexelIntervals{};
        return lateral(y);
    };
    const auto yI = [&, z0, z1](double x, double z) {
        if (z < z0 || z > z1) return DexelIntervals{};
        return lateral(x);
    };
    return makeModel(sx, sy, sz, zI, xI, yI);
}

SurfaceReconstructionConfig unifiedConfig() {
    SurfaceReconstructionConfig cfg;
    cfg.extraction = SurfaceExtractionMode::UnifiedBoundaryLoop;
    return cfg;
}

void checkNoDuplicateNormalsFlip(const SurfaceMesh& mesh, const GeometryTolerance& tol) {
    const MeshValidationReport rep = validateMesh(mesh, tol);
    CHECK(rep.finiteCoords);
    CHECK(rep.indicesInRange);
    CHECK(rep.degenerateTriangles == 0);
    CHECK(rep.duplicateFaces == 0);
}

} // namespace

int main() {
    using namespace camx::sim;

    const GeometryTolerance tol;
    const SurfaceReconstructionConfig cfg = unifiedConfig();

    // ---- 1) 轴对齐立方体:边界环路径闭合、体积精确、8 顶点 12 三角形 ----
    {
        const TriDexelModel m = makeCube(0.0, 1.0, 2);
        const DexelSurfaceReconstructor rec(tol, cfg);
        const ReconstructionResult r = rec.reconstruct(m);
        const MeshValidationReport rep = validateMesh(r.mesh, tol);
        CHECK(rep.watertight);
        CHECK(rep.openEdges == 0);
        CHECK(rep.nonManifoldEdges == 0);
        CHECK(rep.degenerateTriangles == 0);
        CHECK(rep.duplicateFaces == 0);
        CHECK(r.mesh.positions.size() == 8);
        CHECK(r.mesh.triangles.size() == 12);
        CHECK_NEAR(rep.signedVolume, 1.0, 1e-9);

        // 细网格仍是闭合实体,体积精确。
        const TriDexelModel m5 = makeCube(0.0, 1.0, 5);
        const ReconstructionResult r5 = rec.reconstruct(m5);
        const MeshValidationReport rep5 = validateMesh(r5.mesh, tol);
        CHECK(rep5.watertight);
        CHECK_NEAR(rep5.signedVolume, 1.0, 1e-9);
    }

    // ---- 2) 双板(多区间):两个闭合分量,总体积 0.5 ----
    {
        const std::vector<double> s = linspace(0.0, 1.0, 5);
        const TriDexelModel m = makeTwoSlabs(0.25, 0.75, s, s, s);
        const DexelSurfaceReconstructor rec(tol, cfg);
        const ReconstructionResult r = rec.reconstruct(m);
        const MeshValidationReport rep = validateMesh(r.mesh, tol);
        CHECK(rep.watertight);
        CHECK(rep.degenerateTriangles == 0);
        CHECK(rep.duplicateFaces == 0);
        CHECK_NEAR(rep.signedVolume, 0.5, 1e-9);
        CHECK_NEAR(r.mesh.bounds.min.z, 0.0, 1e-12);
        CHECK_NEAR(r.mesh.bounds.max.z, 1.0, 1e-12);
    }

    // ---- 3) 球:顶点落在解析曲面,外法向,无退化 ----
    {
        const std::vector<double> s = linspace(-1.0, 1.0, 5);
        const TriDexelModel m = makeSphere(Vec3{0.0, 0.0, 0.0}, 1.0, s, s, s);
        const DexelSurfaceReconstructor rec(tol, cfg);
        const ReconstructionResult r = rec.reconstruct(m);
        checkNoDuplicateNormalsFlip(r.mesh, tol);
        CHECK(!r.mesh.triangles.empty());
        for (const Vec3& p : r.mesh.positions) CHECK_NEAR(p.length(), 1.0, 1e-9);
        for (std::size_t i = 0; i < r.mesh.triangles.size(); ++i) {
            const auto& t = r.mesh.triangles[i];
            const Vec3 cen = (r.mesh.positions[t[0]] + r.mesh.positions[t[1]] +
                              r.mesh.positions[t[2]]) /
                             3.0;
            CHECK(r.mesh.faceNormals[i].dot(cen.normalized()) > 0.5);
        }
        CHECK(validateMesh(r.mesh, tol).watertight);
        ReconstructionResult uout;
        UnifiedBoundaryStats ust;
        const UnifiedBoundaryReconstructor urec(tol);
        CHECK(urec.build(m, nullptr, uout, &ust));
        CHECK(ust.triangles == r.mesh.triangles.size());
        std::printf("sphere: tris=%zu openEdges=%zu nonManifold=%zu boundary=%zu invalid=%zu "
                    "ambig=%zu clamped=%zu\n",
                    r.mesh.triangles.size(), validateMesh(r.mesh, tol).openEdges,
                    validateMesh(r.mesh, tol).nonManifoldEdges, ust.boundaryCells,
                    ust.invalidCells, ust.ambiguousFaces, ust.clampedEdgeNodes);
    }

    // ---- 4) 圆柱(网格与圆/轴线对齐):无 X/Y 重复面、无穿透、顶点在曲面上 ----
    {
        const std::vector<double> sxy = linspace(-1.0, 1.0, 5);
        const std::vector<double> sz = linspace(0.0, 2.0, 5);
        const TriDexelModel m = makeCylinder(1.0, 0.0, 2.0, sxy, sxy, sz);
        const DexelSurfaceReconstructor rec(tol, cfg);
        const ReconstructionResult r = rec.reconstruct(m);
        checkNoDuplicateNormalsFlip(r.mesh, tol);
        CHECK(validateMesh(r.mesh, tol).watertight);
        CHECK(validateMesh(r.mesh, tol).nonManifoldEdges == 0);
        for (const Vec3& p : r.mesh.positions) {
            const double rho = std::hypot(p.x, p.y);
            const bool onCap = std::fabs(p.z) < 1e-9 || std::fabs(p.z - 2.0) < 1e-9;
            const bool onLat = std::fabs(rho - 1.0) < 1e-9;
            CHECK(onCap || onLat);
        }
        std::printf("cylinder: tris=%zu openEdges=%zu nonManifold=%zu\n",
                    r.mesh.triangles.size(), validateMesh(r.mesh, tol).openEdges,
                    validateMesh(r.mesh, tol).nonManifoldEdges);
    }

    // ---- 5) 随机相位:网格原点偏移后仍能重建,不依赖网格对齐 ----
    {
        const double delta = 0.5;
        const double ox = 0.2 * delta, oy = 0.3 * delta, oz = 0.1 * delta;
        const std::vector<double> sx = uniform(-1.5 + ox, delta, 7);
        const std::vector<double> sy = uniform(-1.5 + oy, delta, 7);
        const std::vector<double> sz = uniform(-0.5 + oz, delta, 7); // 覆盖 z∈[0,2] 两侧空气层
        const TriDexelModel m = makeCylinder(1.0, 0.0, 2.0, sx, sy, sz);
        const DexelSurfaceReconstructor rec(tol, cfg);
        const ReconstructionResult r = rec.reconstruct(m);
        checkNoDuplicateNormalsFlip(r.mesh, tol);
        CHECK(validateMesh(r.mesh, tol).watertight);
        CHECK(validateMesh(r.mesh, tol).nonManifoldEdges == 0);
        CHECK(!r.mesh.triangles.empty());
        for (const Vec3& p : r.mesh.positions) {
            const double rho = std::hypot(p.x, p.y);
            const bool onCap = std::fabs(p.z) < 1e-9 || std::fabs(p.z - 2.0) < 1e-9;
            const bool onLat = std::fabs(rho - 1.0) < 1e-9;
            CHECK(onCap || onLat);
        }
        std::printf("cylinder offset: tris=%zu openEdges=%zu nonManifold=%zu\n",
                    r.mesh.triangles.size(), validateMesh(r.mesh, tol).openEdges,
                    validateMesh(r.mesh, tol).nonManifoldEdges);
    }

    // ---- 6) 非统一网格:统一路径回退到四棱柱 cap,并保留警告 ----
    {
        TriDexelModel m = makeCube(0.0, 1.0, 3);
        m.yGrid.uMin += 0.1; // 破坏 X 原点一致性
        const DexelSurfaceReconstructor rec(tol, cfg);
        const ReconstructionResult r = rec.reconstruct(m);
        CHECK(!r.warnings.empty());
        CHECK(!r.mesh.triangles.empty()); // 回退 cap 路径仍可生成网格
    }

    return camx::test::reportAndExit();
}
