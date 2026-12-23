// Phase 4 单元测试:Dexel 边界与四棱柱表面重建(技术方案 §9、§18 Phase 4)。
//
// 覆盖 Phase 4 交付物:
//   1) 端点提取(BoundarySample)
//   2) 相邻射线区间匹配(按端点深度聚类,非区间序号)
//   3) 候选四棱柱顶/底面片生成
//   4) 重叠/交叠面处理(焊接 + 完全重复面去重)
//   5) XYZ 方向可靠性筛选与互补(法线 |dot(n,axis)| 阈值)
//   6) 网格焊接、法线、拓扑验证(validateMesh)
//   7) 基准几何测试(轴对齐立方体 / 球 / 圆柱 / 多区间双板)
//
// 基准形状的 Tri-Dexel 由解析区间直接构造(非网格光栅化),因此端点/体积/覆盖断言
// 可对照闭式真值;曲面(球/圆柱)因三向补片在方向交界处存在非完全重合的重叠三角剖分,
// 不做闭合体积断言(见报告「已知局限」),改用「顶点落在曲面 + 外法向 + 包围盒 + 无退化」验证。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Surface/boundary_sample.h"
#include "Sim/Surface/dexel_surface_reconstructor.h"
#include "Sim/Surface/surface_mesh.h"
#include "test_runner.h"

#include <cmath>
#include <cstdio>
#include <functional>
#include <vector>

namespace {

using camx::sim::DexelAxis;
using camx::sim::DexelGrid;
using camx::sim::DexelInterval;
using camx::sim::DexelIntervals;
using camx::sim::IntervalSide;
using camx::sim::TriDexelModel;
using camx::sim::Vec3;

std::vector<double> linspace(double lo, double hi, int n) {
    std::vector<double> s(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i)
        s[static_cast<std::size_t>(i)] = lo + (hi - lo) * static_cast<double>(i) / (n - 1.0);
    return s;
}

// 由均匀采样数组 + 每射线区间函数构造单方向 Dexel 网格。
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

// 三向网格由一致的采样数组 + 三个方向的区间函数构造。
//   zI(x,y) → zGrid 深度;xI(y,z) → xGrid 深度;yI(x,z) → yGrid 深度。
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

// 轴对齐立方体 [lo,hi]³。
TriDexelModel makeCube(double lo, double hi, int n) {
    const std::vector<double> s = linspace(lo, hi, n);
    const auto all = [lo, hi](double, double) { return DexelIntervals{{lo, hi}}; };
    return makeModel(s, s, s, all, all, all);
}

// 中心 c、半径 R 的球。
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

// 轴沿 Z、半径 R、z∈[z0,z1] 的圆柱(中心在原点)。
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

// 两块水平板:z∈[0,a]∪[b,1],满 [0,1]² 范围(多区间 / 相邻射线区间匹配基准)。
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

} // namespace

int main() {
    using namespace camx::sim;

    const GeometryTolerance tol;
    DexelSurfaceReconstructor rec(tol);

    // ================= 1) 端点提取 =================
    {
        const DexelGrid g = buildGrid({0.0, 1.0}, {0.0, 1.0},
                                      [](double, double) { return DexelIntervals{{0.0, 1.0}}; });
        const std::vector<BoundarySample> s = extractBoundarySamples(g, DexelAxis::Z);
        CHECK(s.size() == 8);
        int begins = 0, ends = 0;
        for (const auto& b : s) {
            if (b.side == IntervalSide::Begin) ++begins;
            else ++ends;
            CHECK((b.position.x == 0.0 || b.position.x == 1.0));
            CHECK((b.position.y == 0.0 || b.position.y == 1.0));
            CHECK((b.position.z == 0.0 || b.position.z == 1.0));
            CHECK(b.sourceAxis == DexelAxis::Z);
        }
        CHECK(begins == 4);
        CHECK(ends == 4);
    }

    // ================= 2/3/4/6/7) 轴对齐立方体:闭合流形 + 精确体积 =================
    {
        const TriDexelModel m = makeCube(0.0, 1.0, 2);
        const ReconstructionResult r = rec.reconstruct(m);
        const MeshValidationReport rep = validateMesh(r.mesh, tol);

        CHECK(r.mesh.positions.size() == 8);
        CHECK(r.mesh.triangles.size() == 12);
        CHECK(rep.watertight);
        CHECK(rep.degenerateTriangles == 0);
        CHECK(rep.openEdges == 0);
        CHECK(rep.nonManifoldEdges == 0);
        CHECK(rep.duplicateFaces == 0);
        CHECK_NEAR(rep.signedVolume, 1.0, 1e-9);
        CHECK_NEAR(r.mesh.bounds.min.x, 0.0, 1e-12);
        CHECK_NEAR(r.mesh.bounds.max.z, 1.0, 1e-12);

        // 更细网格:仍闭合、体积精确。
        const TriDexelModel m5 = makeCube(0.0, 1.0, 5);
        const MeshValidationReport rep5 = validateMesh(rec.reconstruct(m5).mesh, tol);
        CHECK(rep5.watertight);
        CHECK_NEAR(rep5.signedVolume, 1.0, 1e-9);
    }

    // ================= 2/5/7) 双板(多区间):按深度匹配非序号 + 三向互补 =================
    {
        const std::vector<double> sx = linspace(0.0, 1.0, 5); // 0, .25, .5, .75, 1
        const TriDexelModel m = makeTwoSlabs(0.25, 0.75, sx, sx, sx);
        const ReconstructionResult r = rec.reconstruct(m);
        const MeshValidationReport rep = validateMesh(r.mesh, tol);

        CHECK(rep.watertight);
        CHECK(rep.degenerateTriangles == 0);
        CHECK_NEAR(rep.signedVolume, 0.5, 1e-9); // 2 × (1×1×0.25)
        CHECK_NEAR(r.mesh.bounds.min.z, 0.0, 1e-12);
        CHECK_NEAR(r.mesh.bounds.max.z, 1.0, 1e-12);
    }

    // ================= 5/6/7) 球:顶点落曲面 + 外法向 + 包围盒 =================
    {
        const std::vector<double> s = linspace(-1.0, 1.0, 5);
        const TriDexelModel m = makeSphere(Vec3{0, 0, 0}, 1.0, s, s, s);
        const ReconstructionResult r = rec.reconstruct(m);
        const MeshValidationReport rep = validateMesh(r.mesh, tol);

        CHECK(r.mesh.triangles.size() > 0);
        CHECK(rep.finiteCoords);
        CHECK(rep.indicesInRange);
        CHECK(rep.degenerateTriangles == 0);
        CHECK_NEAR(r.mesh.bounds.min.x, -1.0, 1e-9);
        CHECK_NEAR(r.mesh.bounds.max.x, 1.0, 1e-9);

        for (const Vec3& p : r.mesh.positions) {
            CHECK_NEAR(p.length(), 1.0, 1e-9); // 顶点精确落在球面
        }
        for (std::size_t i = 0; i < r.mesh.triangles.size(); ++i) {
            const auto& t = r.mesh.triangles[i];
            const Vec3 cen = (r.mesh.positions[t[0]] + r.mesh.positions[t[1]] +
                              r.mesh.positions[t[2]]) / 3.0;
            CHECK(r.mesh.faceNormals[i].dot(cen.normalized()) > 0.5); // 外法向
        }

        // 逐轴筛选:Z 向补片所有面满足 |dot(n,Z)| >= cosThreshold。
        const ReconstructionResult rz = rec.reconstructAxis(m.zGrid, DexelAxis::Z);
        for (const Vec3& n : rz.mesh.faceNormals) {
            CHECK(std::fabs(n.z) >= tol.faceReliabilityCosThreshold - 1e-9);
        }
    }

    // ================= 7) 圆柱:顶点落曲面 / 端面 + 外法向 + 包围盒 =================
    {
        const std::vector<double> sxy = linspace(-1.0, 1.0, 5);
        const std::vector<double> sz = linspace(0.0, 2.0, 5);
        const TriDexelModel m = makeCylinder(1.0, 0.0, 2.0, sxy, sxy, sz);
        const ReconstructionResult r = rec.reconstruct(m);
        const MeshValidationReport rep = validateMesh(r.mesh, tol);

        CHECK(r.mesh.triangles.size() > 0);
        CHECK(rep.finiteCoords);
        CHECK(rep.indicesInRange);
        CHECK(rep.degenerateTriangles == 0);
        CHECK_NEAR(r.mesh.bounds.min.z, 0.0, 1e-9);
        CHECK_NEAR(r.mesh.bounds.max.z, 2.0, 1e-9);

        for (const Vec3& p : r.mesh.positions) {
            const double rho = std::sqrt(p.x * p.x + p.y * p.y);
            const bool onCap = std::fabs(p.z) < 1e-9 || std::fabs(p.z - 2.0) < 1e-9;
            const bool onLat = std::fabs(rho - 1.0) < 1e-9;
            CHECK(onCap || onLat);
        }
    }

    // ================= 6) validateMesh:退化 / 重复面 / 开放边 =================
    {
        SurfaceMesh bad;
        bad.positions = {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {0, 1, 0}};
        bad.triangles = {{0, 1, 2}}; // 共线退化,且三边开放
        const MeshValidationReport r1 = validateMesh(bad, tol);
        CHECK(r1.degenerateTriangles == 1);
        CHECK(r1.openEdges == 3);
        CHECK(!r1.watertight);

        SurfaceMesh dup;
        dup.positions = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
        dup.triangles = {{0, 1, 2}, {0, 1, 2}};
        const MeshValidationReport r2 = validateMesh(dup, tol);
        CHECK(r2.duplicateFaces == 1);
    }


    return camx::test::reportAndExit();
}
