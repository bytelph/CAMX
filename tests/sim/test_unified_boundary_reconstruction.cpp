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
#include "Sim/Stock/stock_surface_index.h"
#include "Sim/Surface/unified_boundary_surface.h"
#include "test_runner.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <utility>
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

// 轴对齐长方体 [x0,x1]×[y0,y1]×[z0,z1] 上挖嵌套竖直圆柱槽（平底）：
// 每个 cut 的 region 内材料顶面 = floorZ；区域按半径嵌套，floorZ 可位于 Z 网格
// 平面之间(非 lattice 对齐)或恰好对齐，用于验证竖直壁/水平底面交界重建。
struct CylinderCut {
    double cx = 0.0, cy = 0.0, radius = 0.0, floorZ = 0.0;
};

DexelIntervals subtractIntervals(std::vector<std::pair<double, double>> holes,
                                 double lo, double hi) {
    std::sort(holes.begin(), holes.end());
    std::vector<std::pair<double, double>> merged;
    for (const auto& h : holes) {
        const double a = std::max(lo, h.first);
        const double b = std::min(hi, h.second);
        if (!(b > a + 1e-12)) continue;
        if (merged.empty() || a > merged.back().second + 1e-12) merged.emplace_back(a, b);
        else merged.back().second = std::max(merged.back().second, b);
    }
    DexelIntervals out;
    double cur = lo;
    for (const auto& h : merged) {
        if (h.first > cur + 1e-12) out.push_back({cur, h.first});
        cur = std::max(cur, h.second);
    }
    if (hi > cur + 1e-12) out.push_back({cur, hi});
    return out;
}

TriDexelModel makeNestedCylinderPocket(
    double x0, double y0, double x1, double y1, double z0, double z1,
    const std::vector<CylinderCut>& cuts, const std::vector<double>& sx,
    const std::vector<double>& sy, const std::vector<double>& sz) {
    const auto topAt = [&](double x, double y) {
        double top = z1;
        for (const CylinderCut& c : cuts) {
            const double dx = x - c.cx;
            const double dy = y - c.cy;
            if (dx * dx + dy * dy <= c.radius * c.radius + 1e-12)
                top = std::min(top, c.floorZ);
        }
        return top;
    };
    const auto zI = [&](double x, double y) {
        const double top = topAt(x, y);
        if (top <= z0 + 1e-12) return DexelIntervals{};
        return DexelIntervals{{z0, top}};
    };
    const auto xI = [&](double y, double z) {
        std::vector<std::pair<double, double>> holes;
        for (const CylinderCut& c : cuts) {
            // 与 Dexel 半开区间一致：恰在底面平面 z==floorZ 处已属于空气侧。
            if (z < c.floorZ - 1e-12) continue;
            const double dy = y - c.cy;
            const double d2 = c.radius * c.radius - dy * dy;
            if (d2 <= 0.0) continue;
            const double d = std::sqrt(d2);
            holes.emplace_back(c.cx - d, c.cx + d);
        }
        return subtractIntervals(std::move(holes), x0, x1);
    };
    const auto yI = [&](double x, double z) {
        std::vector<std::pair<double, double>> holes;
        for (const CylinderCut& c : cuts) {
            if (z < c.floorZ - 1e-12) continue;
            const double dx = x - c.cx;
            const double d2 = c.radius * c.radius - dx * dx;
            if (d2 <= 0.0) continue;
            const double d = std::sqrt(d2);
            holes.emplace_back(c.cy - d, c.cy + d);
        }
        return subtractIntervals(std::move(holes), y0, y1);
    };
    return makeModel(sx, sy, sz, zI, xI, yI);
}

// 水平底面 + 竖直壁构成的实体中，落在真实表面上的跨高度三角形必须位于竖直面内
// (法向 z 分量为 0)；底面-壁面交界出现斜三角/凸起小面片时该检查会失败。
// 仅检查全部顶点都在解析表面(外盒/水平底面/圆柱壁)上的三角形，忽略 Normal
// Refinement 在粗格圆柱壁上生成的亚格点(与本项修复无关)。
void checkNoSlopedBridgeTriangles(const SurfaceMesh& mesh, double cx, double cy,
                                  const std::vector<double>& radii,
                                  const std::vector<double>& floors) {
    auto onAnalyticSurface = [&](const Vec3& p) {
        const double e = 1e-6;
        if (std::fabs(p.x) <= e || std::fabs(p.x - 8.0) <= e ||
            std::fabs(p.y) <= e || std::fabs(p.y - 8.0) <= e ||
            std::fabs(p.z) <= e || std::fabs(p.z - 4.0) <= e)
            return true;
        for (double f : floors)
            if (std::fabs(p.z - f) <= e) return true;
        const double rho = std::hypot(p.x - cx, p.y - cy);
        for (double R : radii)
            if (std::fabs(rho - R) <= 1e-5) return true;
        return false;
    };
    std::size_t sloped = 0;
    for (const auto& t : mesh.triangles) {
        const Vec3& a = mesh.positions[t[0]];
        const Vec3& b = mesh.positions[t[1]];
        const Vec3& c = mesh.positions[t[2]];
        if (!onAnalyticSurface(a) || !onAnalyticSurface(b) || !onAnalyticSurface(c))
            continue;
        const double zmin = std::min({a.z, b.z, c.z});
        const double zmax = std::max({a.z, b.z, c.z});
        if (zmax - zmin <= 1e-7) continue;
        const Vec3 n = (b - a).cross(c - a);
        const double len = n.length();
        if (len <= 1e-18) continue;
        if (std::fabs(n.z) / len > 1e-6) {
            if (sloped < 4) {
                std::printf("  sloped tri: (%.3f,%.3f,%.3f) (%.3f,%.3f,%.3f) "
                            "(%.3f,%.3f,%.3f) nz=%.3f\n",
                            a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z,
                            n.z / len);
            }
            ++sloped;
        }
    }
    CHECK(sloped == 0u);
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
    // 斜顶毛坯、两条平底槽，壁面、底面与顶面均不落在采样平面上。
    {
        const auto xy = uniform(0, 0.25, 33);
        const auto z = uniform(0, 0.25, 17);
        const auto groove = [](double x) {
            return (x > 0.85 && x < 3.35) || (x > 4.85 && x < 7.35);
        };
        const auto height = [&](double x) { return groove(x) ? 2.12 : 3.6 + 0.01*x; };
        const auto model = makeModel(xy, xy, z,
            [&](double x, double) { return DexelIntervals{{0, height(x)}}; },
            [](double, double h) {
                if (h > 3.68) return DexelIntervals{};
                if (h < 2.12) return DexelIntervals{{0, 8}};
                return DexelIntervals{{0, 0.85}, {3.35, 4.85}, {7.35, 8}};
            },
            [&](double x, double h) {
                return h < height(x) ? DexelIntervals{{0, 8}} : DexelIntervals{};
            });
        TriMesh top;
        top.vertices = {{0,0,3.6}, {8,0,3.68}, {8,8,3.68}, {0,8,3.6}};
        top.triangles = {{0,1,2}, {0,2,3}};
        StockSurfaceIndex index;
        index.build(top, 0.02);
        ReconstructionResult out;
        CHECK(UnifiedBoundaryReconstructor().build(model, nullptr, out, nullptr, nullptr,
                                                     false, false, nullptr, &index));
        CHECK(validateMesh(out.mesh, {}).watertight);
        for (double x : {0.85, 3.35, 4.85, 7.35}) {
            for (double h : {2.12, 3.6 + 0.01*x}) {
                const Vec3 expected{x, 4, h};
                CHECK(std::any_of(out.mesh.positions.begin(), out.mesh.positions.end(),
                    [&](const Vec3& p) { return (p - expected).length() < 1e-6; }));
            }
        }
    }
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

    // ---- 7) 非 lattice 高度平底圆柱槽:底面-竖壁交界不得出现斜凸起小面片 ----
    {
        const std::vector<double> sx = uniform(0.0, 0.5, 17);
        const std::vector<double> sy = uniform(0.0, 0.5, 17);
        const std::vector<double> sz = uniform(0.0, 0.25, 17); // z=0..4
        const std::vector<CylinderCut> cuts = {{4.0, 4.0, 3.0, 1.70}};
        const TriDexelModel m =
            makeNestedCylinderPocket(0.0, 0.0, 8.0, 8.0, 0.0, 4.0, cuts, sx, sy, sz);
        const DexelSurfaceReconstructor rec(tol, cfg);
        const ReconstructionResult r = rec.reconstruct(m);
        const MeshValidationReport rep = validateMesh(r.mesh, tol);
        CHECK(rep.watertight);
        CHECK(rep.openEdges == 0);
        CHECK(rep.nonManifoldEdges == 0);
        CHECK(rep.degenerateTriangles == 0);
        checkNoSlopedBridgeTriangles(r.mesh, 4.0, 4.0, {3.0}, {1.70});
        std::size_t floorVerts = 0;
        for (const Vec3& p : r.mesh.positions)
            if (std::fabs(p.z - 1.70) < 1e-9) ++floorVerts;
        CHECK(floorVerts > 0u);
        CHECK_NEAR(rep.signedVolume, 8.0 * 8.0 * 4.0 - 3.14159265358979323846 * 3.0 * 3.0 *
                                                          (4.0 - 1.70),
                   1.5); // 离散圆柱壁面积近似容差
        std::printf("pocketFloorNonAligned: tris=%zu floorVerts=%zu vol=%.3f\n",
                    r.mesh.triangles.size(), floorVerts, rep.signedVolume);
    }

    // ---- 8) 层铣台阶(旧底面/新底面高度任意组合):台阶棱同样不得生成斜凸面片 ----
    {
        const std::vector<double> sx = uniform(0.0, 0.5, 17);
        const std::vector<double> sy = uniform(0.0, 0.5, 17);
        const std::vector<double> sz = uniform(0.0, 0.25, 17);
        const DexelSurfaceReconstructor rec(tol, cfg);
        struct LayerCase {
            const char* name;
            double oldFloorZ;
            double newFloorZ;
        };
        const LayerCase cases[] = {
            {"bothNonAligned", 2.30, 1.30},
            {"oldAlignedTop", 2.0, 1.30}, // 旧底面恰在 Z 网格平面 z=2.0
            {"bothAligned", 2.0, 1.0},
        };
        for (const LayerCase& lc : cases) {
            const std::vector<CylinderCut> cuts = {{4.0, 4.0, 3.0, lc.oldFloorZ},
                                                   {4.0, 4.0, 2.0, lc.newFloorZ}};
            const TriDexelModel m = makeNestedCylinderPocket(0.0, 0.0, 8.0, 8.0, 0.0, 4.0,
                                                             cuts, sx, sy, sz);
            const ReconstructionResult r = rec.reconstruct(m);
            const MeshValidationReport rep = validateMesh(r.mesh, tol);
            CHECK(rep.watertight);
            CHECK(rep.openEdges == 0);
            CHECK(rep.nonManifoldEdges == 0);
            CHECK(rep.degenerateTriangles == 0);
            checkNoSlopedBridgeTriangles(r.mesh, 4.0, 4.0, {3.0, 2.0},
                                         {lc.oldFloorZ, lc.newFloorZ});
            bool hasOld = false;
            bool hasNew = false;
            for (const Vec3& p : r.mesh.positions) {
                if (std::fabs(p.z - lc.oldFloorZ) < 1e-9) hasOld = true;
                if (std::fabs(p.z - lc.newFloorZ) < 1e-9) hasNew = true;
            }
            CHECK(hasOld);
            CHECK(hasNew);
            std::printf("layerRim[%s]: tris=%zu open=%zu vol=%.3f\n", lc.name,
                        r.mesh.triangles.size(), rep.openEdges, rep.signedVolume);
        }
    }

    // ---- 9) 层铣台阶壁与旧槽壁相切:相切薄条底面/竖壁交界不得生成斜桥面 ----
    // 旧底面在 z=2.0(网格平面)，半径 3 的旧槽与半径 2、中心偏移 1 的第二层槽
    // 在 (7,4) 内切；两圆之间的旧底面薄条在切点处宽度趋 0，四个角点均不落在
    // 薄条上，需依靠底部/顶部壁节点与 Z 射线平台把底面与竖壁拆开。
    {
        const std::vector<double> sx = uniform(0.0, 0.5, 17);
        const std::vector<double> sy = uniform(0.0, 0.5, 17);
        const std::vector<double> sz = uniform(0.0, 0.25, 17);
        const std::vector<CylinderCut> cuts = {{4.0, 4.0, 3.0, 2.0},
                                               {5.0, 4.0, 2.0, 1.0}};
        const TriDexelModel m =
            makeNestedCylinderPocket(0.0, 0.0, 8.0, 8.0, 0.0, 4.0, cuts, sx, sy, sz);
        const DexelSurfaceReconstructor rec(tol, cfg);
        const ReconstructionResult r = rec.reconstruct(m);
        const MeshValidationReport rep = validateMesh(r.mesh, tol);
        CHECK(rep.watertight);
        CHECK(rep.openEdges == 0);
        CHECK(rep.nonManifoldEdges == 0);
        CHECK(rep.degenerateTriangles == 0);
        // 与 checkNoSlopedBridgeTriangles 同口径：只检查顶点全部落在解析表面
        // (外盒/水平底面/两段竖直圆柱壁)上的三角形，忽略粗格圆柱壁上的亚格点。
        auto onAnalyticSurface = [&](const Vec3& p) {
            const double e = 1e-6;
            if (std::fabs(p.x) <= e || std::fabs(p.x - 8.0) <= e ||
                std::fabs(p.y) <= e || std::fabs(p.y - 8.0) <= e ||
                std::fabs(p.z) <= e || std::fabs(p.z - 4.0) <= e)
                return true;
            if (std::fabs(p.z - 2.0) <= e || std::fabs(p.z - 1.0) <= e) return true;
            const double rOuter = std::hypot(p.x - 4.0, p.y - 4.0);
            const double rInner = std::hypot(p.x - 5.0, p.y - 4.0);
            return std::fabs(rOuter - 3.0) <= 1e-5 || std::fabs(rInner - 2.0) <= 1e-5;
        };
        std::size_t sloped = 0;
        for (const auto& t : r.mesh.triangles) {
            const Vec3& a = r.mesh.positions[t[0]];
            const Vec3& b = r.mesh.positions[t[1]];
            const Vec3& c = r.mesh.positions[t[2]];
            if (!onAnalyticSurface(a) || !onAnalyticSurface(b) || !onAnalyticSurface(c))
                continue;
            const double zmin = std::min({a.z, b.z, c.z});
            const double zmax = std::max({a.z, b.z, c.z});
            if (zmax - zmin <= 1e-7) continue;
            const Vec3 n = (b - a).cross(c - a);
            if (n.length() <= 1e-18) continue;
            if (std::fabs(n.z) / n.length() > 1e-6) ++sloped;
        }
        CHECK(sloped == 0u);
        std::printf("layerRim[tangent]: tris=%zu open=%zu sloped=%zu vol=%.3f\n",
                    r.mesh.triangles.size(), rep.openEdges, sloped, rep.signedVolume);
    }

    return camx::test::reportAndExit();
}
