// 显示侧毛坯/切削交线修顺测试：圆柱侧壁上毛坯面与切削面的台阶状交线经 Taubin
// 低通 + 投影回原始毛坯曲面后应变得平滑，且顶点仍落在原始毛坯曲面上。

#include "Sim/Render/stock_cut_rim.h"
#include "Sim/Stock/mesh_stock.h"
#include "Sim/Stock/stock_surface_index.h"
#include "test_runner.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace {

using namespace camx::sim;

constexpr double kPi = 3.14159265358979323846;

// 轴沿 Z、半径 R 的圆柱侧面网格(只含侧壁，用于曲面分类/投影测试)。
TriMesh cylinderWall(int segments, double radius, double z0, double z1) {
    TriMesh m;
    const double a0 = -kPi / 3.0;
    const double a1 = kPi / 3.0;
    for (int i = 0; i <= segments; ++i) {
        const double a = a0 + (a1 - a0) * static_cast<double>(i) / segments;
        const double x = radius * std::cos(a);
        const double y = radius * std::sin(a);
        m.vertices.push_back({x, y, z0});
        m.vertices.push_back({x, y, z1});
    }
    for (int i = 0; i < segments; ++i) {
        const std::uint32_t b0 = static_cast<std::uint32_t>(i * 2);
        const std::uint32_t t0 = b0 + 1;
        const std::uint32_t b1 = b0 + 2;
        const std::uint32_t t1 = b0 + 3;
        m.triangles.push_back({b0, b1, t1});
        m.triangles.push_back({b0, t1, t0});
    }
    return m;
}

// 带平顶盖的圆柱毛坯(非轴对齐方块):侧壁 + z1 平面顶盖。
TriMesh cylinderWithFlatTop(int segments, double radius, double z0, double z1) {
    TriMesh m;
    for (int i = 0; i <= segments; ++i) {
        const double a = 2.0 * kPi * static_cast<double>(i) / segments;
        const double x = radius * std::cos(a);
        const double y = radius * std::sin(a);
        m.vertices.push_back({x, y, z0});
        m.vertices.push_back({x, y, z1});
    }
    const std::uint32_t center = static_cast<std::uint32_t>(m.vertices.size());
    m.vertices.push_back({0.0, 0.0, z1});
    for (int i = 0; i < segments; ++i) {
        const std::uint32_t b0 = static_cast<std::uint32_t>(i * 2);
        const std::uint32_t t0 = b0 + 1;
        const std::uint32_t b1 = b0 + 2;
        const std::uint32_t t1 = b0 + 3;
        m.triangles.push_back({b0, b1, t1});
        m.triangles.push_back({b0, t1, t0});
        m.triangles.push_back({center, t0, t1});
    }
    return m;
}

} // namespace

int main() {
    // ---- 1. StockSurfaceIndex: 异形毛坯曲面判定与最近点投影 ----
    {
        const TriMesh stock = cylinderWall(64, 10.0, 0.0, 10.0);
        StockSurfaceIndex index;
        index.build(stock, StockSurfaceIndex::defaultTolerance(stock));
        CHECK(!index.empty());

        const Vec3 onWall{10.0, 0.0, 5.0};
        CHECK(index.onSurface(onWall, Vec3{1, 0, 0}));
        const Vec3 offWall{10.5, 0.0, 5.0};
        CHECK(!index.onSurface(offWall, Vec3{1, 0, 0}));
        Vec3 projected;
        CHECK(index.closestPoint(offWall, projected, 1.0));
        CHECK_NEAR(std::hypot(projected.x, projected.y), 10.0, 0.1);
        const Vec3 farAway{30.0, 0.0, 5.0};
        CHECK(!index.closestPoint(farAway, projected, 0.5));
    }

    // ---- 2. 圆柱壁上的台阶状 rim: 修顺后交线平滑且保持在毛坯曲面上 ----
    {
        const int segments = 24;
        const double a0 = -kPi / 3.0;
        const double a1 = kPi / 3.0;
        const double radius = 10.0;
        const TriMesh stock = cylinderWall(segments, radius, 0.0, 10.0);
        StockCutRimSmoother smoother(stock);

        TriMesh page;
        const double zBase = 5.0;
        std::vector<std::uint32_t> rimIds;
        std::vector<double> rimZ(segments + 1);
        for (int i = 0; i <= segments; ++i) {
            const double a = a0 + (a1 - a0) * static_cast<double>(i) / segments;
            const double x = radius * std::cos(a);
            const double y = radius * std::sin(a);
            // 模拟 lattice 台阶: rim 顶点在 zBase ± 0.5 之间交替。
            const double zr = zBase + ((i % 2 == 0) ? 0.5 : -0.5);
            rimZ[static_cast<std::size_t>(i)] = zr;
            const std::uint32_t b = static_cast<std::uint32_t>(page.vertices.size());
            page.vertices.push_back({x, y, 0.0}); // 下缘
            page.vertices.push_back({x, y, zr});  // rim
            const std::uint32_t t = b + 1;
            rimIds.push_back(t);
            // 切削面上的内圈顶点(半径更小，用于构成切削三角形)。
            page.vertices.push_back({x * 0.8, y * 0.8, zr + 0.8});
        }
        // 每个角度段: 毛坯壁面四边形(下缘→rim) + rim 上方切削面三角形。
        for (int i = 0; i < segments; ++i) {
            const std::uint32_t b0 = static_cast<std::uint32_t>(i * 3);
            const std::uint32_t r0 = b0 + 1;
            const std::uint32_t c0 = b0 + 2;
            const std::uint32_t b1 = b0 + 3;
            const std::uint32_t r1 = b0 + 4;
            const std::uint32_t c1 = b0 + 5;
            page.triangles.push_back({b0, b1, r1});
            page.triangles.push_back({b0, r1, r0});
            page.triangles.push_back({r0, r1, c0});
            page.triangles.push_back({r1, c1, c0});
        }

        auto rimVariation = [&]() {
            double total = 0.0;
            for (int i = 0; i < segments; ++i)
                total += std::fabs(rimZ[static_cast<std::size_t>(i + 1)] -
                                   rimZ[static_cast<std::size_t>(i)]);
            return total;
        };
        const double beforeVariation = rimVariation();

        const std::size_t moved = smoother.smooth(page);
        CHECK(moved > 0);

        double afterVariation = 0.0;
        for (int i = 0; i <= segments; ++i) {
            const Vec3& p = page.vertices[rimIds[static_cast<std::size_t>(i)]];
            rimZ[static_cast<std::size_t>(i)] = p.z;
            // 顶点应仍在原始毛坯圆柱面附近。
            CHECK_NEAR(std::hypot(p.x, p.y), radius, 0.05);
        }
        for (int i = 0; i < segments; ++i)
            afterVariation += std::fabs(rimZ[static_cast<std::size_t>(i + 1)] -
                                        rimZ[static_cast<std::size_t>(i)]);
        CHECK(afterVariation < beforeVariation * 0.5);
    }

    // ---- 2b. 异形毛坯平顶(非方块)上的 rim 台阶也应修顺 ----
    {
        const int segments = 48;
        const double radius = 5.0;
        const double topZ = 10.0;
        const TriMesh stock = cylinderWithFlatTop(64, 8.0, 0.0, topZ);
        StockCutRimSmoother smoother(stock);

        TriMesh page;
        std::vector<std::uint32_t> rimIds;
        for (int i = 0; i <= segments; ++i) {
            const double a = 2.0 * kPi * static_cast<double>(i) / segments;
            const double rr = radius + ((i % 2 == 0) ? 0.30 : -0.30);
            const std::uint32_t base = static_cast<std::uint32_t>(page.vertices.size());
            page.vertices.push_back({(radius + 1.5) * std::cos(a),
                                     (radius + 1.5) * std::sin(a), topZ}); // 毛坯顶面侧
            page.vertices.push_back({rr * std::cos(a), rr * std::sin(a), topZ}); // rim
            page.vertices.push_back({(radius - 1.0) * std::cos(a),
                                     (radius - 1.0) * std::sin(a), topZ - 2.0}); // 切削内部
            rimIds.push_back(base + 1);
        }
        for (int i = 0; i < segments; ++i) {
            const std::uint32_t b0 = static_cast<std::uint32_t>(i * 3);
            const std::uint32_t o0 = b0, r0 = b0 + 1, c0 = b0 + 2;
            const std::uint32_t o1 = b0 + 3, r1 = b0 + 4, c1 = b0 + 5;
            page.triangles.push_back({o0, o1, r1});
            page.triangles.push_back({o0, r1, r0});
            page.triangles.push_back({r0, r1, c1});
            page.triangles.push_back({r0, c1, c0});
        }
        auto radialVariation = [&]() {
            double total = 0.0;
            for (int i = 0; i < segments; ++i) {
                const Vec3& a = page.vertices[rimIds[static_cast<std::size_t>(i)]];
                const Vec3& b = page.vertices[rimIds[static_cast<std::size_t>(i + 1)]];
                total += std::fabs(std::hypot(a.x, a.y) - std::hypot(b.x, b.y));
            }
            return total;
        };
        const auto original = page.vertices;
        double hit = 0;
        CHECK(smoother.reference()->verticalHit({1, 2, 9.8}, 9.5, 10.5, hit));
        CHECK_NEAR(hit, topZ, 1e-8);
        CHECK(!smoother.reference()->verticalHit({1, 2, 9.8}, 9.5, 9.9, hit));
        const double before = radialVariation();
        const std::size_t moved = smoother.smooth(page);
        CHECK(moved > 0);
        for (std::uint32_t id : rimIds) {
            const Vec3& p = page.vertices[id];
            CHECK_NEAR(p.z, topZ, 1e-6);
            CHECK(std::hypot(p.x, p.y) < 8.0);
        }
        CHECK(radialVariation() < before * 0.5);
        for (auto t : page.triangles) {
            auto normal = [&](const auto& v) {
                return (v[t[1]] - v[t[0]]).cross(v[t[2]] - v[t[0]]);
            };
            CHECK(normal(original).dot(normal(page.vertices)) > 0);
        }
        for (int i = 0; i <= segments; ++i)
            CHECK((page.vertices[3*i+2] - original[3*i+2]).length() == 0.0);
    }

    // ---- 3. 轴对齐方块毛坯不需要修顺 ----
    {
        TriMesh box;
        const Vec3 c[8] = {{0, 0, 0}, {10, 0, 0}, {10, 10, 0}, {0, 10, 0},
                           {0, 0, 10}, {10, 0, 10}, {10, 10, 10}, {0, 10, 10}};
        for (const Vec3& p : c) box.vertices.push_back(p);
        const int faces[6][4] = {{0, 2, 1, 3}, {4, 5, 6, 7}, {0, 1, 5, 4},
                                 {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}};
        for (const auto& f : faces) {
            const std::uint32_t base = static_cast<std::uint32_t>(box.vertices.size());
            box.triangles.push_back({static_cast<std::uint32_t>(f[0]),
                                     static_cast<std::uint32_t>(f[1]),
                                     static_cast<std::uint32_t>(f[2])});
            box.triangles.push_back({static_cast<std::uint32_t>(f[0]),
                                     static_cast<std::uint32_t>(f[2]),
                                     static_cast<std::uint32_t>(f[3])});
        }
        StockCutRimSmoother smoother(box);
        CHECK(smoother.smooth(box) == 0);
    }

    return camx::test::reportAndExit();
}
