// 毛坯/切削面三角形拆分测试（从 GraphicsViewport 抽取到 Sim 内核的共享实现）。
#include "Sim/Stock/stock_cut_split.h"
#include "Sim/Stock/stock_surface_index.h"
#include "test_runner.h"

#include <cmath>
#include <vector>

namespace {

using namespace camx::sim;

TriMesh boxMesh(const Vec3& lo, const Vec3& hi)
{
    TriMesh m;
    const Vec3 c[8] = {{lo.x, lo.y, lo.z}, {hi.x, lo.y, lo.z}, {hi.x, hi.y, lo.z},
                       {lo.x, hi.y, lo.z}, {lo.x, lo.y, hi.z}, {hi.x, lo.y, hi.z},
                       {hi.x, hi.y, hi.z}, {lo.x, hi.y, hi.z}};
    const int faces[6][4] = {{0, 2, 1, 3}, {4, 5, 6, 7}, {0, 1, 5, 4},
                             {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}};
    for (const auto& f : faces) {
        const std::uint32_t base = static_cast<std::uint32_t>(m.vertices.size());
        for (int k = 0; k < 4; ++k) m.vertices.push_back(c[f[k]]);
        m.triangles.push_back({base, base + 1, base + 2});
        m.triangles.push_back({base, base + 2, base + 3});
    }
    return m;
}

// 圆柱侧面网格（半径 r，z∈[2,8]，24 段，每 15° 一条母线，z 分 2/5/8 三圈）。
TriMesh cylinderSideMesh(double r)
{
    constexpr int kSeg = 24;
    constexpr int kRings = 3;
    TriMesh m;
    for (int ring = 0; ring < kRings; ++ring) {
        const double z = 2.0 + ring * 3.0;
        for (int i = 0; i < kSeg; ++i) {
            const double a = (i * 15.0) * 3.14159265358979323846 / 180.0;
            m.vertices.push_back({r * std::cos(a), r * std::sin(a), z});
        }
    }
    for (int ring = 0; ring + 1 < kRings; ++ring) {
        for (int i = 0; i < kSeg; ++i) {
            const int j = (i + 1) % kSeg;
            const std::uint32_t a = ring * kSeg + i;
            const std::uint32_t b = ring * kSeg + j;
            const std::uint32_t c = (ring + 1) * kSeg + i;
            const std::uint32_t d = (ring + 1) * kSeg + j;
            m.triangles.push_back({a, b, d});
            m.triangles.push_back({a, d, c});
        }
    }
    return m;
}

} // namespace

int main()
{
    // 1. 立方体毛坯全部落在 AABB 面上 -> 全部 stock（无索引）。
    {
        const TriMesh cube = boxMesh({0, 0, 0}, {10, 10, 10});
        const StockCutSplit s =
            splitStockAndCutTris(cube, cube.boundingBox(), 1e-5, nullptr);
        CHECK(s.stock.size() == 12);
        CHECK(s.cut.empty());
    }

    // 2. 盒内三角形不与任何 AABB 面贴合 -> cut；盒面三角形仍 stock。
    {
        TriMesh m = boxMesh({0, 0, 0}, {10, 10, 10});
        const std::uint32_t base = static_cast<std::uint32_t>(m.vertices.size());
        m.vertices.push_back({2, 2, 5});
        m.vertices.push_back({4, 2, 5});
        m.vertices.push_back({2, 4, 5});
        m.triangles.push_back({base, base + 1, base + 2});
        const StockCutSplit s =
            splitStockAndCutTris(m, m.boundingBox(), 1e-5, nullptr);
        CHECK(s.stock.size() == 12);
        CHECK(s.cut.size() == 1);
    }

    // 3. 圆柱侧面（异形毛坯）：索引判定曲面上的三角形为 stock，移离曲面后为 cut。
    {
        const TriMesh cyl = cylinderSideMesh(5.0);
        const double tol = StockSurfaceIndex::defaultTolerance(cyl);
        StockSurfaceIndex index;
        index.build(cyl, tol);
        const Aabb box = cyl.boundingBox();

        // 取圆柱侧面的一个真实三角面（z=5/5/8，60°/75°/75°）：三顶点不在 AABB 面平面上，只能靠索引命中。
        TriMesh probe = cyl;
        probe.triangles.clear();
        const std::uint32_t v60 = 1 * 24 + 4;
        const std::uint32_t v75 = 1 * 24 + 5;
        const std::uint32_t v75up = 2 * 24 + 5;
        probe.triangles.push_back({v60, v75, v75up});
        StockCutSplit s = splitStockAndCutTris(probe, box, 1e-5, &index);
        CHECK(s.stock.size() == 1);
        CHECK(s.cut.empty());

        // 把 v60 向内移离曲面 -> 三顶点不全在毛坯曲面上 -> cut。
        probe.vertices[v60] = probe.vertices[v60] * 0.75;
        s = splitStockAndCutTris(probe, box, 1e-5, &index);
        CHECK(s.stock.empty());
        CHECK(s.cut.size() == 1);
    }

    // 4. 空网格 / 空索引 -> 不崩溃；空网格无三角形。
    {
        const TriMesh empty;
        const StockCutSplit s0 = splitStockAndCutTris(empty, Aabb{}, 1e-5, nullptr);
        CHECK(s0.stock.empty());
        CHECK(s0.cut.empty());

        StockSurfaceIndex emptyIndex;
        const TriMesh cube = boxMesh({0, 0, 0}, {10, 10, 10});
        const StockCutSplit s1 =
            splitStockAndCutTris(cube, cube.boundingBox(), 1e-5, &emptyIndex);
        CHECK(s1.stock.size() == 12);
        CHECK(s1.cut.empty());
    }

    return camx::test::reportAndExit();
}
