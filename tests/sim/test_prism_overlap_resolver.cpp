// 共面四棱柱面片重叠处理(设计 §16 / 方案 Phase 4「重叠/交叠面处理」)。
//
// 覆盖:
//   1) 完全重合 → 只保留一份
//   2) 部分重叠 → 并集面积保持、重叠区只保留一份
//   3) 共面反向法线(薄壁两侧)→ 两个都保留
//   4) 非共面(距离 > coplanarEps)→ 两个都保留
//   5) 退化三角形 → 丢弃

#include "Sim/Common/sim_types.h"
#include "Sim/Surface/prism_overlap_resolver.h"
#include "test_runner.h"

#include <cmath>
#include <vector>

namespace {

using namespace camx::sim;

PrismTriangle tri(const Vec3& a, const Vec3& b, const Vec3& c) { return {a, b, c}; }

const Vec3& vertexAt(const PrismTriangle& t, int k) {
    return k == 0 ? t.a : (k == 1 ? t.b : t.c);
}

double area(const PrismTriangle& t) {
    return 0.5 * (t.b - t.a).cross(t.c - t.a).length();
}

double totalArea(const std::vector<PrismTriangle>& faces) {
    double s = 0.0;
    for (const PrismTriangle& t : faces) s += area(t);
    return s;
}

} // namespace

int main() {
    using namespace camx::sim;

    const double coplanarEps = 1e-6;
    const double areaEps = 1e-12;

    const PrismTriangle A = tri({0, 0, 0}, {2, 0, 0}, {0, 2, 0}); // +Z, area 2

    // ================= 1) 完全重合 =================
    {
        const auto r = resolvePrismOverlaps({A, A}, coplanarEps, areaEps);
        CHECK(r.faces.size() == 1);
        CHECK(r.fullyRemoved == 1);
        CHECK_NEAR(totalArea(r.faces), 2.0, 1e-9);
    }

    // ================= 2) 部分重叠 =================
    {
        const PrismTriangle B = tri({1, 0, 0}, {3, 0, 0}, {1, 2, 0});
        const auto r = resolvePrismOverlaps({A, B}, coplanarEps, areaEps);
        // 并集面积 = area(A) + area(B) - overlap = 2 + 2 - 0.5 = 3.5
        CHECK_NEAR(totalArea(r.faces), 3.5, 1e-9);
        CHECK(r.fullyRemoved == 0);
        CHECK(r.fragmented >= 1);
        CHECK(r.faces.size() >= 3); // A\B 至少 2 个三角形 + B
        // 输出面互不重复:任何两个面不应完全同位。
        for (std::size_t i = 0; i < r.faces.size(); ++i) {
            for (std::size_t j = i + 1; j < r.faces.size(); ++j) {
                bool same = true;
                for (int k = 0; k < 3 && same; ++k) {
                    const Vec3& pi = vertexAt(r.faces[i], k);
                    bool found = false;
                    for (int m = 0; m < 3; ++m) {
                        const Vec3& pj = vertexAt(r.faces[j], m);
                        if ((pi - pj).length() <= 1e-9) found = true;
                    }
                    if (!found) same = false;
                }
                CHECK(!same);
            }
        }
    }

    // ================= 3) 共面反向法线(薄壁两侧) =================
    {
        const PrismTriangle A2 = tri({0, 0, 0}, {0, 2, 0}, {2, 0, 0}); // -Z
        const auto r = resolvePrismOverlaps({A, A2}, coplanarEps, areaEps);
        CHECK(r.faces.size() == 2);
        CHECK(r.fullyRemoved == 0);
    }

    // ================= 4) 非共面 =================
    {
        const PrismTriangle A3 = tri({0, 0, 0.01}, {2, 0, 0.01}, {0, 2, 0.01});
        const auto r = resolvePrismOverlaps({A, A3}, coplanarEps, areaEps);
        CHECK(r.faces.size() == 2);
    }

    // ================= 5) 退化三角形 =================
    {
        const PrismTriangle deg = tri({0, 0, 0}, {0, 0, 0}, {0, 0, 0});
        const auto r = resolvePrismOverlaps({deg}, coplanarEps, areaEps);
        CHECK(r.faces.empty());
    }

    return camx::test::reportAndExit();
}
