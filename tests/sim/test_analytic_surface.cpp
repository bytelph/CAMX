// Phase 3 单元测试:回转母线解析求交(技术方案 §7.4 直线、§7.5 圆弧、§7.6 边界)。
// 覆盖:圆盘(水平母线)、圆柱(竖直母线)、圆锥台(斜母线)、球面(centerR==0)、
// 环面(centerR>0 Newton 迭代),以及刀尖 / 赤道 / 参数范围等边界情况。

#include "Sim/Tool/analytic_surface.h"
#include "Sim/Tool/revolved_profile.h"
#include "test_runner.h"

#include <cmath>

namespace {

using camx::sim::AnalyticConfig;
using camx::sim::ProfileSegment;
using camx::sim::Vec3;

constexpr double kHalfPi = 1.5707963267948966;

} // namespace

int main() {
    using namespace camx::sim;

    const AnalyticConfig cfg;
    double t = 0.0;

    // ================= 圆盘(水平母线 → 平面 z=0,r∈[0,5]) =================
    {
        const ProfileSegment s = ProfileSegment::line(0, 0.0, 0.0, 5.0, 0.0);
        // 内部:O=(0,0,10) 沿 -Z,交平面于 t=10。
        CHECK(intersectRevolvedLine(s, {0, 0, 10}, {0, 0, -1}, 10.0, t, cfg));
        CHECK_NEAR(t, 10.0, 1e-9);
        // 半径边界:O=(5,0,10) 交于 r=5(仍在 [0,5])。
        CHECK(intersectRevolvedLine(s, {5, 0, 10}, {0, 0, -1}, 10.0, t, cfg));
        CHECK_NEAR(t, 10.0, 1e-9);
        // 半径外:O=(6,0,10) 交于 r=6,越界 → 无有效根。
        CHECK(!intersectRevolvedLine(s, {6, 0, 10}, {0, 0, -1}, 10.0, t, cfg));
    }

    // ================= 圆柱(竖直母线 → r=5,z∈[0,20]) =================
    {
        const ProfileSegment s = ProfileSegment::line(1, 5.0, 0.0, 5.0, 20.0);
        // 沿 +X 从 x=4 打到圆柱近侧 x=5(z=0 在范围内)→ t=1。
        CHECK(intersectRevolvedLine(s, {4, 0, 0}, {1, 0, 0}, 1.0, t, cfg));
        CHECK_NEAR(t, 1.0, 1e-9);
        // z 越界:O=(4,0,25) 交于 z=25(不在 [0,20])→ 无有效根。
        CHECK(!intersectRevolvedLine(s, {4, 0, 25}, {1, 0, 0}, 1.0, t, cfg));
    }

    // ================= 圆锥台(斜母线 → r=0.2z+2,z∈[0,10]) =================
    {
        const ProfileSegment s = ProfileSegment::line(1, 2.0, 0.0, 4.0, 10.0);
        // 沿 +Z 从 (3,0,0) 打到锥面 r=3 → z=5 → t=5。
        CHECK(intersectRevolvedLine(s, {3, 0, 0}, {0, 0, 1}, 5.0, t, cfg));
        CHECK_NEAR(t, 5.0, 1e-9);
    }

    // ================= 球面(圆弧 centerR==0,下半球 φ∈[-π/2,0]) =================
    {
        const ProfileSegment s =
            ProfileSegment::arc(0, 0.0, 5.0, 5.0, -kHalfPi, 0.0);
        // O=(3,0,0) 沿 +Z:下半球 z=1(有效),上半球 z=9(越界)。
        CHECK(intersectRevolvedArc(s, {3, 0, 0}, {0, 0, 1}, 1.0, t, cfg));
        CHECK_NEAR(t, 1.0, 1e-9);
        // 刀尖(φ=-π/2 边界):O=(0,0,0) 沿 +Z → t=0。
        CHECK(intersectRevolvedArc(s, {0, 0, 0}, {0, 0, 1}, 0.0, t, cfg));
        CHECK_NEAR(t, 0.0, 1e-9);
        // 赤道(φ=0 边界):O=(5,0,0) 沿 +Z → t=5(二重根)。
        CHECK(intersectRevolvedArc(s, {5, 0, 0}, {0, 0, 1}, 5.0, t, cfg));
        CHECK_NEAR(t, 5.0, 1e-9);
    }

    // ================= 环面(圆弧 centerR>0,Newton 迭代) =================
    {
        // 圆角段:center(2.5,2.5),半径 2.5,φ∈[-π/2,0]。
        const ProfileSegment s =
            ProfileSegment::arc(1, 2.5, 2.5, 2.5, -kHalfPi, 0.0);
        // O=(3.75,0,0) 沿 +Z:z = 2.5 - sqrt(2.5^2 - (3.75-2.5)^2) ≈ 0.334936。
        const double expect = 2.5 - std::sqrt(6.25 - 1.25 * 1.25);
        CHECK(intersectRevolvedArc(s, {3.75, 0, 0}, {0, 0, 1}, 0.3, t, cfg));
        CHECK_NEAR(t, expect, 1e-6);
    }

    // ================= 分派:直线 vs 圆弧 =================
    {
        const ProfileSegment line = ProfileSegment::line(0, 0.0, 0.0, 5.0, 0.0);
        const ProfileSegment arc =
            ProfileSegment::arc(1, 0.0, 5.0, 5.0, -kHalfPi, 0.0);
        CHECK(intersectRevolvedSegmentNear(line, {0, 0, 10}, {0, 0, -1}, 10.0, t, cfg));
        CHECK_NEAR(t, 10.0, 1e-9);
        CHECK(intersectRevolvedSegmentNear(arc, {3, 0, 0}, {0, 0, 1}, 1.0, t, cfg));
        CHECK_NEAR(t, 1.0, 1e-9);
    }

    return camx::test::reportAndExit();
}
