// Phase 2 单元测试:5 参数刀具 → 回转母线(技术方案 §6.1)。
// 覆盖:平底/球头/圆角/锥度刀的 Line/Arc 段构造与母线折线点。

#include "Sim/Common/mat4.h" // kPi
#include "Sim/Tool/revolved_profile.h"
#include "Sim/Tool/tool_factory.h"
#include "test_runner.h"

#include <algorithm>
#include <cmath>

namespace {

using camx::sim::ProfileSegmentType;
using camx::sim::ToolProfile;

bool near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }

} // namespace

int main() {
    using namespace camx::sim;

    // ---- 平底刀 D=10, L=20 ----
    {
        const ToolProfile p = makeFlatEndProfile(10.0, 20.0);
        CHECK(p.segments.size() == 3);
        CHECK(p.segments[0].type == ProfileSegmentType::Line);
        CHECK(near(p.segments[0].r0, 0.0) && near(p.segments[0].r1, 5.0));
        CHECK(near(p.segments[1].r0, 5.0) && near(p.segments[1].z1, 20.0));
        CHECK(near(p.segments[2].z0, 20.0) && near(p.segments[2].r1, 0.0));

        const Generatrix g = buildGeneratrix(p, 8);
        CHECK(g.points.size() == 4); // (0,0),(5,0),(5,20),(0,20)
        CHECK(near(g.points[0].x, 0.0) && near(g.points[0].y, 0.0));
        CHECK(near(g.points[1].x, 5.0) && near(g.points[1].y, 0.0));
        CHECK(near(g.points[2].x, 5.0) && near(g.points[2].y, 20.0));
        CHECK(near(g.points[3].x, 0.0) && near(g.points[3].y, 20.0));
        CHECK(g.segmentId.size() == g.points.size());
        CHECK(g.segmentId[2] == 1); // 侧面段
        CHECK(g.segmentId[3] == 2); // 顶面段
    }

    // ---- 球头刀 D=10, L=20:半球圆心 (0,5) 半径 5,从 -90° 到 0° ----
    {
        const ToolProfile p = makeBallEndProfile(10.0, 20.0);
        CHECK(p.segments.size() == 3);
        CHECK(p.segments[0].type == ProfileSegmentType::Arc);
        CHECK(near(p.segments[0].centerR, 0.0) && near(p.segments[0].centerZ, 5.0));
        CHECK(near(p.segments[0].radius, 5.0));
        CHECK(near(p.segments[0].startAngle, -0.5 * kPi));
        CHECK(near(p.segments[0].endAngle, 0.0));
    }

    // ---- 圆角刀 D=10, R=2.5, L=20:底平面半径 2.5 ----
    {
        const ToolProfile p = makeCornerRadiusProfile(10.0, 2.5, 20.0);
        CHECK(p.segments.size() == 4);
        CHECK(near(p.segments[0].r1, 2.5)); // 底平面半径 = D/2 - R
        CHECK(p.segments[1].type == ProfileSegmentType::Arc);
        CHECK(near(p.segments[1].centerR, 2.5) && near(p.segments[1].radius, 2.5));
        CHECK(near(p.segments[2].r0, 5.0)); // 侧刃半径 = D/2
    }

    // ---- 锥度刀 Dt=10, A=10°, FL=10 ----
    {
        const ToolProfile p = makeTaperProfile(10.0, 10.0, 10.0, 20.0);
        CHECK(p.segments.size() == 4);
        CHECK(near(p.segments[0].r1, 5.0)); // 刀尖半径
        const double r1 = 5.0 + 10.0 * std::tan(10.0 * kPi / 180.0);
        CHECK(near(p.segments[1].r1, r1)); // 锥面顶端半径
        CHECK(near(p.segments[1].z1, 10.0)); // 锥面到 FL
    }

    // ---- 锥度圆角刀 Df=10, R=2, A=10°, FL=12:母线无断点(首尾相连) ----
    {
        const ToolProfile p = makeTaperCornerProfile(10.0, 2.0, 10.0, 12.0, 25.0);
        CHECK(p.segments.size() == 5);
        const Generatrix g = buildGeneratrix(p, 16);
        // 相邻点焊接去重,母线连续
        CHECK(g.points.size() >= 5);
        CHECK(g.segmentId.size() == g.points.size());
        // 首点轴底 (0,0),末点轴顶 (0,L)
        CHECK(near(g.points.front().x, 0.0) && near(g.points.front().y, 0.0));
        CHECK(near(g.points.back().x, 0.0) && near(g.points.back().y, 25.0));
        // 最大半径 = 锥面顶端 r1 = rFlat + R·cosA + (FL - R(1-sinA))·tanA
        const double a = 10.0 * kPi / 180.0;
        const double z0 = 2.0 * (1.0 - std::sin(a));
        const double r0 = 5.0 + 2.0 * std::cos(a);
        const double r1 = r0 + (12.0 - z0) * std::tan(a);
        double maxR = 0.0;
        for (const auto& pt : g.points) maxR = std::max(maxR, pt.x);
        CHECK(near(maxR, r1, 1e-6));
    }

    return camx::test::reportAndExit();
}
