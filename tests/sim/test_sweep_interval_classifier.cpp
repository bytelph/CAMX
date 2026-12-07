// 单/多区间分类器测试(设计 §5)。
// 凸刀具 + 姿态不变 → 可证明单区间;非凸母线(如 T 型槽)或姿态变化 → 保守走 fallback。

#include "Sim/NC/tool_pose.h"
#include "Sim/Sweep/sweep_interval_classifier.h"
#include "Sim/Tool/tool_factory.h"
#include "test_runner.h"

int main() {
    using namespace camx::sim;

    // ---- 5 种标准刀具母线应判为凸 ----
    CHECK(isProfileConvex(makeFlatEndProfile(10, 20)));
    CHECK(isProfileConvex(makeBallEndProfile(10, 20)));
    CHECK(isProfileConvex(makeCornerRadiusProfile(10, 2, 20)));
    CHECK(isProfileConvex(makeTaperProfile(2, 10, 10, 20)));
    CHECK(isProfileConvex(makeTaperCornerProfile(4, 2, 10, 10, 20)));

    // ---- T 型槽:侧面内凹,母线非凸 ----
    // 连通母线 (0,0)→(5,0)→(5,2)→(2,2)→(2,4)→(0,4),在 (2,2) 处内凹。
    ToolProfile tslot;
    tslot.segments.push_back(ProfileSegment::line(0, 0, 0, 5, 0));
    tslot.segments.push_back(ProfileSegment::line(1, 5, 0, 5, 2));
    tslot.segments.push_back(ProfileSegment::line(2, 5, 2, 2, 2));
    tslot.segments.push_back(ProfileSegment::line(3, 2, 2, 2, 4));
    tslot.segments.push_back(ProfileSegment::line(4, 2, 4, 0, 4));
    CHECK(!isProfileConvex(tslot));

    // 畸形/断开的母线(段端点不连续)也必须判为非凸,不得误判为凸。
    ToolProfile malformed;
    malformed.segments.push_back(ProfileSegment::line(0, 0, 0, 0, 5));
    malformed.segments.push_back(ProfileSegment::line(1, 5, 0, 5, 2));
    malformed.segments.push_back(ProfileSegment::line(2, 5, 2, 2, 2));
    malformed.segments.push_back(ProfileSegment::line(3, 2, 2, 2, 4));
    malformed.segments.push_back(ProfileSegment::line(4, 2, 4, 0, 4));
    CHECK(!isProfileConvex(malformed));

    // ---- 退化输入 ----
    CHECK(!isProfileConvex(ToolProfile{}));

    // ---- 常姿态 + 凸刀具 → 证明单区间 ----
    const auto p = makeFlatEndProfile(10, 20);
    const std::vector<ToolPose> still{makeToolPose({0, 0, 0}, {0, 0, 1})};
    const auto a = analyzeSweepIntervals(p, still);
    CHECK(a.profileConvex);
    CHECK(a.orientationConstant);
    CHECK(a.singleIntervalProven);
    CHECK(a.reason.empty());

    // ---- 常姿态但刀尖路径折线 → 不可证明(凸体沿直线扫掠才保凸) ----
    const std::vector<ToolPose> straight{makeToolPose({0, 0, 0}, {0, 0, 1}),
                                         makeToolPose({5, 0, 0}, {0, 0, 1}),
                                         makeToolPose({10, 0, 0}, {0, 0, 1})};
    const auto s = analyzeSweepIntervals(p, straight);
    CHECK(s.orientationConstant);
    CHECK(s.collinearPath);
    CHECK(s.singleIntervalProven);

    const std::vector<ToolPose> bent{makeToolPose({0, 0, 0}, {0, 0, 1}),
                                     makeToolPose({5, 5, 0}, {0, 0, 1}),
                                     makeToolPose({10, 0, 0}, {0, 0, 1})};
    const auto q = analyzeSweepIntervals(p, bent);
    CHECK(q.orientationConstant);
    CHECK(!q.collinearPath);
    CHECK(!q.singleIntervalProven);
    CHECK(q.reason == "non-collinear tool path");

    // ---- 姿态变化(五轴)→ 不可证明 ----
    const std::vector<ToolPose> tilted{makeToolPose({0, 0, 0}, {0, 0, 1}),
                                       makeToolPose({0, 0, 0}, {1, 0, 0})};
    const auto b = analyzeSweepIntervals(p, tilted);
    CHECK(!b.orientationConstant);
    CHECK(!b.singleIntervalProven);
    CHECK(b.reason == "rotational motion");

    // ---- 空位姿集 → 不可证明 ----
    const auto e = analyzeSweepIntervals(p, {});
    CHECK(!e.singleIntervalProven);
    CHECK(!e.orientationConstant);
    CHECK(e.reason == "empty pose set");

    // ---- 非凸刀具即便姿态不变也不可证明 ----
    const auto c = analyzeSweepIntervals(tslot, still);
    CHECK(!c.profileConvex);
    CHECK(!c.singleIntervalProven);
    CHECK(c.reason == "non-convex profile");

    return camx::test::reportAndExit();
}
