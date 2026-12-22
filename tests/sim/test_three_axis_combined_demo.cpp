// 三轴综合测试场景（Z-MAP 高度场）集成测试。
//
// 同一块 150×80×20 毛坯上依次加工：
//   两层圆环 (24,24) r=15 z=18→16；方环 (70,24) 边长30 z=18；
//   三角环 (114,24) 边长30 z=18；平底刀直线 y=58 / 球头刀直线 y=70 (x=34→134)；
//   球头竖直下刀 (14,64) z=18→14。
// 验证各特征互不干扰、槽底/槽宽/岛顶正确，以及综合工序总段数。

#include "Sim/Demo/three_axis_demo.h"
#include "Sim/ZMap/zmap_model.h"
#include "Sim/ZMap/zmap_sweep.h"
#include "test_runner.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace {

using namespace camx::sim;

struct Probe {
    bool hit = false;
    double top = 0.0;
};

Probe probeZ(const ZMapModel& model, double x, double y) {
    double h = 0.0;
    if (!model.sampleHeight(x, y, h)) return {};
    return {true, h};
}

void checkSegments(const DemoOperation& op, std::size_t expected, const char* name) {
    CHECK(op.poses.size() == expected + 1);
    (void)name;
}

} // namespace

int main() {
    using namespace camx::sim;

    constexpr double kStep = 0.5;
    constexpr double kTopZ = 20.0;
    constexpr double kCutZ = 18.0;
    constexpr double kCircleZ = 16.0;
    const double sqrt3 = std::sqrt(3.0);

    ThreeAxisCombinedDemo demo = buildThreeAxisCombinedDemo(kStep);

    // ---- 毛坯与工序结构 ----
    CHECK_NEAR(demo.spec.xMax, 150.0, 1e-9);
    CHECK_NEAR(demo.spec.yMax, 80.0, 1e-9);
    CHECK_NEAR(demo.spec.zMax, 20.0, 1e-9);
    CHECK(demo.stock.nx == 301);
    CHECK(demo.stock.ny == 161);
    CHECK_NEAR(probeZ(demo.stock, 75.0, 40.0).top, kTopZ, 1e-9);

    CHECK(demo.circleOp.tool == DemoOperation::ToolKind::FlatEndMill);
    CHECK(demo.squareOp.tool == DemoOperation::ToolKind::FlatEndMill);
    CHECK(demo.triangleOp.tool == DemoOperation::ToolKind::FlatEndMill);
    CHECK(demo.flatLineOp.tool == DemoOperation::ToolKind::FlatEndMill);
    CHECK(demo.ballLineOp.tool == DemoOperation::ToolKind::BallEndMill);
    CHECK(demo.ballHoleOp.tool == DemoOperation::ToolKind::BallEndMill);

    constexpr std::size_t kCircleSegs = 2 * 48 + 1;
    constexpr std::size_t kSquareSegs = 4 * 12;
    constexpr std::size_t kTriangleSegs = 3 * 12;
    constexpr std::size_t kLineSegs = 10;
    constexpr std::size_t kHoleSegs = 12;
    constexpr std::size_t kTotalSegs =
        kCircleSegs + kSquareSegs + kTriangleSegs + 2 * kLineSegs + kHoleSegs;
    CHECK(kTotalSegs == 213u);
    checkSegments(demo.circleOp, kCircleSegs, "circle");
    checkSegments(demo.squareOp, kSquareSegs, "square");
    checkSegments(demo.triangleOp, kTriangleSegs, "triangle");
    checkSegments(demo.flatLineOp, kLineSegs, "flatLine");
    checkSegments(demo.ballLineOp, kLineSegs, "ballLine");
    checkSegments(demo.ballHoleOp, kHoleSegs, "ballHole");

    // ---- 依次执行全部工序 ----
    ZMapSweepProcessor proc;
    std::uint64_t segmentId = 0;
    for (const DemoOperation* op :
         {&demo.circleOp, &demo.squareOp, &demo.triangleOp, &demo.flatLineOp,
          &demo.ballLineOp, &demo.ballHoleOp}) {
        for (std::size_t i = 0; i + 1 < op->poses.size(); ++i) {
            const ZMapSweepResult r = proc.process(
                demo.stock, op->profile, op->poses[i], op->poses[i + 1], ++segmentId);
            CHECK(r.status == ZMapSweepStatus::Applied);
        }
    }
    CHECK(demo.stock.version == kTotalSegs);

    // ---- 两层圆环 (24,24) r=15：槽底 z=16，中心岛/外圈 z=20 ----
    for (int k = 0; k < 4; ++k) {
        const double a = 0.5 * 3.14159265358979323846 * k;
        CHECK_NEAR(probeZ(demo.stock, demo.circleCx + 15.0 * std::cos(a),
                          demo.circleCy + 15.0 * std::sin(a)).top,
                   kCircleZ, 0.06);
        CHECK_NEAR(probeZ(demo.stock, demo.circleCx + 19.0 * std::cos(a),
                          demo.circleCy + 19.0 * std::sin(a)).top,
                   kTopZ, 1e-9);
    }
    CHECK_NEAR(probeZ(demo.stock, demo.circleCx, demo.circleCy).top, kTopZ, 1e-9);

    // ---- 方形环槽 (70,24) 半边长 15 ----
    CHECK_NEAR(probeZ(demo.stock, demo.squareCx, demo.squareCy - 15.0).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock, demo.squareCx + 15.0, demo.squareCy).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock, demo.squareCx, demo.squareCy + 15.0).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock, demo.squareCx - 15.0, demo.squareCy).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock, demo.squareCx, demo.squareCy - 17.5).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock, demo.squareCx, demo.squareCy - 18.5).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock, demo.squareCx, demo.squareCy - 12.5).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock, demo.squareCx, demo.squareCy - 11.5).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock, demo.squareCx, demo.squareCy).top, kTopZ, 1e-9);

    // ---- 三角环槽 (114,24) 边长 30 尖角朝上 ----
    const double R = 10.0 * sqrt3;
    const double botY = demo.triangleCy - 0.5 * R;
    const double topY = demo.triangleCy + R;
    const double leftX = demo.triangleCx - 15.0;
    const double rightX = demo.triangleCx + 15.0;
    CHECK_NEAR(probeZ(demo.stock, demo.triangleCx, botY).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock, demo.triangleCx, botY + 2.5).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock, demo.triangleCx, botY - 2.5).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock, demo.triangleCx, botY + 3.5).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock, 0.5 * (rightX + demo.triangleCx),
                      0.5 * (botY + topY)).top,
               kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock, 0.5 * (leftX + demo.triangleCx),
                      0.5 * (botY + topY)).top,
               kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock, demo.triangleCx, demo.triangleCy).top, kTopZ, 1e-9);

    // ---- 平底刀直线槽 y=58 ----
    CHECK_NEAR(probeZ(demo.stock, 84.0, 58.0).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock, 84.0, 60.5).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock, 84.0, 61.5).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock, 32.0, 58.0).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock, 30.0, 58.0).top, kTopZ, 1e-9);

    // ---- 球头刀直线槽 y=70 ----
    CHECK_NEAR(probeZ(demo.stock, 84.0, 70.0).top, kCutZ, 0.06);
    {
        const double expect = kCutZ + 3.0 - std::sqrt(9.0 - 2.5 * 2.5);
        CHECK_NEAR(probeZ(demo.stock, 84.0, 67.5).top, expect, 0.1);
        CHECK_NEAR(probeZ(demo.stock, 84.0, 66.5).top, kTopZ, 1e-9);
    }

    // ---- 球头竖直下刀 (14,64)：刀尖 z 18→14，球底抬升 ----
    CHECK_NEAR(probeZ(demo.stock, 14.0, 64.0).top, 14.0, 0.06);
    {
        const double expect = 17.0 - std::sqrt(9.0 - 2.5 * 2.5);
        CHECK_NEAR(probeZ(demo.stock, 14.0, 66.5).top, expect, 0.1);
        CHECK_NEAR(probeZ(demo.stock, 14.0, 67.5).top, kTopZ, 1e-9);
    }

    // ---- 各特征之间保持原始顶面（互不干扰）----
    CHECK_NEAR(probeZ(demo.stock, 47.0, 24.0).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock, 92.0, 24.0).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock, 75.0, 49.0).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock, 24.0, 58.0).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock, 14.0, 56.0).top, kTopZ, 1e-9);

    return camx::test::reportAndExit();
}
