// 三轴方形环槽（平底刀，Z-MAP 高度场）集成测试。
// 场景：100×60×20 毛坯，Φ6 平底刀沿中心 (50,30)、边长 30 正方形走一圈，切深 2 mm。

#include "Sim/Demo/three_axis_demo.h"
#include "Sim/Sweep/swept_volume_builder.h"
#include "Sim/ZMap/zmap_model.h"
#include "Sim/ZMap/zmap_sweep.h"
#include "test_runner.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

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

double perimeterDist(double x, double y) {
    return std::max(std::fabs(x - 50.0), std::fabs(y - 30.0));
}

} // namespace

int main() {
    using namespace camx::sim;

    constexpr double kStep = 0.5;
    constexpr double kHalf = 15.0;
    constexpr double kCutZ = 18.0;
    constexpr double kTopZ = 20.0;
    constexpr int kPerSide = 12;
    constexpr int kSegments = 4 * kPerSide;

    SquareRingDemo demo = buildSquareRingDemo(kStep, kPerSide);

    CHECK(demo.op.tool == DemoOperation::ToolKind::FlatEndMill);
    CHECK(demo.op.poses.size() == static_cast<std::size_t>(kSegments) + 1);
    for (const ToolPose& p : demo.op.poses) {
        CHECK_NEAR(perimeterDist(p.tipPosition.x, p.tipPosition.y), kHalf, 1e-9);
        CHECK_NEAR(p.tipPosition.z, kCutZ, 1e-9);
        CHECK_NEAR(p.toolAxis.z, 1.0, 1e-9);
    }
    CHECK_NEAR(demo.op.poses.front().tipPosition.x, 35.0, 1e-9);
    CHECK_NEAR(demo.op.poses.front().tipPosition.y, 15.0, 1e-9);
    CHECK_NEAR(demo.op.poses.back().tipPosition.x, 35.0, 1e-9);
    CHECK_NEAR(demo.op.poses.back().tipPosition.y, 15.0, 1e-9);

    ZMapSweepProcessor proc;
    std::uint64_t segmentId = 0;
    for (std::size_t i = 0; i + 1 < demo.op.poses.size(); ++i) {
        const ZMapSweepResult r =
            proc.process(demo.stock, demo.op.profile, demo.op.poses[i],
                         demo.op.poses[i + 1], ++segmentId);
        CHECK(r.status == ZMapSweepStatus::Applied);
    }
    CHECK(demo.stock.version == static_cast<std::uint64_t>(kSegments));

    // ---- 四边槽底 ----
    for (double x : {40.0, 45.0, 50.0, 55.0, 60.0}) {
        const Probe p = probeZ(demo.stock, x, 15.0);
        CHECK(p.hit);
        CHECK_NEAR(p.top, kCutZ, 0.06);
    }
    for (double y : {20.0, 25.0, 30.0, 35.0, 40.0}) {
        CHECK_NEAR(probeZ(demo.stock, 65.0, y).top, kCutZ, 0.06);
        CHECK_NEAR(probeZ(demo.stock, 35.0, y).top, kCutZ, 0.06);
        CHECK_NEAR(probeZ(demo.stock, 35.0 + (y - 20.0), 45.0).top, kCutZ, 0.06);
    }

    // ---- 槽宽 = 刀径 6 ----
    for (double v : {17.0, 13.0})
        CHECK_NEAR(probeZ(demo.stock, 50.0, v).top, kCutZ, 0.06);
    for (double v : {19.0, 11.0})
        CHECK_NEAR(probeZ(demo.stock, 50.0, v).top, kTopZ, 1e-9);
    for (double v : {43.0, 47.0})
        CHECK_NEAR(probeZ(demo.stock, 50.0, v).top, kCutZ, 0.06);
    for (double v : {41.0, 49.0})
        CHECK_NEAR(probeZ(demo.stock, 50.0, v).top, kTopZ, 1e-9);
    for (double v : {37.0, 33.0})
        CHECK_NEAR(probeZ(demo.stock, v, 30.0).top, kCutZ, 0.06);
    for (double v : {39.0, 31.0})
        CHECK_NEAR(probeZ(demo.stock, v, 30.0).top, kTopZ, 1e-9);
    for (double v : {63.0, 67.0})
        CHECK_NEAR(probeZ(demo.stock, v, 30.0).top, kCutZ, 0.06);
    for (double v : {61.0, 69.0})
        CHECK_NEAR(probeZ(demo.stock, v, 30.0).top, kTopZ, 1e-9);

    // ---- 中心方岛完整 ----
    CHECK_NEAR(probeZ(demo.stock, 50.0, 30.0).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock, 40.0, 20.0).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock, 60.0, 40.0).top, kTopZ, 1e-9);

    // ---- 转角圆角 ----
    CHECK_NEAR(probeZ(demo.stock, 35.0, 15.0).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock, 33.0, 13.0).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock, 31.0, 11.0).top, kTopZ, 1e-9);

    // ---- 分边连续扫掠包络仍可用（显示）----
    for (int k = 0; k < 4; ++k) {
        std::vector<ToolPose> side(demo.op.poses.begin() + k * kPerSide,
                                   demo.op.poses.begin() + (k + 1) * kPerSide + 1);
        const SweptVolumeMesh sv = SweptVolumeBuilder().build(demo.op.profile, side);
        CHECK(!sv.fallbackRecommended);
        CHECK(!sv.mesh.triangles.empty());
    }

    // ---- 1.0 mm 粗网格同样得到槽底 18 / 方岛 20 ----
    {
        SquareRingDemo coarse = buildSquareRingDemo(1.0, kPerSide);
        ZMapSweepProcessor coarseProc;
        std::uint64_t coarseId = 0;
        for (std::size_t i = 0; i + 1 < coarse.op.poses.size(); ++i) {
            const ZMapSweepResult r = coarseProc.process(
                coarse.stock, coarse.op.profile, coarse.op.poses[i],
                coarse.op.poses[i + 1], ++coarseId);
            CHECK(r.status == ZMapSweepStatus::Applied);
        }
        CHECK_NEAR(probeZ(coarse.stock, 50.0, 15.0).top, kCutZ, 0.1);
        CHECK_NEAR(probeZ(coarse.stock, 50.0, 30.0).top, kTopZ, 1e-9);
    }

    return camx::test::reportAndExit();
}
