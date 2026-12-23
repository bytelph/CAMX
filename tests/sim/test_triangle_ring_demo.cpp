// 三轴三角环槽（平底刀，Z-MAP 高度场）集成测试。
// 场景：100×60×20 毛坯，Φ6 平底刀沿边长 30、形心 (50,30)、尖角朝上等边三角形走一圈。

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

const double kSqrt3 = std::sqrt(3.0);
const double kCircR = 10.0 * kSqrt3;
const double kTopX = 50.0;
const double kTopY = 30.0 + kCircR;
const double kBotY = 30.0 - 0.5 * kCircR;
const double kLeftX = 50.0 - 0.5 * kSqrt3 * kCircR;
const double kRightX = 50.0 + 0.5 * kSqrt3 * kCircR;
constexpr double kCutZ = 18.0;
constexpr double kTopZ = 20.0;

struct Probe {
    bool hit = false;
    double top = 0.0;
};

Probe probeZ(const ZMapModel& model, double x, double y) {
    double h = 0.0;
    if (!model.sampleHeight(x, y, h)) return {};
    return {true, h};
}

struct P2 {
    double x = 0.0;
    double y = 0.0;
};

double segDist(const P2& p, const P2& a, const P2& b) {
    const double abx = b.x - a.x, aby = b.y - a.y;
    const double apx = p.x - a.x, apy = p.y - a.y;
    const double len2 = abx * abx + aby * aby;
    double t = len2 > 1e-18 ? (apx * abx + apy * aby) / len2 : 0.0;
    t = std::clamp(t, 0.0, 1.0);
    return std::hypot(a.x + abx * t - p.x, a.y + aby * t - p.y);
}

double perimeterDist(double x, double y) {
    const P2 p{x, y};
    return std::min({segDist(p, {kLeftX, kBotY}, {kRightX, kBotY}),
                     segDist(p, {kRightX, kBotY}, {kTopX, kTopY}),
                     segDist(p, {kTopX, kTopY}, {kLeftX, kBotY})});
}

} // namespace

int main() {
    using namespace camx::sim;

    constexpr double kStep = 0.5;
    constexpr int kPerSide = 12;
    constexpr int kSegments = 3 * kPerSide;

    TriangleRingDemo demo = buildTriangleRingDemo(kStep, kPerSide);

    CHECK(demo.op.poses.size() == static_cast<std::size_t>(kSegments) + 1);
    for (const ToolPose& p : demo.op.poses) {
        CHECK_NEAR(perimeterDist(p.tipPosition.x, p.tipPosition.y), 0.0, 1e-9);
        CHECK_NEAR(p.tipPosition.z, kCutZ, 1e-9);
        CHECK_NEAR(p.toolAxis.z, 1.0, 1e-9);
    }
    CHECK_NEAR(demo.op.poses[12].tipPosition.x, kRightX, 1e-6);
    CHECK_NEAR(demo.op.poses[24].tipPosition.y, kTopY, 1e-6);
    CHECK_NEAR(demo.op.poses[36].tipPosition.x, kLeftX, 1e-6);

    ZMapSweepProcessor proc;
    std::uint64_t segmentId = 0;
    for (std::size_t i = 0; i + 1 < demo.op.poses.size(); ++i) {
        const ZMapSweepResult r =
            proc.process(demo.stock, demo.op.profile, demo.op.poses[i],
                         demo.op.poses[i + 1], ++segmentId);
        CHECK(r.status == ZMapSweepStatus::Applied);
    }
    CHECK(demo.stock.version == static_cast<std::uint64_t>(kSegments));

    // ---- 三边槽底 ----
    for (double x : {40.0, 45.0, 50.0, 55.0, 60.0}) {
        const Probe p = probeZ(demo.stock, x, kBotY);
        CHECK(p.hit);
        CHECK_NEAR(p.top, kCutZ, 0.06);
    }
    for (double t : {0.25, 0.5, 0.75}) {
        CHECK_NEAR(probeZ(demo.stock, kRightX + (kTopX - kRightX) * t,
                          kBotY + (kTopY - kBotY) * t).top, kCutZ, 0.06);
        CHECK_NEAR(probeZ(demo.stock, kTopX + (kLeftX - kTopX) * t,
                          kTopY + (kBotY - kTopY) * t).top, kCutZ, 0.06);
    }

    // ---- 槽宽 = 刀径 6 ----
    for (double dy : {2.5, -2.5})
        CHECK_NEAR(probeZ(demo.stock, 50.0, kBotY + dy).top, kCutZ, 0.06);
    for (double dy : {3.5, -3.5})
        CHECK_NEAR(probeZ(demo.stock, 50.0, kBotY + dy).top, kTopZ, 1e-9);

    const double rightMidX = 0.5 * (kRightX + kTopX);
    const double rightMidY = 0.5 * (kBotY + kTopY);
    {
        const P2 n{-0.5 * kSqrt3, -0.5};
        for (double d : {2.5, -2.5})
            CHECK_NEAR(probeZ(demo.stock, rightMidX + n.x * d, rightMidY + n.y * d).top,
                       kCutZ, 0.06);
        for (double d : {3.5, -3.5})
            CHECK_NEAR(probeZ(demo.stock, rightMidX + n.x * d, rightMidY + n.y * d).top,
                       kTopZ, 1e-9);
    }
    const double leftMidX = 0.5 * (kLeftX + kTopX);
    {
        const P2 n{0.5 * kSqrt3, -0.5};
        for (double d : {2.5, -2.5})
            CHECK_NEAR(probeZ(demo.stock, leftMidX + n.x * d, rightMidY + n.y * d).top,
                       kCutZ, 0.06);
        for (double d : {3.5, -3.5})
            CHECK_NEAR(probeZ(demo.stock, leftMidX + n.x * d, rightMidY + n.y * d).top,
                       kTopZ, 1e-9);
    }

    // ---- 中心三角岛与 60° 转角 ----
    CHECK_NEAR(probeZ(demo.stock, 50.0, 30.0).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock, 48.0, 32.0).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock, 50.0, kTopY + 2.0).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock, 50.0, kTopY + 8.0).top, kTopZ, 1e-9);

    // ---- 分边连续扫掠包络仍可用（显示）----
    for (int k = 0; k < 3; ++k) {
        std::vector<ToolPose> side(demo.op.poses.begin() + k * kPerSide,
                                   demo.op.poses.begin() + (k + 1) * kPerSide + 1);
        const SweptVolumeMesh sv = SweptVolumeBuilder().build(demo.op.profile, side);
        CHECK(!sv.fallbackRecommended);
        CHECK(!sv.mesh.triangles.empty());
    }


    return camx::test::reportAndExit();
}
