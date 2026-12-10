// 三轴方形环槽(平底刀)集成测试。
// 场景:100×60×20 毛坯,Φ6 平底刀沿中心 (50,30)、边长 30 的正方形走一圈,
// 刀尖 z=18(切深 2 mm),刀轴 +Z,每边 12 段、共 48 段。
// 验证:闭合位姿、逐段 Applied、四边槽底 z=18、槽宽=刀径、中心岛完整、四角圆角。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Demo/three_axis_demo.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Pipeline/motion_segment_processor.h"
#include "Sim/Sweep/swept_volume_builder.h"
#include "Sim/Tool/tool_mesh.h"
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

Probe probeZ(const DexelGrid& grid, double x, double y) {
    if (grid.du <= 0.0 || grid.dv <= 0.0) return {};
    const int u = static_cast<int>(std::lround((x - grid.uMin) / grid.du));
    const int v = static_cast<int>(std::lround((y - grid.vMin) / grid.dv));
    if (!grid.inRange(u, v)) return {};
    const DexelIntervals& ray = grid.ray(u, v);
    if (ray.empty()) return {};
    return {true, ray.back().end};
}

double perimeterDist(double x, double y) {
    return std::max(std::fabs(x - 50.0), std::fabs(y - 30.0));
}

} // namespace

int main() {
    using namespace camx::sim;

    constexpr double kStep = 0.5;
    constexpr double kHalf = 15.0;   // 边长 30
    constexpr double kCutZ = 18.0;
    constexpr double kTopZ = 20.0;
    constexpr int kPerSide = 12;
    constexpr int kSegments = 4 * kPerSide;

    SquareRingDemo demo = buildSquareRingDemo(kStep, kPerSide);

    // ---- 场景与位姿:48 段 => 49 点,全部在正方形周界上、z=18、刀轴 +Z ----
    CHECK(demo.op.tool == DemoOperation::ToolKind::FlatEndMill);
    CHECK(demo.op.poses.size() == static_cast<std::size_t>(kSegments) + 1);
    for (const ToolPose& p : demo.op.poses) {
        CHECK_NEAR(perimeterDist(p.tipPosition.x, p.tipPosition.y), kHalf, 1e-9);
        CHECK_NEAR(p.tipPosition.z, kCutZ, 1e-9);
        CHECK_NEAR(p.toolAxis.x, 0.0, 1e-9);
        CHECK_NEAR(p.toolAxis.y, 0.0, 1e-9);
        CHECK_NEAR(p.toolAxis.z, 1.0, 1e-9);
    }
    CHECK_NEAR(demo.op.poses.front().tipPosition.x, 35.0, 1e-9);
    CHECK_NEAR(demo.op.poses.front().tipPosition.y, 15.0, 1e-9);
    CHECK_NEAR(demo.op.poses.back().tipPosition.x, 35.0, 1e-9);  // 闭合
    CHECK_NEAR(demo.op.poses.back().tipPosition.y, 15.0, 1e-9);

    // ---- 逐段切削:全部 Applied,走连续扫掠 ----
    MotionSegmentOptions opts;
    opts.useGpu = false;
    opts.sweepGeometry = SweepGeometry::Continuous;
    MotionSegmentProcessor proc(GeometryTolerance{}, opts);

    const ToolMesh tool = revolveProfileWithTolerance(demo.op.profile, 0.005);
    double maxR = 0.0; // Φ6
    for (const Vec3& v : tool.mesh.vertices)
        maxR = std::max(maxR, std::hypot(v.x, v.y));
    CHECK_NEAR(maxR, 3.0, 1e-6);

    std::uint64_t segmentId = 0;
    for (std::size_t i = 0; i + 1 < demo.op.poses.size(); ++i) {
        const MotionSegmentResult r =
            proc.process(demo.stock, demo.op.profile, tool, demo.op.poses[i],
                         demo.op.poses[i + 1], ++segmentId);
        CHECK(r.status == MotionSegmentStatus::Applied);
        CHECK(r.stats.continuous[0] && r.stats.continuous[1] && r.stats.continuous[2]);
    }
    CHECK(demo.stock.version == static_cast<std::uint64_t>(kSegments));

    // ---- 四边槽底:各边中点与沿边采样均为 z=18 ----
    for (double x : {40.0, 45.0, 50.0, 55.0, 60.0}) {
        const Probe p = probeZ(demo.stock.zGrid, x, 15.0); // 下边
        CHECK(p.hit);
        CHECK_NEAR(p.top, kCutZ, 0.06);
    }
    for (double y : {20.0, 25.0, 30.0, 35.0, 40.0}) {
        const Probe right = probeZ(demo.stock.zGrid, 65.0, y);
        CHECK(right.hit);
        CHECK_NEAR(right.top, kCutZ, 0.06);
        const Probe left = probeZ(demo.stock.zGrid, 35.0, y);
        CHECK(left.hit);
        CHECK_NEAR(left.top, kCutZ, 0.06);
        const Probe top = probeZ(demo.stock.zGrid, 35.0 + (y - 20.0), 45.0);
        CHECK(top.hit);
        CHECK_NEAR(top.top, kCutZ, 0.06);
    }

    // ---- 槽宽 = 刀径 6:四边法向偏移 2 已切、偏移 4 未切 ----
    for (double v : {17.0, 13.0})  // 下边 y=15 内/外
        CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, v).top, kCutZ, 0.06);
    for (double v : {19.0, 11.0})
        CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, v).top, kTopZ, 1e-9);
    for (double v : {43.0, 47.0})  // 上边 y=45 内/外
        CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, v).top, kCutZ, 0.06);
    for (double v : {41.0, 49.0})
        CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, v).top, kTopZ, 1e-9);
    for (double v : {37.0, 33.0})  // 左边 x=35 内/外
        CHECK_NEAR(probeZ(demo.stock.zGrid, v, 30.0).top, kCutZ, 0.06);
    for (double v : {39.0, 31.0})
        CHECK_NEAR(probeZ(demo.stock.zGrid, v, 30.0).top, kTopZ, 1e-9);
    for (double v : {63.0, 67.0})  // 右边 x=65 内/外
        CHECK_NEAR(probeZ(demo.stock.zGrid, v, 30.0).top, kCutZ, 0.06);
    for (double v : {61.0, 69.0})
        CHECK_NEAR(probeZ(demo.stock.zGrid, v, 30.0).top, kTopZ, 1e-9);

    // ---- 中心方岛完整 ----
    CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, 30.0).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock.zGrid, 40.0, 20.0).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock.zGrid, 60.0, 40.0).top, kTopZ, 1e-9);

    // ---- 转角:角点已切,距边 2 已切,距边 4 未切(圆角半径=刀半径) ----
    CHECK_NEAR(probeZ(demo.stock.zGrid, 35.0, 15.0).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock.zGrid, 33.0, 13.0).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock.zGrid, 31.0, 11.0).top, kTopZ, 1e-9);

    // ---- 分边扫掠:每条边的连续包络可用,不触发离散回退 ----
    for (int k = 0; k < 4; ++k) {
        std::vector<ToolPose> side(demo.op.poses.begin() + k * kPerSide,
                                   demo.op.poses.begin() + (k + 1) * kPerSide + 1);
        const SweptVolumeMesh sv = SweptVolumeBuilder().build(demo.op.profile, side);
        CHECK(!sv.fallbackRecommended);
        CHECK(!sv.mesh.triangles.empty());
    }

    return camx::test::reportAndExit();
}
