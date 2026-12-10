// 三轴三角环槽(平底刀)集成测试。
// 场景:100×60×20 毛坯,Φ6 平底刀沿边长 30、形心 (50,30)、尖角朝上的等边三角形
// 走一圈,刀尖 z=18(切深 2 mm),刀轴 +Z,每边 12 段、共 36 段。
// 验证:闭合位姿、逐段 Applied、三边槽底 z=18、槽宽=刀径、中心岛完整、60° 圆角。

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

const double kSqrt3 = std::sqrt(3.0);
const double kCircR = 10.0 * kSqrt3;              // 边长 30 的外接圆半径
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

Probe probeZ(const DexelGrid& grid, double x, double y) {
    if (grid.du <= 0.0 || grid.dv <= 0.0) return {};
    const int u = static_cast<int>(std::lround((x - grid.uMin) / grid.du));
    const int v = static_cast<int>(std::lround((y - grid.vMin) / grid.dv));
    if (!grid.inRange(u, v)) return {};
    const DexelIntervals& ray = grid.ray(u, v);
    if (ray.empty()) return {};
    return {true, ray.back().end};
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

    // ---- 位姿:36 段 => 37 点,全部在三角形周界上、z=18、刀轴 +Z ----
    CHECK(demo.op.tool == DemoOperation::ToolKind::FlatEndMill);
    CHECK(demo.op.poses.size() == static_cast<std::size_t>(kSegments) + 1);
    for (const ToolPose& p : demo.op.poses) {
        CHECK_NEAR(perimeterDist(p.tipPosition.x, p.tipPosition.y), 0.0, 1e-9);
        CHECK_NEAR(p.tipPosition.z, kCutZ, 1e-9);
        CHECK_NEAR(p.toolAxis.x, 0.0, 1e-9);
        CHECK_NEAR(p.toolAxis.y, 0.0, 1e-9);
        CHECK_NEAR(p.toolAxis.z, 1.0, 1e-9);
    }
    // 顶点:0=左下,12=右下,24=上,36=闭合回左下。
    CHECK_NEAR(demo.op.poses[0].tipPosition.x, kLeftX, 1e-6);
    CHECK_NEAR(demo.op.poses[0].tipPosition.y, kBotY, 1e-6);
    CHECK_NEAR(demo.op.poses[12].tipPosition.x, kRightX, 1e-6);
    CHECK_NEAR(demo.op.poses[12].tipPosition.y, kBotY, 1e-6);
    CHECK_NEAR(demo.op.poses[24].tipPosition.x, kTopX, 1e-6);
    CHECK_NEAR(demo.op.poses[24].tipPosition.y, kTopY, 1e-6);
    CHECK_NEAR(demo.op.poses[36].tipPosition.x, kLeftX, 1e-6);
    CHECK_NEAR(demo.op.poses[36].tipPosition.y, kBotY, 1e-6);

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

    // ---- 三边槽底:沿边多个采样点均为 z=18 ----
    for (double x : {40.0, 45.0, 50.0, 55.0, 60.0}) {
        const Probe p = probeZ(demo.stock.zGrid, x, kBotY); // 下边
        CHECK(p.hit);
        CHECK_NEAR(p.top, kCutZ, 0.06);
    }
    for (double t : {0.25, 0.5, 0.75}) {
        const Probe right = probeZ(demo.stock.zGrid, kRightX + (kTopX - kRightX) * t,
                                   kBotY + (kTopY - kBotY) * t);
        CHECK(right.hit);
        CHECK_NEAR(right.top, kCutZ, 0.06);
        const Probe left = probeZ(demo.stock.zGrid, kTopX + (kLeftX - kTopX) * t,
                                  kTopY + (kBotY - kTopY) * t);
        CHECK(left.hit);
        CHECK_NEAR(left.top, kCutZ, 0.06);
    }

    // ---- 槽宽 = 刀径 6:三边法向偏移 2.5 已切、3.5 未切 ----
    for (double dy : {2.5, -2.5})
        CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, kBotY + dy).top, kCutZ, 0.06);
    for (double dy : {3.5, -3.5})
        CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, kBotY + dy).top, kTopZ, 1e-9);

    const double rightMidX = 0.5 * (kRightX + kTopX);
    const double rightMidY = 0.5 * (kBotY + kTopY);
    {
        const P2 n{-0.5 * kSqrt3, -0.5}; // 右边内法向
        for (double d : {2.5, -2.5})
            CHECK_NEAR(probeZ(demo.stock.zGrid, rightMidX + n.x * d,
                              rightMidY + n.y * d).top, kCutZ, 0.06);
        for (double d : {3.5, -3.5})
            CHECK_NEAR(probeZ(demo.stock.zGrid, rightMidX + n.x * d,
                              rightMidY + n.y * d).top, kTopZ, 1e-9);
    }
    const double leftMidX = 0.5 * (kLeftX + kTopX);
    const double leftMidY = rightMidY;
    {
        const P2 n{0.5 * kSqrt3, -0.5}; // 左边内法向
        for (double d : {2.5, -2.5})
            CHECK_NEAR(probeZ(demo.stock.zGrid, leftMidX + n.x * d,
                              leftMidY + n.y * d).top, kCutZ, 0.06);
        for (double d : {3.5, -3.5})
            CHECK_NEAR(probeZ(demo.stock.zGrid, leftMidX + n.x * d,
                              leftMidY + n.y * d).top, kTopZ, 1e-9);
    }

    // ---- 中心三角岛完整 ----
    CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, 30.0).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, 34.0).top, kTopZ, 1e-9);
    CHECK_NEAR(probeZ(demo.stock.zGrid, 48.0, 32.0).top, kTopZ, 1e-9);

    // ---- 60° 转角:上顶点外侧 2 mm 已切、8 mm 未切 ----
    CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, kTopY + 2.0).top, kCutZ, 0.06);
    CHECK_NEAR(probeZ(demo.stock.zGrid, 50.0, kTopY + 8.0).top, kTopZ, 1e-9);

    // ---- 分边扫掠:每条边的连续包络可用,不触发离散回退 ----
    for (int k = 0; k < 3; ++k) {
        std::vector<ToolPose> side(demo.op.poses.begin() + k * kPerSide,
                                   demo.op.poses.begin() + (k + 1) * kPerSide + 1);
        const SweptVolumeMesh sv = SweptVolumeBuilder().build(demo.op.profile, side);
        CHECK(!sv.fallbackRecommended);
        CHECK(!sv.mesh.triangles.empty());
    }

    return camx::test::reportAndExit();
}
