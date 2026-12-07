// 球头刀竖直下刀(钻)集成测试。
//
// 场景:40×40×20 实心毛坯,Φ6 球头刀在 (20,20) 竖直向下,只有 Z 改变
// (刀尖 z:18 → 14),刀轴 +Z。
//
// 验证:
//   - 所有运动段 Applied,version = 段数;
//   - 纯轴向运动走连续扫掠网格(论文 2.2.2 ②:球面赤道包络 + 前端球冠),
//     不再回退离散;
//   - 孔底 = 下刀终点处球面的下半球(球心 z=17、半径 3);
//   - 孔壁半径 = 刀半径 3;孔外材料保持原顶面;
//   - 同一半径不同角度深度一致(无扇贝纹)。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Demo/three_axis_demo.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Pipeline/motion_segment_processor.h"
#include "Sim/Tool/tool_mesh.h"
#include "test_runner.h"

#include <cmath>
#include <cstddef>

namespace {

using namespace camx::sim;

struct Probe {
    bool hit = false;
    double top = 0.0;
    double x = 0.0;
    double y = 0.0;
};

// Z 向 Dexel:射线 (u,v) = (x,y)。
Probe probeZ(const DexelGrid& grid, double x, double y) {
    if (grid.du <= 0.0 || grid.dv <= 0.0) return {};
    const int u = static_cast<int>(std::lround((x - grid.uMin) / grid.du));
    const int v = static_cast<int>(std::lround((y - grid.vMin) / grid.dv));
    if (!grid.inRange(u, v)) return {};
    const DexelIntervals& ray = grid.ray(u, v);
    if (ray.empty()) return {};
    return {true, ray.back().end, grid.uMin + u * grid.du, grid.vMin + v * grid.dv};
}

} // namespace

int main() {
    using namespace camx::sim;

    constexpr double kStep = 0.5;  // Dexel 步长
    constexpr double kToolR = 3.0; // Φ6 球头
    constexpr double kTipEnd = 14.0;
    constexpr double kBallCenterZ = kTipEnd + kToolR; // 17

    BallHoleDemo demo = buildBallHoleDemo(kStep, 12);
    CHECK(demo.op.tool == DemoOperation::ToolKind::BallEndMill);
    CHECK(demo.op.poses.size() == 13);
    CHECK(demo.stock.zGrid.uCount == 81); // (40/0.5)+1
    {
        const ToolPose& first = demo.op.poses.front();
        CHECK_NEAR(first.tipPosition.x, 20.0, 1e-9);
        CHECK_NEAR(first.tipPosition.y, 20.0, 1e-9);
        CHECK_NEAR(first.tipPosition.z, 18.0, 1e-9);
        const ToolPose& last = demo.op.poses.back();
        CHECK_NEAR(last.tipPosition.x, 20.0, 1e-9); // 只有 Z 改变
        CHECK_NEAR(last.tipPosition.y, 20.0, 1e-9);
        CHECK_NEAR(last.tipPosition.z, 14.0, 1e-9);
    }

    // ---- 逐段切削:全部 Applied,且纯轴向也走连续扫掠网格 ----
    MotionSegmentOptions opts;
    opts.useGpu = false;
    opts.sweepGeometry = SweepGeometry::Continuous;
    MotionSegmentProcessor proc(GeometryTolerance{}, opts);

    const ToolMesh tool = revolveProfileWithTolerance(demo.op.profile, 0.005);
    std::uint64_t segmentId = 0;
    int applied = 0;
    int continuous = 0;
    const std::size_t segments = demo.op.poses.size() - 1;
    for (std::size_t i = 0; i + 1 < demo.op.poses.size(); ++i) {
        const MotionSegmentResult r =
            proc.process(demo.stock, demo.op.profile, tool, demo.op.poses[i],
                         demo.op.poses[i + 1], ++segmentId);
        CHECK(r.status == MotionSegmentStatus::Applied);
        if (r.status == MotionSegmentStatus::Applied) ++applied;
        if (r.stats.continuous[2]) ++continuous;
    }
    CHECK(applied == static_cast<int>(segments));
    CHECK(continuous == static_cast<int>(segments)); // 纯 Z 向不再回退离散
    CHECK(demo.stock.version == segments);

    // ---- 孔底 = 终点球面的下半球:z = 17 - sqrt(R² - d²) ----
    auto analyticFloor = [&](double d) {
        return kBallCenterZ - std::sqrt(std::max(0.0, kToolR * kToolR - d * d));
    };
    {
        const Probe center = probeZ(demo.stock.zGrid, 20.0, 20.0);
        CHECK(center.hit);
        CHECK_NEAR(center.top, analyticFloor(0.0), 0.05); // = 14
        std::printf("hole center: top=%.4f expect=%.4f\n", center.top, analyticFloor(0.0));

        const Probe d1 = probeZ(demo.stock.zGrid, 21.0, 20.0);
        CHECK(d1.hit);
        CHECK_NEAR(d1.top, analyticFloor(1.0), 0.05);

        const Probe d2 = probeZ(demo.stock.zGrid, 22.5, 20.0);
        CHECK(d2.hit);
        CHECK_NEAR(d2.top, analyticFloor(2.5), 0.05);

        // 孔壁:半径 3 处 = 球面赤道 = z 17(刀半径处)
        const Probe wall = probeZ(demo.stock.zGrid, 23.0, 20.0);
        CHECK(wall.hit);
        CHECK_NEAR(wall.top, kBallCenterZ, 0.12);

        // 孔外:保持毛坯顶面
        const Probe out = probeZ(demo.stock.zGrid, 24.0, 20.0);
        CHECK(out.hit);
        CHECK_NEAR(out.top, 20.0, 1e-9);
    }

    // ---- 无扇贝纹:同一半径不同角度 ----
    {
        const double r = 2.0;
        double worst = 0.0;
        int checked = 0;
        for (int k = 0; k < 16; ++k) {
            const double a = 2.0 * 3.14159265358979323846 * k / 16.0;
            const double x = 20.0 + r * std::cos(a);
            const double y = 20.0 + r * std::sin(a);
            const Probe p = probeZ(demo.stock.zGrid, x, y);
            if (!p.hit) continue;
            ++checked;
            const double d = std::hypot(p.x - 20.0, p.y - 20.0);
            worst = std::max(worst, std::fabs(p.top - analyticFloor(d)));
        }
        CHECK(checked >= 12);
        std::printf("ring r=2: %d samples, max deviation = %.4f\n", checked, worst);
        CHECK(worst <= 0.05); // 连续扫掠 + 0.5 mm Dexel
    }

    return camx::test::reportAndExit();
}
