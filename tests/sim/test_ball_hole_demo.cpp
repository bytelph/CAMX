// 球头刀竖直下刀（钻）Z-MAP 高度场集成测试。
//
// 场景：40×40×20 实心毛坯，Φ6 球头刀在 (20,20) 竖直向下，刀尖 z 18 → 14，刀轴 +Z。
// 验证：逐段 Applied、孔底 = 终点球面下半球、孔壁半径 = 3、无扇贝纹。

#include "Sim/Demo/three_axis_demo.h"
#include "Sim/Tool/tool_factory.h"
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
    double x = 0.0;
    double y = 0.0;
};

Probe probeZ(const ZMapModel& model, double x, double y) {
    int u = 0, v = 0;
    if (!model.nearestNode(x, y, u, v)) return {};
    return {true, model.heightAt(u, v), model.xMin + u * model.dx,
            model.yMin + v * model.dy};
}

} // namespace

int main() {
    using namespace camx::sim;

    constexpr double kStep = 0.5;
    constexpr double kToolR = 3.0;
    constexpr double kTipEnd = 14.0;
    constexpr double kBallCenterZ = kTipEnd + kToolR;

    BallHoleDemo demo = buildBallHoleDemo(kStep, 12);
    CHECK(demo.op.tool == DemoOperation::ToolKind::BallEndMill);
    CHECK(demo.op.poses.size() == 13);
    CHECK(demo.stock.nx == 81);
    CHECK(demo.stock.ny == 81);
    {
        const ToolPose& first = demo.op.poses.front();
        CHECK_NEAR(first.tipPosition.x, 20.0, 1e-9);
        CHECK_NEAR(first.tipPosition.y, 20.0, 1e-9);
        CHECK_NEAR(first.tipPosition.z, 18.0, 1e-9);
        const ToolPose& last = demo.op.poses.back();
        CHECK_NEAR(last.tipPosition.x, 20.0, 1e-9);
        CHECK_NEAR(last.tipPosition.y, 20.0, 1e-9);
        CHECK_NEAR(last.tipPosition.z, 14.0, 1e-9);
    }

    ZMapSweepProcessor proc;
    std::uint64_t segmentId = 0;
    const std::size_t segments = demo.op.poses.size() - 1;
    int applied = 0;
    for (std::size_t i = 0; i + 1 < demo.op.poses.size(); ++i) {
        const ZMapSweepResult r = proc.process(demo.stock, demo.op.profile,
                                               demo.op.poses[i], demo.op.poses[i + 1],
                                               ++segmentId);
        CHECK(r.status == ZMapSweepStatus::Applied);
        if (r.status == ZMapSweepStatus::Applied) ++applied;
    }
    CHECK(applied == static_cast<int>(segments));
    CHECK(demo.stock.version == segments);

    auto analyticFloor = [&](double d) {
        return kBallCenterZ - std::sqrt(std::max(0.0, kToolR * kToolR - d * d));
    };
    {
        const Probe center = probeZ(demo.stock, 20.0, 20.0);
        CHECK(center.hit);
        CHECK_NEAR(center.top, analyticFloor(0.0), 0.05);
        std::printf("hole center: top=%.4f expect=%.4f\n", center.top, analyticFloor(0.0));

        const Probe d1 = probeZ(demo.stock, 21.0, 20.0);
        CHECK(d1.hit);
        CHECK_NEAR(d1.top, analyticFloor(1.0), 0.05);

        const Probe d2 = probeZ(demo.stock, 22.5, 20.0);
        CHECK(d2.hit);
        CHECK_NEAR(d2.top, analyticFloor(2.5), 0.05);

        const Probe wall = probeZ(demo.stock, 23.0, 20.0);
        CHECK(wall.hit);
        CHECK_NEAR(wall.top, kBallCenterZ, 0.12);

        const Probe out = probeZ(demo.stock, 24.0, 20.0);
        CHECK(out.hit);
        CHECK_NEAR(out.top, 20.0, 1e-9);
    }

    // ---- 无扇贝纹：同一半径不同角度 ----
    {
        const double r = 2.0;
        double worst = 0.0;
        int checked = 0;
        for (int k = 0; k < 16; ++k) {
            const double a = 2.0 * 3.14159265358979323846 * k / 16.0;
            const double x = 20.0 + r * std::cos(a);
            const double y = 20.0 + r * std::sin(a);
            const Probe p = probeZ(demo.stock, x, y);
            if (!p.hit) continue;
            ++checked;
            const double d = std::hypot(p.x - 20.0, p.y - 20.0);
            worst = std::max(worst, std::fabs(p.top - analyticFloor(d)));
        }
        CHECK(checked >= 12);
        std::printf("ring r=2: %d samples, max deviation = %.4f\n", checked, worst);
        CHECK(worst <= 0.06);
    }

    // ---- 非 +Z 刀轴必须被 Z-MAP 拒绝（应路由到 Tri-Dexel）----
    {
        ZMapModel tiny = demo.stock;
        const ToolPose tilted = makeToolPose({20.0, 20.0, 18.0}, {0.1, 0.0, 1.0});
        const ZMapSweepResult r =
            proc.process(tiny, demo.op.profile, tilted, tilted, 999);
        CHECK(r.status == ZMapSweepStatus::Rejected);
        CHECK(tiny.version == demo.stock.version);
    }

    return camx::test::reportAndExit();
}
