// 3 轴双刀演示场景（Z-MAP 高度场）集成测试。
//
// 场景：100×60×20 实心长方体毛坯，两条沿 +X 的直线槽（y=20 平底刀，y=40 球头刀），
// 刀尖 z=18、刀轴 +Z。验证毛坯初始化、刀路、逐段 Z-MAP 高度更新、槽底深度与球头圆弧抬升。

#include "Sim/Demo/three_axis_demo.h"
#include "Sim/Sweep/swept_volume_builder.h"
#include "Sim/ZMap/zmap_model.h"
#include "Sim/ZMap/zmap_sweep.h"
#include "test_runner.h"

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

void checkPose(const ToolPose& pose, double x, double y, double z) {
    CHECK_NEAR(pose.tipPosition.x, x, 1e-9);
    CHECK_NEAR(pose.tipPosition.y, y, 1e-9);
    CHECK_NEAR(pose.tipPosition.z, z, 1e-9);
    CHECK_NEAR(pose.toolAxis.x, 0.0, 1e-9);
    CHECK_NEAR(pose.toolAxis.y, 0.0, 1e-9);
    CHECK_NEAR(pose.toolAxis.z, 1.0, 1e-9);
}

} // namespace

int main() {
    using namespace camx::sim;

    constexpr double kStep = 1.0;
    constexpr int kSegmentsPerLine = 10;
    constexpr double kToolRadius = 3.0;
    constexpr double kCutBottom = 18.0;

    ThreeAxisTwoLineDemo demo = buildThreeAxisTwoLineDemo(kStep, kSegmentsPerLine);

    // ---- Z-MAP 毛坯：100×60×20，节点 101×61，初始顶面 20、底面 0 ----
    CHECK_NEAR(demo.spec.xMax, 100.0, 1e-9);
    CHECK_NEAR(demo.spec.yMax, 60.0, 1e-9);
    CHECK_NEAR(demo.spec.zMax, 20.0, 1e-9);
    CHECK(demo.stock.nx == 101);
    CHECK(demo.stock.ny == 61);
    {
        const Probe p = probeZ(demo.stock, 50.0, 30.0);
        CHECK(p.hit);
        CHECK_NEAR(p.top, 20.0, 1e-9);
        CHECK_NEAR(demo.stock.zBase, 0.0, 1e-9);
    }

    // ---- 两条 3 轴直线刀路 ----
    CHECK(demo.flatOp.tool == DemoOperation::ToolKind::FlatEndMill);
    CHECK(demo.ballOp.tool == DemoOperation::ToolKind::BallEndMill);
    CHECK(demo.flatOp.poses.size() == static_cast<std::size_t>(kSegmentsPerLine) + 1);
    CHECK(demo.ballOp.poses.size() == static_cast<std::size_t>(kSegmentsPerLine) + 1);
    if (demo.flatOp.poses.size() == static_cast<std::size_t>(kSegmentsPerLine) + 1 &&
        demo.ballOp.poses.size() == static_cast<std::size_t>(kSegmentsPerLine) + 1) {
        checkPose(demo.flatOp.poses.front(), 25.0, 20.0, kCutBottom);
        checkPose(demo.flatOp.poses.back(), 75.0, 20.0, kCutBottom);
        checkPose(demo.ballOp.poses.front(), 25.0, 40.0, kCutBottom);
        checkPose(demo.ballOp.poses.back(), 75.0, 40.0, kCutBottom);
    }

    // ---- 逐段 Z-MAP 切削：全部 Applied ----
    ZMapSweepProcessor proc;
    std::uint64_t segmentId = 0;
    for (DemoOperation* op : {&demo.flatOp, &demo.ballOp}) {
        for (std::size_t i = 0; i + 1 < op->poses.size(); ++i) {
            const ZMapSweepResult r =
                proc.process(demo.stock, op->profile, op->poses[i], op->poses[i + 1],
                             ++segmentId);
            CHECK(r.status == ZMapSweepStatus::Applied);
        }
    }
    CHECK(demo.stock.version == 2u * kSegmentsPerLine);

    // ---- 平底槽：中心与半径内均为平底 ----
    {
        const Probe center = probeZ(demo.stock, 50.0, 20.0);
        CHECK(center.hit);
        CHECK_NEAR(center.top, kCutBottom, 0.05);

        const Probe offRadius = probeZ(demo.stock, 50.0, 22.0);
        CHECK(offRadius.hit);
        CHECK_NEAR(offRadius.top, kCutBottom, 0.05);
    }

    // ---- 球头槽：中心深度相同，偏 2 mm 处按圆弧抬升 ----
    {
        const Probe center = probeZ(demo.stock, 50.0, 40.0);
        CHECK(center.hit);
        CHECK_NEAR(center.top, kCutBottom, 0.05);

        const double expected =
            kCutBottom + kToolRadius - std::sqrt(kToolRadius * kToolRadius - 4.0);
        const Probe offset = probeZ(demo.stock, 50.0, 42.0);
        CHECK(offset.hit);
        CHECK_NEAR(offset.top, expected, 0.1);
    }

    // ---- 槽间与槽外保持原始顶面 ----
    {
        const Probe between = probeZ(demo.stock, 50.0, 30.0);
        CHECK(between.hit);
        CHECK_NEAR(between.top, 20.0, 0.05);

        const Probe outside = probeZ(demo.stock, 50.0, 24.0);
        CHECK(outside.hit);
        CHECK_NEAR(outside.top, 20.0, 0.05);
    }

    // ---- GUI「扫掠」显示：平底刀/球头刀均应生成连续扫掠网格 ----
    {
        SweptVolumeConfig cfg;
        cfg.ringsPerSegment = 8;
        cfg.angularSubdiv = 48;
        const SweptVolumeBuilder builder(cfg);
        const SweptVolumeMesh flat = builder.build(demo.flatOp.profile, demo.flatOp.poses);
        const SweptVolumeMesh ball = builder.build(demo.ballOp.profile, demo.ballOp.poses);
        CHECK(!flat.fallbackRecommended);
        CHECK(!ball.fallbackRecommended);
        if (!flat.fallbackRecommended) {
            const Aabb bb = flat.mesh.boundingBox();
            CHECK_NEAR(bb.min.y, 17.0, 0.2);
            CHECK_NEAR(bb.max.y, 23.0, 0.2);
            CHECK_NEAR(bb.min.z, kCutBottom, 1e-6);
        }
    }

    return camx::test::reportAndExit();
}
