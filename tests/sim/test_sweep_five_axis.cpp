// 五轴 / 刀轴连续变化 / 进出件(审计 #10、方案 §17.2)。
//
//   - 姿态变化 → 分类器不再证明单区间;
//   - 连续刀轴变化 → MotionSegmentProcessor 走 CPU 多区间 fallback 且 Applied;
//   - 刀具从工件外进入 → 只去除实际覆盖区域,changedRegion 在工件内。

#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Pipeline/motion_segment_processor.h"
#include "Sim/Sweep/sweep_interval_classifier.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"
#include "test_runner.h"

#include <cmath>
#include <cstddef>

namespace {

using namespace camx::sim;

DexelGrid buildSolidGrid(double lo, double hi, double step) {
    const int n = static_cast<int>(std::lround((hi - lo) / step)) + 1;
    DexelGrid g;
    g.configure(n, n, lo, lo, step, step);
    for (DexelIntervals& ivs : g.rays) ivs = DexelIntervals{{lo, hi}};
    return g;
}

TriDexelModel makeSolidCube(double lo, double hi, double step) {
    TriDexelModel m;
    m.xGrid = buildSolidGrid(lo, hi, step);
    m.yGrid = buildSolidGrid(lo, hi, step);
    m.zGrid = buildSolidGrid(lo, hi, step);
    return m;
}

std::size_t coveredPixels(const SweepDepthResult& r) {
    std::size_t n = 0;
    for (const DexelIntervals& ivs : r.rays) {
        if (!ivs.empty()) ++n;
    }
    return n;
}

} // namespace

int main() {
    using namespace camx::sim;

    const GeometryTolerance tol;
    const ToolProfile profile = makeFlatEndProfile(6.0, 20.0);
    const ToolMesh tool = revolveProfile(profile, 48, 1);

    // ================= 1) 姿态变化 → 不证明单区间 =================
    {
        const std::vector<ToolPose> tilted{
            makeToolPose({0, 0, 0}, {0, 0, 1}),
            makeToolPose({0, 0, 0}, {1, 0, 1}),
        };
        const SweepIntervalAnalysis a = analyzeSweepIntervals(profile, tilted);
        CHECK(a.profileConvex);
        CHECK(!a.orientationConstant);
        CHECK(!a.singleIntervalProven);
        CHECK(!a.reason.empty());
    }

    // ================= 2) 连续刀轴变化(0→45°) → CPU fallback、Applied =================
    {
        std::vector<ToolPose> sweepPoses;
        for (int i = 0; i <= 8; ++i) {
            const double ang = 45.0 * 3.14159265358979323846 / 180.0 *
                               static_cast<double>(i) / 8.0;
            sweepPoses.push_back(makeToolPose({10, 10, 10}, {std::sin(ang), 0.0,
                                                             std::cos(ang)}));
        }
        CHECK(!analyzeSweepIntervals(profile, sweepPoses).singleIntervalProven);

        TriDexelModel model = makeSolidCube(0.0, 20.0, 1.0);
        MotionSegmentOptions opts;
        opts.useGpu = true;
        MotionSegmentProcessor proc(tol, opts);
        const MotionSegmentResult r =
            proc.processPoses(model, profile, tool, sweepPoses, 11u, nullptr);

        CHECK(r.status == MotionSegmentStatus::Applied);
        CHECK(model.version == 1u);
        CHECK(r.stats.fallback[0] && r.stats.fallback[1] && r.stats.fallback[2]);
        CHECK(!r.changedRays.empty());
    }

    // ================= 3) 刀具从工件外进入 =================
    {
        TriDexelModel model = makeSolidCube(0.0, 20.0, 1.0);
        MotionSegmentOptions opts;
        opts.useGpu = false;
        MotionSegmentProcessor proc(tol, opts);

        const ToolPose start = makeToolPose({-10, 10, 10}, {0, 0, 1});
        const ToolPose end = makeToolPose({10, 10, 10}, {0, 0, 1});
        const MotionSegmentResult r = proc.process(model, profile, tool, start, end, 3u);

        CHECK(r.status == MotionSegmentStatus::Applied);
        CHECK(!r.changedRays.empty());
        CHECK(r.changedRegion.intersects(Aabb{{0, 0, 0}, {20, 20, 20}}));
        // 工件外(x<0)不应被标记为变化区域(允许 1 个采样单元的 AABB 外扩)。
        CHECK(r.changedRegion.min.x >= -1.5);
        // changedRegion 现在基于「实际移除材料」:刀具半径 3、终点 x=10,最多到 x≈13,
        // AABB 再外扩 1 个采样单元 → 14。
        CHECK(r.changedRegion.max.x <= 14.5);
    }

    return camx::test::reportAndExit();
}
