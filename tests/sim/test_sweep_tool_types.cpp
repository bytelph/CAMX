// 刀具类型覆盖(审计 #10):球头 / 圆角 / 锥度 / 锥度圆角,直线运动。
//
// 对每种刀具:
//   - 分类器判为凸(可走 GPU 单区间路径);
//   - CPU 离散采样与 CPU 解析修正采样在中心像素一致(≤0.05 mm);
//   - 刀具远离网格 → 无覆盖;部分进入 → 覆盖像素数减少。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Sweep/analytic_sweep_depth_sampler.h"
#include "Sim/Sweep/sweep_depth_sampler.h"
#include "Sim/Sweep/sweep_interval_classifier.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"
#include "test_runner.h"

#include <cmath>
#include <cstddef>
#include <vector>

namespace {

using namespace camx::sim;

int pixelU(const SweepDepthResult& r, double u) {
    return static_cast<int>(std::lround((u - r.uMin) / r.du)) - r.u0;
}
int pixelV(const SweepDepthResult& r, double v) {
    return static_cast<int>(std::lround((v - r.vMin) / r.dv)) - r.v0;
}

std::size_t coveredPixels(const SweepDepthResult& r) {
    std::size_t n = 0;
    for (const DexelIntervals& ivs : r.rays) {
        if (!ivs.empty()) ++n;
    }
    return n;
}

void checkTool(const char* name, const ToolProfile& profile, const GeometryTolerance& tol,
               const DexelGrid& grid) {
    const ToolMesh tool = revolveProfile(profile, 48, 1);
    const std::vector<ToolPose> poses{makeToolPose({0, 0, 0}, {0, 0, 1})};
    const Aabb swept = tool.bounds;

    CHECK(isProfileConvex(profile));
    const SweepIntervalAnalysis analysis = analyzeSweepIntervals(profile, poses);
    CHECK(analysis.singleIntervalProven);

    const SweepDepthResult discrete =
        SweepDepthSampler(tol).sample(DexelAxis::Z, grid, swept, tool, poses);
    const SweepDepthResult analytic = AnalyticSweepDepthSampler(tol).sample(
        DexelAxis::Z, grid, swept, profile, tool, poses);

    const int px = pixelU(discrete, 0.0);
    const int py = pixelV(discrete, 0.0);
    CHECK(discrete.hasCoverage(px, py));
    CHECK(analytic.hasCoverage(px, py));
    if (discrete.hasCoverage(px, py) && analytic.hasCoverage(px, py)) {
        const double bErr = std::fabs(discrete.bottomAt(px, py) - analytic.bottomAt(px, py));
        const double tErr = std::fabs(discrete.topAt(px, py) - analytic.topAt(px, py));
        std::printf("[%s] center bottomErr=%.3g topErr=%.3g\n", name, bErr, tErr);
        CHECK(bErr <= 0.05);
        CHECK(tErr <= 0.05);
    }

    // 远离网格 → 无覆盖。
    const std::vector<ToolPose> farPoses{makeToolPose({100, 0, 0}, {0, 0, 1})};
    const SweepDepthResult far =
        SweepDepthSampler(tol).sample(DexelAxis::Z, grid, swept, tool, farPoses);
    CHECK(coveredPixels(far) == 0);

    // 部分进入 → 覆盖像素数严格少于中心位姿。
    const std::vector<ToolPose> edgePoses{makeToolPose({4.9, 0, 0}, {0, 0, 1})};
    const SweepDepthResult edge =
        SweepDepthSampler(tol).sample(DexelAxis::Z, grid, swept, tool, edgePoses);
    CHECK(coveredPixels(edge) > 0);
    CHECK(coveredPixels(edge) < coveredPixels(discrete));
}

} // namespace

int main() {
    using namespace camx::sim;

    const GeometryTolerance tol;
    DexelGrid grid;
    grid.configure(21, 21, -5.0, -5.0, 0.5, 0.5);

    checkTool("ball", makeBallEndProfile(10.0, 20.0), tol, grid);
    checkTool("corner", makeCornerRadiusProfile(10.0, 2.0, 20.0), tol, grid);
    checkTool("taper", makeTaperProfile(2.0, 10.0, 10.0, 20.0), tol, grid);
    checkTool("taperCorner", makeTaperCornerProfile(4.0, 2.0, 10.0, 10.0, 20.0), tol, grid);

    return camx::test::reportAndExit();
}
