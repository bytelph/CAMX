// 离散 CPU 采样：1 线程与 8 线程必须逐射线一致（含 unbalanced 警告）。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Common/task_pool.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/NC/tool_pose_interpolator.h"
#include "Sim/Sweep/sweep_depth_sampler.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"
#include "test_runner.h"

#include <algorithm>

namespace {
using namespace camx::sim;

void expectSame(const SweepDepthResult& a, const SweepDepthResult& b) {
    CHECK(a.axis == b.axis);
    CHECK(a.width == b.width);
    CHECK(a.height == b.height);
    CHECK(a.rays.size() == b.rays.size());
    CHECK(a.warnings.size() == b.warnings.size());
    const std::size_t n = std::min(a.rays.size(), b.rays.size());
    for (std::size_t i = 0; i < n; ++i) {
        CHECK(a.rays[i].size() == b.rays[i].size());
        const std::size_t m = std::min(a.rays[i].size(), b.rays[i].size());
        for (std::size_t k = 0; k < m; ++k) {
            CHECK(a.rays[i][k].begin == b.rays[i][k].begin);
            CHECK(a.rays[i][k].end == b.rays[i][k].end);
        }
    }
}
} // namespace

int main() {
    using namespace camx::sim;
    const GeometryTolerance tol;

    const ToolProfile profile = makeFlatEndProfile(6.0, 20.0);
    const ToolMesh tool = revolveProfile(profile, 32, 8);

    // 非共线、非单区间路径：让 CPU 精确多区间采样参与。
    const ToolPose a = makeToolPose({0, 0, 10}, {0, 0, 1});
    const ToolPose b = makeToolPose({8, 3, 10}, {0.2, 0.1, 0.97});
    const ToolPoseSet set =
        ToolPoseInterpolator::interpolate(a, b, InterpolationConfig{1.0, 0.05});

    DexelGrid g;
    g.configure(30, 30, -7.0, -7.0, 0.5, 0.5);
    const Aabb swept = tool.mesh.boundingBox();

    TaskPool serial(1);
    TaskPool parallel(8);
    SweepDepthSampler s0(tol, {}, &serial);
    SweepDepthSampler s8(tol, {}, &parallel);
    SweepDepthSampler sn(tol, {}, nullptr);

    for (DexelAxis axis : kAllAxes) {
        const SweepDepthResult r0 = s0.sample(axis, g, swept, tool, set.poses);
        const SweepDepthResult rn = sn.sample(axis, g, swept, tool, set.poses);
        const SweepDepthResult r8 = s8.sample(axis, g, swept, tool, set.poses);
        expectSame(r0, rn);
        expectSame(r0, r8);
    }

    return camx::test::reportAndExit();
}
