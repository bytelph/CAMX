// 连续扫掠网格采样：1 线程与 8 线程结果必须逐射线一致。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Common/task_pool.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/NC/tool_pose_interpolator.h"
#include "Sim/Sweep/swept_mesh_depth_sampler.h"
#include "Sim/Sweep/swept_volume_builder.h"
#include "Sim/Tool/tool_factory.h"
#include "test_runner.h"

#include <cmath>
#include <vector>

namespace {
using namespace camx::sim;

void expectSame(const SweepDepthResult& a, const SweepDepthResult& b) {
    CHECK(a.axis == b.axis);
    CHECK(a.width == b.width);
    CHECK(a.height == b.height);
    CHECK(a.u0 == b.u0);
    CHECK(a.v0 == b.v0);
    CHECK(a.rays.size() == b.rays.size());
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

    const ToolProfile profile = makeBallEndProfile(6.0, 20.0);
    ToolPose a = makeToolPose({0, 0, 30}, {0, 0, 1});
    ToolPose b = makeToolPose({8, 2, 30}, {0, 0, 1});
    const ToolPoseSet set =
        ToolPoseInterpolator::interpolate(a, b, InterpolationConfig{1.0, 0.05});

    SweptVolumeConfig cfg;
    cfg.ringsPerSegment = 6;
    cfg.angularSubdiv = 32;
    const SweptVolumeMesh sv = SweptVolumeBuilder(cfg).build(profile, set.poses);
    CHECK(!sv.fallbackRecommended);
    if (sv.fallbackRecommended) return camx::test::reportAndExit();

    DexelGrid g;
    g.configure(40, 40, -8.0, -8.0, 0.5, 0.5);
    const Aabb swept = sv.mesh.boundingBox();

    TaskPool serial(1);
    TaskPool parallel(8);
    SweptMeshDepthSampler s0(tol, &serial);
    SweptMeshDepthSampler s8(tol, &parallel);
    SweptMeshDepthSampler sn(tol, nullptr);

    for (DexelAxis axis : kAllAxes) {
        const SweepDepthResult r0 = s0.sample(axis, g, swept, sv.mesh);
        const SweepDepthResult rn = sn.sample(axis, g, swept, sv.mesh);
        const SweepDepthResult r8 = s8.sample(axis, g, swept, sv.mesh);
        expectSame(r0, rn);
        expectSame(r0, r8);
    }

    return camx::test::reportAndExit();
}
