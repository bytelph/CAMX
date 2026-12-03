// Phase 2 单元测试:CPU 参考扫掠深度采样(技术方案 §6.6、§17.2 的基准)。
// 覆盖:平底刀/球头刀单刀位深度、扫掠体(多刀位并集)、以及 Phase1+Phase2 减材集成。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Dexel/tri_dexel_boolean.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/NC/tool_pose_interpolator.h"
#include "Sim/Sweep/sweep_depth_sampler.h"
#include "Sim/Sweep/swept_aabb.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"
#include "test_runner.h"

#include <cmath>

namespace {

using camx::sim::DexelGrid;
using camx::sim::SweepDepthResult;
using camx::sim::ToolMesh;
using camx::sim::ToolPose;
using camx::sim::Vec3;

// 造 Z-Dexel 网格:cell (i,j) 中心 = (uMin + i*du, vMin + j*dv)。
DexelGrid makeZGrid(double uMin, double uCount, double du, double vMin, double vCount,
                    double dv) {
    DexelGrid g;
    g.configure(static_cast<int>(uCount), static_cast<int>(vCount), uMin, vMin, du, dv);
    return g;
}

// 世界 (wx,wy)(Z 采样)对应射线在结果缓存中的线性下标;不在 ROI 内返回 -1。
int rayIndex(const SweepDepthResult& r, const DexelGrid& grid, double wx, double wy) {
    const int u = static_cast<int>(std::lround((wx - grid.uMin) / grid.du));
    const int v = static_cast<int>(std::lround((wy - grid.vMin) / grid.dv));
    const int px = u - r.u0;
    const int py = v - r.v0;
    if (px < 0 || px >= r.width || py < 0 || py >= r.height) return -1;
    return py * r.width + px;
}

} // namespace

int main() {
    using namespace camx::sim;

    const GeometryTolerance tol;

    // ================= 平底刀单刀位 =================
    // D=10(r=5), L=20,刀尖原点刀轴 +Z。Z-Dexel 网格 [-5,5]²,du=dv=1。
    {
        const ToolMesh tool = revolveProfile(makeFlatEndProfile(10.0, 20.0), 32, 8);
        const std::vector<ToolPose> poses{makeToolPose({0, 0, 0}, {0, 0, 1})};
        const Aabb swept = computeSweptAabb(tool.bounds, poses, 0.0);
        const DexelGrid grid = makeZGrid(-5.0, 11, 1.0, -5.0, 11, 1.0);
        const SweepDepthResult r =
            SweepDepthSampler(tol).sample(DexelAxis::Z, grid, swept, tool, poses);

        // 轴心射线 (0,0):底面 z=0,顶面 z=20
        const int c = rayIndex(r, grid, 0.0, 0.0);
        CHECK(c >= 0);
        CHECK(r.hasCoverage(c % r.width, c / r.width));
        CHECK_NEAR(r.bottomAt(c % r.width, c / r.width), 0.0, 1e-6);
        CHECK_NEAR(r.topAt(c % r.width, c / r.width), 20.0, 1e-6);

        // 内部射线 (4,0):同样 0→20
        const int i4 = rayIndex(r, grid, 4.0, 0.0);
        CHECK(i4 >= 0);
        CHECK_NEAR(r.bottomAt(i4 % r.width, i4 / r.width), 0.0, 1e-6);
        CHECK_NEAR(r.topAt(i4 % r.width, i4 / r.width), 20.0, 1e-6);

        // 外部射线 (-5,-5)(r≈7.07>5):无覆盖
        const int o = rayIndex(r, grid, -5.0, -5.0);
        CHECK(o >= 0);
        CHECK(!r.hasCoverage(o % r.width, o / r.width));
    }

    // ================= 球头刀单刀位 =================
    // D=10(r=5), L=20。射线 (4,0) 进入半球 z = 5 - √(25-16) = 2(离散误差内)。
    {
        const ToolMesh tool = revolveProfile(makeBallEndProfile(10.0, 20.0), 64, 64);
        const std::vector<ToolPose> poses{makeToolPose({0, 0, 0}, {0, 0, 1})};
        const Aabb swept = computeSweptAabb(tool.bounds, poses, 0.0);
        const DexelGrid grid = makeZGrid(-5.0, 11, 1.0, -5.0, 11, 1.0);
        const SweepDepthResult r =
            SweepDepthSampler(tol).sample(DexelAxis::Z, grid, swept, tool, poses);

        // 轴心 (0,0):刀尖 z=0 → 顶面 z=20
        const int c = rayIndex(r, grid, 0.0, 0.0);
        CHECK(c >= 0);
        CHECK_NEAR(r.bottomAt(c % r.width, c / r.width), 0.0, 1e-6);
        CHECK_NEAR(r.topAt(c % r.width, c / r.width), 20.0, 1e-6);

        // (4,0):半球底 z≈2
        const int i4 = rayIndex(r, grid, 4.0, 0.0);
        CHECK(i4 >= 0);
        CHECK_NEAR(r.bottomAt(i4 % r.width, i4 / r.width), 2.0, 0.05);
        CHECK_NEAR(r.topAt(i4 % r.width, i4 / r.width), 20.0, 1e-6);
    }

    // ================= 平底刀扫掠(两刀位并集) =================
    // 刀尖从 (0,0,0) 平移到 (10,0,0),扫掠体 x∈[-5,15]。
    {
        const ToolMesh tool = revolveProfile(makeFlatEndProfile(10.0, 20.0), 32, 8);
        const std::vector<ToolPose> poses{
            makeToolPose({0, 0, 0}, {0, 0, 1}),
            makeToolPose({10, 0, 0}, {0, 0, 1})};
        const Aabb swept = computeSweptAabb(tool.bounds, poses, 0.0);
        // 扫掠体 x∈[-5,15]
        CHECK(std::fabs(swept.min.x + 5.0) < 1e-9);
        CHECK(std::fabs(swept.max.x - 15.0) < 1e-9);

        const DexelGrid grid = makeZGrid(-5.0, 21, 1.0, -5.0, 11, 1.0);
        const SweepDepthResult r =
            SweepDepthSampler(tol).sample(DexelAxis::Z, grid, swept, tool, poses);

        // 中间 (5,0):两端圆柱均覆盖
        const int mid = rayIndex(r, grid, 5.0, 0.0);
        CHECK(mid >= 0);
        CHECK_NEAR(r.bottomAt(mid % r.width, mid / r.width), 0.0, 1e-6);
        CHECK_NEAR(r.topAt(mid % r.width, mid / r.width), 20.0, 1e-6);

        // 末端 (14,0):末端圆柱覆盖(中心 (10,0),半径 5)
        const int end = rayIndex(r, grid, 14.0, 0.0);
        CHECK(end >= 0);
        CHECK_NEAR(r.bottomAt(end % r.width, end / r.width), 0.0, 1e-6);
    }

    // ================= Phase1 + Phase2 减材集成 =================
    // 工件 Z-Dexel 全射线填 [0,40];平底刀在原点减掉 [0,20] 的圆柱。
    {
        const ToolMesh tool = revolveProfile(makeFlatEndProfile(10.0, 20.0), 32, 8);
        const std::vector<ToolPose> poses{makeToolPose({0, 0, 0}, {0, 0, 1})};
        const Aabb swept = computeSweptAabb(tool.bounds, poses, 0.0);

        DexelGrid grid = makeZGrid(-5.0, 11, 1.0, -5.0, 11, 1.0);
        for (auto& ray : grid.rays) ray.push_back({0.0, 40.0});

        const SweepDepthResult r =
            SweepDepthSampler(tol).sample(DexelAxis::Z, grid, swept, tool, poses);
        const DexelGrid sweepGrid = r.toSweepGrid(grid, tol);

        // 轴心射线:扫掠网格中应为单个区间 [0,20](不再用 bottom/top 填洞)。
        const int su = static_cast<int>(std::lround((0.0 - grid.uMin) / grid.du));
        const int sv = static_cast<int>(std::lround((0.0 - grid.vMin) / grid.dv));
        CHECK(sweepGrid.ray(su, sv).size() == 1);
        CHECK_NEAR(sweepGrid.ray(su, sv)[0].begin, 0.0, 1e-6);
        CHECK_NEAR(sweepGrid.ray(su, sv)[0].end, 20.0, 1e-6);

        TriDexelBoolean boolean(tol);
        const BooleanUpdateResult upd = boolean.subtractAxis(DexelAxis::Z, grid, sweepGrid);
        CHECK(upd.ok);

        // 轴心射线:减掉 [0,20],剩 [20,40]
        const int u = static_cast<int>(std::lround((0.0 - grid.uMin) / grid.du));
        const int v = static_cast<int>(std::lround((0.0 - grid.vMin) / grid.dv));
        const auto& axisRay = grid.ray(u, v);
        CHECK(axisRay.size() == 1);
        CHECK_NEAR(axisRay[0].begin, 20.0, 1e-6);
        CHECK_NEAR(axisRay[0].end, 40.0, 1e-6);

        // 外部射线 (-5,-5):未减,仍 [0,40]
        const int uo = static_cast<int>(std::lround((-5.0 - grid.uMin) / grid.du));
        const int vo = static_cast<int>(std::lround((-5.0 - grid.vMin) / grid.dv));
        const auto& outRay = grid.ray(uo, vo);
        CHECK(outRay.size() == 1);
        CHECK_NEAR(outRay[0].begin, 0.0, 1e-6);
        CHECK_NEAR(outRay[0].end, 40.0, 1e-6);
    }

    return camx::test::reportAndExit();
}
