// Phase 3 单元测试:解析修正参考采样器 + 「修正前后误差报告」(技术方案 §17.2、§18 Phase 3)。
//
// 「修正前」= 离散网格深度(SweepDepthSampler,Möller 求交);
// 「修正后」= 解析修正深度(AnalyticSweepDepthSampler,回转母线解析求交)。
// 二者之差即离散网格的弦误差,解析修正应把它压到 float 精度,并逼近闭式真值。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Sweep/analytic_sweep_depth_sampler.h"
#include "Sim/Sweep/sweep_depth_sampler.h"
#include "Sim/Sweep/swept_aabb.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"
#include "test_runner.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace {

using camx::sim::DexelGrid;
using camx::sim::SweepDepthResult;
using camx::sim::ToolMesh;
using camx::sim::ToolPose;

DexelGrid makeZGrid(double uMin, double uCount, double du, double vMin, double vCount,
                    double dv) {
    DexelGrid g;
    g.configure(static_cast<int>(uCount), static_cast<int>(vCount), uMin, vMin, du, dv);
    return g;
}

int rayIndex(const SweepDepthResult& r, const DexelGrid& grid, double wx, double wy) {
    const int u = static_cast<int>(std::lround((wx - grid.uMin) / grid.du));
    const int v = static_cast<int>(std::lround((wy - grid.vMin) / grid.dv));
    const int px = u - r.u0;
    const int py = v - r.v0;
    if (px < 0 || px >= r.width || py < 0 || py >= r.height) return -1;
    return py * r.width + px;
}

// 统计「修正前」误差(离散网格 vs 解析)在共同覆盖像素上的分布。
void reportBeforeError(const char* name, const SweepDepthResult& facet,
                       const SweepDepthResult& analytic) {
    std::vector<double> errs;
    for (int py = 0; py < facet.height; ++py) {
        for (int px = 0; px < facet.width; ++px) {
            if (!facet.hasCoverage(px, py) || !analytic.hasCoverage(px, py)) continue;
            const std::size_t i = static_cast<std::size_t>(py) * facet.width + px;
            errs.push_back(std::fabs(static_cast<double>(facet.bottom[i]) -
                                     static_cast<double>(analytic.bottom[i])));
            errs.push_back(std::fabs(static_cast<double>(facet.top[i]) -
                                     static_cast<double>(analytic.top[i])));
        }
    }
    std::sort(errs.begin(), errs.end());
    if (errs.empty()) {
        std::printf("[%s] 无共同覆盖像素\n", name);
        return;
    }
    const double max = errs.back();
    const double med = errs[errs.size() / 2];
    const double p90 = errs[std::min(errs.size() - 1, errs.size() * 9 / 10)];
    std::printf("[%s] 修正前误差 max=%.3g med=%.3g p90=%.3g (n=%zu)\n", name, max, med, p90,
                errs.size());
}

} // namespace

int main() {
    using namespace camx::sim;

    const GeometryTolerance tol;
    AnalyticSweepDepthSampler analytic(tol);

    // ================= 球头刀:解析真值 + 修正前误差 =================
    {
        const ToolMesh tool = revolveProfile(makeBallEndProfile(10.0, 20.0), 64, 64);
        const ToolProfile profile = makeBallEndProfile(10.0, 20.0);
        const std::vector<ToolPose> poses{makeToolPose({0, 0, 0}, {0, 0, 1})};
        const Aabb swept = computeSweptAabb(tool.bounds, poses, 0.0);
        const DexelGrid grid = makeZGrid(-5.0, 11, 1.0, -5.0, 11, 1.0);

        const SweepDepthResult facet =
            SweepDepthSampler(tol).sample(DexelAxis::Z, grid, swept, tool, poses);
        const SweepDepthResult a =
            analytic.sample(DexelAxis::Z, grid, swept, profile, tool, poses);

        // 刀尖 (0,0):解析 bottom=0(闭式),top=20。
        const int c = rayIndex(a, grid, 0.0, 0.0);
        CHECK(c >= 0);
        CHECK_NEAR(a.bottom[static_cast<std::size_t>(c)], 0.0, 1e-5);
        CHECK_NEAR(a.top[static_cast<std::size_t>(c)], 20.0, 1e-5);

        // 半球 (4,0):解析 bottom = 5 - sqrt(25-16) = 2(闭式),不再是「2±弦误差」。
        const int i4 = rayIndex(a, grid, 4.0, 0.0);
        CHECK(i4 >= 0);
        CHECK_NEAR(a.bottom[static_cast<std::size_t>(i4)], 2.0, 1e-5);
        CHECK_NEAR(a.top[static_cast<std::size_t>(i4)], 20.0, 1e-5);

        reportBeforeError("ball", facet, a);
    }

    // ================= 圆角刀:环面解析真值(Newton)+ 修正前误差 =================
    {
        const ToolProfile profile = makeCornerRadiusProfile(10.0, 2.5, 20.0);
        const ToolMesh tool = revolveProfile(profile, 64, 64);
        const std::vector<ToolPose> poses{makeToolPose({0, 0, 0}, {0, 0, 1})};
        const Aabb swept = computeSweptAabb(tool.bounds, poses, 0.0);
        const DexelGrid grid = makeZGrid(-5.0, 11, 1.0, -5.0, 11, 1.0);

        const SweepDepthResult facet =
            SweepDepthSampler(tol).sample(DexelAxis::Z, grid, swept, tool, poses);
        const SweepDepthResult a =
            analytic.sample(DexelAxis::Z, grid, swept, profile, tool, poses);

        // 环面 (4,0):解析 bottom = 2.5 - sqrt(2.5^2 - (4-2.5)^2) = 0.5(网格节点为整坐标)。
        const double expect = 2.5 - std::sqrt(6.25 - 1.5 * 1.5);
        const int c = rayIndex(a, grid, 4.0, 0.0);
        CHECK(c >= 0);
        CHECK_NEAR(a.bottom[static_cast<std::size_t>(c)], expect, 1e-5);

        // 底面 (0,0):bottom=0。
        const int z = rayIndex(a, grid, 0.0, 0.0);
        CHECK(z >= 0);
        CHECK_NEAR(a.bottom[static_cast<std::size_t>(z)], 0.0, 1e-5);

        reportBeforeError("corner", facet, a);
    }

    return camx::test::reportAndExit();
}
