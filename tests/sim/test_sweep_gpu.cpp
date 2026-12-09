// Phase 2 单元测试:GPU 扫掠深度采样 vs CPU 参考采样(技术方案 §6.5、§17.2)。
// 二者使用同一份离散刀具网格 / 位姿 / ROI,应在容差内逐像素一致。
// 无 GL 3.3 可用时优雅跳过(返回 0),不使测试失败。
//
// 边界说明:采样网格恰好落在回转体轮廓(例如球头刀赤道 r=D/2)上的射线,CPU 的
// Möller 求交(带 1e-9 容差)与 GPU 光栅化 top-left 规则对「顶点恰在射线上」判定不同,
// 造成约一个圆弧采样步长的深度差(病态/边界像素)。故深度比较用中位数 / 90 分位,
// 而非最大误差(与母线 GPU 修正测试的病态处理一致)。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Sweep/sweep_depth_sampler.h"
#include "Sim/Sweep/sweep_gpu.h"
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

// 比较 GPU 与 CPU 结果:深度误差(对二者均有覆盖的像素)收集后统计中位数 / 90 分位。
struct CompareStat {
    double maxDepthErr = 0.0;
    double medianDepthErr = 0.0;
    double p90DepthErr = 0.0;
    int coverMismatch = 0;
    int bothCovered = 0;
};

CompareStat compare(const SweepDepthResult& g, const SweepDepthResult& c) {
    CompareStat s;
    if (g.width != c.width || g.height != c.height) {
        s.maxDepthErr = 1e30;
        s.medianDepthErr = 1e30;
        s.p90DepthErr = 1e30;
        s.coverMismatch = 1 << 30;
        return s;
    }
    std::vector<double> errs;
    const std::size_t n = static_cast<std::size_t>(g.width) * g.height;
    for (std::size_t i = 0; i < n; ++i) {
        const int px = static_cast<int>(i % g.width);
        const int py = static_cast<int>(i / g.width);
        const bool gc = g.hasCoverage(px, py);
        const bool cc = c.hasCoverage(px, py);
        if (gc != cc) {
            ++s.coverMismatch;
            continue;
        }
        if (!gc) {
            continue;
        }
        ++s.bothCovered;
        errs.push_back(std::fabs(static_cast<double>(g.bottom[i]) -
                                 static_cast<double>(c.bottom[i])));
        errs.push_back(std::fabs(static_cast<double>(g.top[i]) -
                                 static_cast<double>(c.top[i])));
    }
    if (errs.empty()) {
        return s;
    }
    std::sort(errs.begin(), errs.end());
    s.maxDepthErr = errs.back();
    const std::size_t medIdx = errs.size() / 2;
    s.medianDepthErr = errs[medIdx];
    const std::size_t p90Idx = std::min(errs.size() - 1, errs.size() * 9 / 10);
    s.p90DepthErr = errs[p90Idx];
    return s;
}

} // namespace

int main() {
    using namespace camx::sim;

    const GeometryTolerance tol;

    camx::sim::SweepGpuSampler gpu;
    if (!gpu.available()) {
        std::printf("SKIP: GPU 不可用(%s)\n", gpu.error().c_str());
        return 0;
    }

    // ================= 平底刀单刀位(平面,应近精确) =================
    {
        const ToolMesh tool = revolveProfile(makeFlatEndProfile(10.0, 20.0), 32, 8);
        const std::vector<ToolPose> poses{makeToolPose({0, 0, 0}, {0, 0, 1})};
        const Aabb swept = computeSweptAabb(tool.bounds, poses, 0.0);
        const DexelGrid grid = makeZGrid(-5.0, 11, 1.0, -5.0, 11, 1.0);

        const SweepDepthResult c =
            SweepDepthSampler(tol).sample(DexelAxis::Z, grid, swept, tool, poses);
        const SweepDepthResult g = gpu.sample(DexelAxis::Z, grid, swept, tool, poses);

        const CompareStat s = compare(g, c);
        std::printf("[flat] max=%.3g med=%.3g p90=%.3g coverMismatch=%d bothCovered=%d\n",
                    s.maxDepthErr, s.medianDepthErr, s.p90DepthErr, s.coverMismatch,
                    s.bothCovered);
        CHECK(s.bothCovered > 0);
        CHECK(s.maxDepthErr < 1e-3);
        CHECK(s.coverMismatch * 10 < s.bothCovered);
    }

    // ================= 球头刀单刀位(曲面,边界像素病态) =================
    {
        const ToolMesh tool = revolveProfile(makeBallEndProfile(10.0, 20.0), 64, 64);
        const std::vector<ToolPose> poses{makeToolPose({0, 0, 0}, {0, 0, 1})};
        const Aabb swept = computeSweptAabb(tool.bounds, poses, 0.0);
        const DexelGrid grid = makeZGrid(-5.0, 11, 1.0, -5.0, 11, 1.0);

        const SweepDepthResult c =
            SweepDepthSampler(tol).sample(DexelAxis::Z, grid, swept, tool, poses);
        const SweepDepthResult g = gpu.sample(DexelAxis::Z, grid, swept, tool, poses);

        const CompareStat s = compare(g, c);
        std::printf("[ball] max=%.3g med=%.3g p90=%.3g coverMismatch=%d bothCovered=%d\n",
                    s.maxDepthErr, s.medianDepthErr, s.p90DepthErr, s.coverMismatch,
                    s.bothCovered);
        CHECK(s.bothCovered > 0);
        // 内部像素应近精确;仅轮廓边界像素可有一个圆弧步长(≈0.123)的误差。
        CHECK(s.medianDepthErr < 1e-3);
        CHECK(s.p90DepthErr < 1e-2);
        CHECK(s.maxDepthErr < 0.15);
        CHECK(s.coverMismatch * 10 < s.bothCovered);
    }

    // ================= 平底刀扫掠(两刀位并集,平面,应近精确) =================
    {
        const ToolMesh tool = revolveProfile(makeFlatEndProfile(10.0, 20.0), 32, 8);
        const std::vector<ToolPose> poses{
            makeToolPose({0, 0, 0}, {0, 0, 1}),
            makeToolPose({10, 0, 0}, {0, 0, 1})};
        const Aabb swept = computeSweptAabb(tool.bounds, poses, 0.0);
        const DexelGrid grid = makeZGrid(-5.0, 21, 1.0, -5.0, 11, 1.0);

        const SweepDepthResult c =
            SweepDepthSampler(tol).sample(DexelAxis::Z, grid, swept, tool, poses);
        const SweepDepthResult g = gpu.sample(DexelAxis::Z, grid, swept, tool, poses);

        const CompareStat s = compare(g, c);
        std::printf("[swept] max=%.3g med=%.3g p90=%.3g coverMismatch=%d bothCovered=%d\n",
                    s.maxDepthErr, s.medianDepthErr, s.p90DepthErr, s.coverMismatch,
                    s.bothCovered);
        CHECK(s.bothCovered > 0);
        CHECK(s.maxDepthErr < 1e-3);
        CHECK(s.coverMismatch * 10 < s.bothCovered);
    }

    return camx::test::reportAndExit();
}
