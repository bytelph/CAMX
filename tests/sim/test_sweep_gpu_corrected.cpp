// Phase 3 单元测试:GPU 解析修正采样 vs CPU 解析修正参考采样(技术方案 §7.5)。
// 二者对同一母线段参数 / 位姿逆矩阵 / ROI 做解析求交,只应在 float 精度内一致。
// 无 GL 3.3 可用时优雅跳过(返回 0),不使测试失败。
//
// 边界说明:采样网格恰好落在回转体轮廓(如球头刀赤道 r=D/2)上的射线,GPU 光栅化
// top-left 规则与 CPU 的 Möller 候选求交对「顶点恰在射线上」判定不同,造成覆盖/深度
// 的病态差异;故深度比较用中位数 / 90 分位,而非最大误差(与 Phase 2 GPU 测试一致)。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Sweep/analytic_sweep_depth_sampler.h"
#include "Sim/Sweep/sweep_gpu.h"
#include "Sim/Sweep/sweep_gpu_corrected.h"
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

// 比较 GPU 解析修正与 CPU 解析修正:深度误差(对二者均有覆盖的像素)统计中位数 / 90 分位。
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
        errs.push_back(std::fabs(g.bottomAt(px, py) - c.bottomAt(px, py)));
        errs.push_back(std::fabs(g.topAt(px, py) - c.topAt(px, py)));
    }
    if (errs.empty()) {
        return s;
    }
    std::sort(errs.begin(), errs.end());
    s.maxDepthErr = errs.back();
    s.medianDepthErr = errs[errs.size() / 2];
    const std::size_t p90Idx = std::min(errs.size() - 1, errs.size() * 9 / 10);
    s.p90DepthErr = errs[p90Idx];
    return s;
}

} // namespace

int main() {
    using namespace camx::sim;

    const GeometryTolerance tol;
    AnalyticSweepDepthSampler cpu(tol);

    SweepGpuCorrectedSampler gpu;
    if (!gpu.available()) {
        std::printf("SKIP: GPU 不可用(%s)\n", gpu.error().c_str());
        return 0;
    }

    // ================= 提交元数据填充(设计 §7) =================
    {
        const ToolProfile profile = makeFlatEndProfile(10.0, 20.0);
        const ToolMesh tool = revolveProfile(profile, 32, 8);
        const std::vector<ToolPose> poses{makeToolPose({0, 0, 0}, {0, 0, 1})};
        const Aabb swept = computeSweptAabb(tool.bounds, poses, 0.0);
        const DexelGrid grid = makeZGrid(-5.0, 11, 1.0, -5.0, 11, 1.0);

        const SweepDepthResult g = gpu.sample(DexelAxis::Z, grid, swept, profile, tool, poses,
                                              SweepSubmitInfo{42, 7});
        CHECK(g.motionSegmentId == 42);
        CHECK(g.triDexelBaseVersion == 7);
        // 默认参数保持元数据为零。
        const SweepDepthResult d = gpu.sample(DexelAxis::Z, grid, swept, profile, tool, poses);
        CHECK(d.motionSegmentId == 0);
        CHECK(d.triDexelBaseVersion == 0);

        // 异步 submit/complete 与同步 sample 结果一致。
        SweepAsync async = gpu.submit(DexelAxis::Z, grid, swept, profile, tool, poses,
                                      SweepSubmitInfo{42, 7});
        CHECK(async.pboSlot >= 0);
        CHECK(gpu.complete(async, ~0ull, 7));
        CHECK(async.result.rays.size() == g.rays.size());
        for (std::size_t i = 0;
             i < std::min(async.result.rays.size(), g.rays.size()); ++i) {
            CHECK(async.result.rays[i].size() == g.rays[i].size());
            for (std::size_t k = 0;
                 k < std::min(async.result.rays[i].size(), g.rays[i].size()); ++k) {
                CHECK(async.result.rays[i][k].begin == g.rays[i][k].begin);
                CHECK(async.result.rays[i][k].end == g.rays[i][k].end);
            }
        }

        // 过期版本必须丢弃。
        SweepAsync stale = gpu.submit(DexelAxis::Z, grid, swept, profile, tool, poses,
                                      SweepSubmitInfo{43, 7});
        CHECK(stale.pboSlot >= 0);
        CHECK(!gpu.complete(stale, ~0ull, 8));
        bool allEmpty = true;
        for (const auto& ivs : stale.result.rays) {
            if (!ivs.empty()) allEmpty = false;
        }
        CHECK(allEmpty);
    }

    // ================= 平底刀单刀位(平面,应近精确) =================
    {
        const ToolProfile profile = makeFlatEndProfile(10.0, 20.0);
        const ToolMesh tool = revolveProfile(profile, 32, 8);
        const std::vector<ToolPose> poses{makeToolPose({0, 0, 0}, {0, 0, 1})};
        const Aabb swept = computeSweptAabb(tool.bounds, poses, 0.0);
        const DexelGrid grid = makeZGrid(-5.0, 11, 1.0, -5.0, 11, 1.0);

        const SweepDepthResult c =
            cpu.sample(DexelAxis::Z, grid, swept, profile, tool, poses);
        const SweepDepthResult g =
            gpu.sample(DexelAxis::Z, grid, swept, profile, tool, poses);

        const CompareStat s = compare(g, c);
        std::printf("[flat] max=%.3g med=%.3g p90=%.3g coverMismatch=%d bothCovered=%d\n",
                    s.maxDepthErr, s.medianDepthErr, s.p90DepthErr, s.coverMismatch,
                    s.bothCovered);
        CHECK(s.bothCovered > 0);
        CHECK(s.maxDepthErr < 1e-3);
        CHECK(s.coverMismatch * 10 < s.bothCovered);
    }

    // ================= 球头刀单刀位(球面解析,float vs double) =================
    {
        const ToolProfile profile = makeBallEndProfile(10.0, 20.0);
        const ToolMesh tool = revolveProfile(profile, 64, 64);
        const std::vector<ToolPose> poses{makeToolPose({0, 0, 0}, {0, 0, 1})};
        const Aabb swept = computeSweptAabb(tool.bounds, poses, 0.0);
        const DexelGrid grid = makeZGrid(-5.0, 11, 1.0, -5.0, 11, 1.0);

        const SweepDepthResult c =
            cpu.sample(DexelAxis::Z, grid, swept, profile, tool, poses);
        const SweepDepthResult g =
            gpu.sample(DexelAxis::Z, grid, swept, profile, tool, poses);

        const CompareStat s = compare(g, c);
        std::printf("[ball] max=%.3g med=%.3g p90=%.3g coverMismatch=%d bothCovered=%d\n",
                    s.maxDepthErr, s.medianDepthErr, s.p90DepthErr, s.coverMismatch,
                    s.bothCovered);
        CHECK(s.bothCovered > 0);
        // 内部像素应近精确(仅 float 舍入);轮廓边界像素可有约一个圆弧步长的差异。
        CHECK(s.medianDepthErr < 1e-4);
        CHECK(s.p90DepthErr < 1e-3);
        CHECK(s.maxDepthErr < 0.15);
        CHECK(s.coverMismatch * 10 < s.bothCovered);
    }

    // ================= 圆角刀单刀位(环面 Newton,float vs double) =================
    {
        const ToolProfile profile = makeCornerRadiusProfile(10.0, 2.5, 20.0);
        const ToolMesh tool = revolveProfile(profile, 64, 64);
        const std::vector<ToolPose> poses{makeToolPose({0, 0, 0}, {0, 0, 1})};
        const Aabb swept = computeSweptAabb(tool.bounds, poses, 0.0);
        const DexelGrid grid = makeZGrid(-5.0, 11, 1.0, -5.0, 11, 1.0);

        const SweepDepthResult c =
            cpu.sample(DexelAxis::Z, grid, swept, profile, tool, poses);
        const SweepDepthResult g =
            gpu.sample(DexelAxis::Z, grid, swept, profile, tool, poses);

        const CompareStat s = compare(g, c);
        std::printf("[corner] max=%.3g med=%.3g p90=%.3g coverMismatch=%d bothCovered=%d\n",
                    s.maxDepthErr, s.medianDepthErr, s.p90DepthErr, s.coverMismatch,
                    s.bothCovered);
        CHECK(s.bothCovered > 0);
        CHECK(s.medianDepthErr < 1e-4);
        CHECK(s.p90DepthErr < 1e-3);
        CHECK(s.maxDepthErr < 0.15);
        CHECK(s.coverMismatch * 10 < s.bothCovered);
    }

    return camx::test::reportAndExit();
}
