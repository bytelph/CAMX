// 扫掠深度误差报告(Phase 3 交付项「修正前后误差报告」/ 审计 #3)。
//
// 对 5 种标准刀具 × 单位姿,以 CPU 解析修正采样为参考,统计三组深度误差:
//   discrete        : CPU 离散网格采样
//   gpuUncorrected  : GPU 光栅化深度(未修正,GPU 可用时)
//   gpuCorrected    : GPU 回转母线解析修正(GPU 可用时)
// 输出 mean/max/P95/P99 与无效采样比例(markdown 表,供人工归档)。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Sweep/analytic_sweep_depth_sampler.h"
#include "Sim/Sweep/sweep_depth_sampler.h"
#include "Sim/Sweep/sweep_gpu.h"
#include "Sim/Sweep/sweep_gpu_corrected.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"
#include "test_runner.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <string>
#include <vector>

namespace {

using namespace camx::sim;

struct ErrorStats {
    std::size_t matched = 0;
    std::size_t coverageMismatch = 0;
    double mean = 0.0, max = 0.0, p95 = 0.0, p99 = 0.0;
    double invalidFraction = 0.0;
};

ErrorStats computeError(const SweepDepthResult& ref, const SweepDepthResult& got) {
    ErrorStats s;
    std::vector<double> errs;
    std::size_t unionCovered = 0;
    for (int py = 0; py < ref.height; ++py) {
        for (int px = 0; px < ref.width; ++px) {
            const bool rc = ref.hasCoverage(px, py);
            const bool gc = got.hasCoverage(px, py);
            if (rc || gc) ++unionCovered;
            if (rc != gc) {
                ++s.coverageMismatch;
                continue;
            }
            if (!rc) continue;
            const DexelIntervals& r = ref.intervalsAt(px, py);
            const DexelIntervals& g = got.intervalsAt(px, py);
            if (r.size() != 1 || g.size() != 1) continue;
            errs.push_back(std::fabs(r[0].begin - g[0].begin));
            errs.push_back(std::fabs(r[0].end - g[0].end));
        }
    }
    s.matched = errs.size();
    if (!errs.empty()) {
        double sum = 0.0;
        for (double e : errs) {
            sum += e;
            s.max = std::max(s.max, e);
        }
        s.mean = sum / static_cast<double>(errs.size());
        std::sort(errs.begin(), errs.end());
        const std::size_t n = errs.size();
        s.p95 = errs[static_cast<std::size_t>(0.95 * static_cast<double>(n - 1))];
        s.p99 = errs[static_cast<std::size_t>(0.99 * static_cast<double>(n - 1))];
    }
    s.invalidFraction = unionCovered > 0
                            ? static_cast<double>(s.coverageMismatch) /
                                  static_cast<double>(unionCovered)
                            : 0.0;
    return s;
}

void printRow(const std::string& tool, const std::string& kind, const ErrorStats& s) {
    std::printf("| %-12s | %-14s | %7zu | %.3e | %.3e | %.3e | %.3e | %.3f |\n",
                tool.c_str(), kind.c_str(), s.matched, s.mean, s.max, s.p95, s.p99,
                s.invalidFraction);
}

void runTool(const char* name, const ToolProfile& profile, const GeometryTolerance& tol,
             const DexelGrid& grid, SweepGpuSampler& gpu,
             SweepGpuCorrectedSampler& corrected, bool gpuOk, bool correctedOk) {
    const ToolMesh tool = revolveProfile(profile, 64, 16);
    const std::vector<ToolPose> poses{makeToolPose({0, 0, 0}, {0, 0, 1})};
    const Aabb swept = tool.bounds;

    const SweepDepthResult ref =
        AnalyticSweepDepthSampler(tol).sample(DexelAxis::Z, grid, swept, profile, tool, poses);
    const SweepDepthResult discrete =
        SweepDepthSampler(tol).sample(DexelAxis::Z, grid, swept, tool, poses);

    const ErrorStats sd = computeError(ref, discrete);
    printRow(name, "discrete", sd);
    CHECK(sd.matched > 0);
    CHECK(sd.mean <= 0.05);

    if (gpuOk) {
        const SweepDepthResult g =
            gpu.sample(DexelAxis::Z, grid, swept, tool, poses, {});
        const ErrorStats sg = computeError(ref, g);
        printRow(name, "gpuUncorrected", sg);

        if (correctedOk) {
            const SweepDepthResult gc = corrected.sample(
                DexelAxis::Z, grid, swept, profile, tool, poses, {});
            const ErrorStats sgc = computeError(ref, gc);
            printRow(name, "gpuCorrected", sgc);
            // 解析修正应不劣于离散光栅化(容差内)。
            CHECK(sgc.matched > 0);
            CHECK(sgc.mean <= sg.mean + 1e-6);
        }
    } else {
        printRow(name, "gpuUncorrected", ErrorStats{});
        printRow(name, "gpuCorrected", ErrorStats{});
    }
}

} // namespace

int main() {
    using namespace camx::sim;

    const GeometryTolerance tol;
    DexelGrid grid;
    grid.configure(41, 41, -5.0, -5.0, 0.25, 0.25);

    SweepGpuSampler gpu(tol);
    SweepGpuCorrectedSampler corrected(tol);
    const bool gpuOk = gpu.available();
    const bool correctedOk = corrected.available();
    std::printf("GPU: %s, corrected: %s\n\n", gpuOk ? "yes" : "no",
                correctedOk ? "yes" : "no");
    std::printf("| tool         | kind           | matched | mean      | max       | p95       | p99       | invalid |\n");
    std::printf("|--------------|----------------|---------|-----------|-----------|-----------|-----------|---------|\n");

    runTool("flat", makeFlatEndProfile(10.0, 20.0), tol, grid, gpu, corrected, gpuOk,
            correctedOk);
    runTool("ball", makeBallEndProfile(10.0, 20.0), tol, grid, gpu, corrected, gpuOk,
            correctedOk);
    runTool("corner", makeCornerRadiusProfile(10.0, 2.0, 20.0), tol, grid, gpu, corrected,
            gpuOk, correctedOk);
    runTool("taper", makeTaperProfile(2.0, 10.0, 10.0, 20.0), tol, grid, gpu, corrected,
            gpuOk, correctedOk);
    runTool("taperCorner", makeTaperCornerProfile(4.0, 2.0, 10.0, 10.0, 20.0), tol, grid,
            gpu, corrected, gpuOk, correctedOk);

    return camx::test::reportAndExit();
}
