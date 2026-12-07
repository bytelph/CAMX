// X/Y/Z 三方向扫掠采样端到端测试(审计 #10)。
//
// 同一把平底刀、同一单位姿,分别沿 Z / X / Y 采样,验证轴置换、ROI 定位与深度约定;
// GPU 可用时与 CPU 参考逐像素对照。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Sweep/dexel_projection.h"
#include "Sim/Sweep/sweep_depth_sampler.h"
#include "Sim/Sweep/sweep_gpu.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"
#include "test_runner.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace {

using namespace camx::sim;

// 世界坐标 u / v → 结果像素索引(结果 ROI 起点不一定为 0)。
int pixelU(const SweepDepthResult& r, double u) {
    return static_cast<int>(std::lround((u - r.uMin) / r.du)) - r.u0;
}
int pixelV(const SweepDepthResult& r, double v) {
    return static_cast<int>(std::lround((v - r.vMin) / r.dv)) - r.v0;
}

// 单区间断言。
void expectSingleInterval(const SweepDepthResult& r, int px, int py, double begin,
                          double end) {
    const DexelIntervals& ivs = r.intervalsAt(px, py);
    CHECK(ivs.size() == 1);
    if (ivs.size() == 1) {
        CHECK_NEAR(ivs[0].begin, begin, 1e-6);
        CHECK_NEAR(ivs[0].end, end, 1e-6);
    }
}

// GPU 与 CPU 逐像素对照(仅双方都覆盖的像素比较深度;覆盖差异允许少量边界像素)。
void compareGpuCpu(const char* tag, const SweepDepthResult& cpu,
                   const SweepDepthResult& gpu) {
    CHECK(cpu.width == gpu.width && cpu.height == gpu.height);
    std::size_t both = 0, mismatch = 0;
    double maxErr = 0.0;
    for (int py = 0; py < cpu.height; ++py) {
        for (int px = 0; px < cpu.width; ++px) {
            const bool c = cpu.hasCoverage(px, py);
            const bool g = gpu.hasCoverage(px, py);
            if (!c && !g) continue;
            if (c != g) {
                ++mismatch;
                continue;
            }
            ++both;
            const DexelIntervals& ci = cpu.intervalsAt(px, py);
            const DexelIntervals& gi = gpu.intervalsAt(px, py);
            if (ci.size() != 1 || gi.size() != 1) continue;
            maxErr = std::max(maxErr, std::fabs(ci[0].begin - gi[0].begin));
            maxErr = std::max(maxErr, std::fabs(ci[0].end - gi[0].end));
        }
    }
    std::printf("[%s] both=%zu mismatch=%zu maxErr=%.3g\n", tag, both, mismatch, maxErr);
    CHECK(both > 0);
    // 未修正 GPU 用离散网格光栅化:圆柱侧面在 X/Y 向的弦误差约 R*(1-cos(pi/48))≈0.011。
    CHECK(maxErr <= 0.02);
    CHECK(mismatch <= 16);
}

} // namespace

int main() {
    using namespace camx::sim;

    const GeometryTolerance tol;
    const ToolProfile profile = makeFlatEndProfile(10.0, 20.0);
    const ToolMesh tool = revolveProfile(profile, 48, 1);
    const std::vector<ToolPose> poses{makeToolPose({0, 0, 0}, {0, 0, 1})};
    const Aabb swept = tool.bounds;

    SweepDepthSampler cpu(tol);
    SweepGpuSampler gpu(tol);

    // ---- Z-Dexel:u=X, v=Y, 深度 Z;射线 (0,0) → [0,20] ----
    {
        DexelGrid g;
        g.configure(11, 11, -5.0, -5.0, 1.0, 1.0);
        const SweepDepthResult r = cpu.sample(DexelAxis::Z, g, swept, tool, poses);
        const int px = pixelU(r, 0.0);
        const int py = pixelV(r, 0.0);
        expectSingleInterval(r, px, py, 0.0, 20.0);
        if (gpu.available()) {
            const SweepDepthResult gr =
                gpu.sample(DexelAxis::Z, g, swept, tool, poses, {});
            compareGpuCpu("Z", r, gr);
        }
    }

    // ---- X-Dexel:u=Y, v=Z, 深度 X;射线 (y=0,z=5) → [-5,5] ----
    {
        DexelGrid g;
        g.configure(11, 21, -5.0, 0.0, 1.0, 1.0);
        const SweepDepthResult r = cpu.sample(DexelAxis::X, g, swept, tool, poses);
        const int px = pixelU(r, 0.0); // u=Y
        const int py = pixelV(r, 5.0); // v=Z
        expectSingleInterval(r, px, py, -5.0, 5.0);
        if (gpu.available()) {
            const SweepDepthResult gr =
                gpu.sample(DexelAxis::X, g, swept, tool, poses, {});
            compareGpuCpu("X", r, gr);
        }
    }

    // ---- Y-Dexel:u=X, v=Z, 深度 Y;射线 (x=0,z=5) → [-5,5] ----
    {
        DexelGrid g;
        g.configure(11, 21, -5.0, 0.0, 1.0, 1.0);
        const SweepDepthResult r = cpu.sample(DexelAxis::Y, g, swept, tool, poses);
        const int px = pixelU(r, 0.0); // u=X
        const int py = pixelV(r, 5.0); // v=Z
        expectSingleInterval(r, px, py, -5.0, 5.0);
        if (gpu.available()) {
            const SweepDepthResult gr =
                gpu.sample(DexelAxis::Y, g, swept, tool, poses, {});
            compareGpuCpu("Y", r, gr);
        }
    }

    return camx::test::reportAndExit();
}
