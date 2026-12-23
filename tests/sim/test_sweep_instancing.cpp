// Instanced Rendering + 位姿 GPU 缓冲(Phase 6 / 审计 #2、#8)。
//
// 验证:
//   - 模板顶点字节数与位姿数无关(不再逐位姿复制顶点);
//   - instanceCount == 位姿数,drawCalls <= 2;
//   - 结果与 CPU 参考一致(instancing 未改变采样语义);
//   - corrected 采样器同样走 instanced 路径。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Sweep/sweep_depth_sampler.h"
#include "Sim/Sweep/sweep_gpu.h"
#include "Sim/Sweep/sweep_gpu_corrected.h"
#include "Sim/Sweep/swept_aabb.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"
#include "test_runner.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace {

using namespace camx::sim;

std::vector<ToolPose> makeLinePoses(int count) {
    std::vector<ToolPose> poses;
    for (int i = 0; i < count; ++i) {
        poses.push_back(makeToolPose({static_cast<double>(i), 0.0, 0.0}, {0, 0, 1}));
    }
    return poses;
}

void compareCoverage(const SweepDepthResult& cpu, const SweepDepthResult& gpu) {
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
    CHECK(both > 0);
    CHECK(maxErr <= 0.02);
    CHECK(mismatch <= 24);
}

} // namespace

int main() {
    using namespace camx::sim;

    const GeometryTolerance tol;
    const ToolProfile profile = makeFlatEndProfile(6.0, 10.0);
    const ToolMesh tool = revolveProfile(profile, 48, 1);
    const std::vector<ToolPose> poses = makeLinePoses(8);
    const int poseCount = static_cast<int>(poses.size());

    DexelGrid grid;
    grid.configure(24, 24, -5.0, -5.0, 1.0, 1.0);

    const Aabb swept = computeSweptAabb(tool.bounds, poses, 0.0);

    // ---- 未修正采样器 ----
    SweepGpuSampler gpu(tol);
    if (!gpu.available()) {
        std::printf("GPU unavailable: %s\n", gpu.error().c_str());
        return camx::test::reportAndExit();
    }

    const SweepDepthResult cpuRes =
        SweepDepthSampler(tol).sample(DexelAxis::Z, grid, swept, tool, poses);
    const SweepDepthResult gpuRes =
        gpu.sample(DexelAxis::Z, grid, swept, tool, poses, {});
    const SweepGpuStats st = gpu.stats();
    std::printf("instancing: ssbo=%d templateBytes=%zu instances=%zu drawCalls=%zu\n",
                st.ssboPath ? 1 : 0, st.templateVertexBytes, st.instanceCount, st.drawCalls);

    CHECK(st.instanced);
    CHECK(st.instanceCount == static_cast<std::size_t>(poseCount));
    CHECK(st.drawCalls <= 2);
    CHECK(st.templateVertexBytes > 0);
    // 模板顶点 = 刀具顶点数 × 3 float(与 8 个位姿无关)。
    CHECK(st.templateVertexBytes == tool.mesh.vertices.size() * 3 * sizeof(float));
    CHECK(st.templateVertexBytes <
          tool.mesh.vertices.size() * 3 * sizeof(float) * poseCount);
    compareCoverage(cpuRes, gpuRes);

    // ---- 修正采样器 ----
    SweepGpuCorrectedSampler corrected(tol);
    if (corrected.available()) {
        const SweepDepthResult cres = corrected.sample(
            DexelAxis::Z, grid, swept, profile, tool, poses, {});
        const SweepGpuStats cst = corrected.stats();
        CHECK(cst.instanced);
        CHECK(cst.instanceCount == static_cast<std::size_t>(poseCount));
        CHECK(cst.drawCalls <= 2);
        CHECK(cst.templateVertexBytes > 0);
        // 修正路径逐三角形展开:9 个 float/int 混合 = 16 B/顶点,与位姿数无关。
        CHECK(cst.templateVertexBytes ==
              tool.mesh.triangles.size() * 3 * sizeof(float) * 4);
        CHECK(!cres.rays.empty());
    }

    return camx::test::reportAndExit();
}
