// Phase 6 单元测试:GPU 扫掠异步提交 + PBO 环形缓冲回读 + 多运动段批处理 + buffer/FBO 复用
// (技术方案 §6.7 / §6.8 / §15 / §16.3)。无 GL 3.3 时跳过。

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

// 覆盖感知比较:跳过覆盖不一致的边界像素(光栅化 top-left 规则 vs CPU Möller 求交的
// 病态边界,与 test_sweep_gpu 一致),仅统计两者都有覆盖像素的深度误差。
struct DepthCompare {
    double maxErr = 0.0;
    int bothCovered = 0;
    int coverMismatch = 0;
};

bool allRaysEmpty(const SweepDepthResult& r) {
    return std::all_of(r.rays.begin(), r.rays.end(),
                       [](const camx::sim::DexelIntervals& iv) { return iv.empty(); });
}

DepthCompare compareDepth(const SweepDepthResult& a, const SweepDepthResult& b) {
    DepthCompare s;
    if (a.width != b.width || a.height != b.height) {
        s.maxErr = 1e30;
        s.coverMismatch = 1 << 30;
        return s;
    }
    const std::size_t n = static_cast<std::size_t>(a.width) * a.height;
    for (std::size_t i = 0; i < n; ++i) {
        const int px = static_cast<int>(i % a.width);
        const int py = static_cast<int>(i / a.width);
        const bool ac = a.hasCoverage(px, py);
        const bool bc = b.hasCoverage(px, py);
        if (ac != bc) {
            ++s.coverMismatch;
            continue;
        }
        if (!ac) {
            continue;
        }
        ++s.bothCovered;
        s.maxErr = std::max(s.maxErr, std::fabs(a.bottomAt(px, py) - b.bottomAt(px, py)));
        s.maxErr = std::max(s.maxErr, std::fabs(a.topAt(px, py) - b.topAt(px, py)));
    }
    return s;
}

} // namespace

int main() {
    using namespace camx::sim;

    const GeometryTolerance tol;
    SweepGpuSampler gpu;
    if (!gpu.available()) {
        std::printf("SKIP: GPU 不可用(%s)\n", gpu.error().c_str());
        return 0;
    }

    const ToolMesh tool = revolveProfile(makeFlatEndProfile(10.0, 20.0), 32, 8);
    const std::vector<ToolPose> poses{makeToolPose({0, 0, 0}, {0, 0, 1})};
    const Aabb swept = computeSweptAabb(tool.bounds, poses, 0.0);
    const DexelGrid grid = makeZGrid(-5.0, 11, 1.0, -5.0, 11, 1.0);
    const SweepDepthResult cpu =
        SweepDepthSampler(tol).sample(DexelAxis::Z, grid, swept, tool, poses);

    // ============ 同步 sample(内部 submit + complete)仍一致 ============
    const SweepDepthResult sync = gpu.sample(DexelAxis::Z, grid, swept, tool, poses);
    CHECK(sync.width == cpu.width && sync.height == cpu.height);
    {
        const DepthCompare c = compareDepth(sync, cpu);
        CHECK(c.bothCovered > 0);
        CHECK(c.coverMismatch * 10 < c.bothCovered);
        CHECK(c.maxErr < 1e-3);
    }

    const SweepGpuStats s0 = gpu.stats();
    CHECK(s0.submitCount == 1);
    CHECK(s0.fboCreateCount == 1); // 首次创建 FBO

    // ============ 异步单段:submit + complete ============
    {
        SweepAsync a = gpu.submit(DexelAxis::Z, grid, swept, tool, poses);
        CHECK(a.pboSlot >= 0);
        CHECK(a.result.width == cpu.width && a.result.height == cpu.height);
        CHECK(gpu.complete(a));
        const DepthCompare c = compareDepth(a.result, cpu);
        CHECK(c.bothCovered > 0);
        CHECK(c.maxErr < 1e-3);
    }

    // ============ 多运动段批处理:先全部 submit,再全部 complete(§15) ============
    {
        const int N = 3;
        std::vector<SweepAsync> batch;
        batch.reserve(N);
        for (int i = 0; i < N; ++i) {
            batch.push_back(gpu.submit(DexelAxis::Z, grid, swept, tool, poses));
        }
        for (int i = 0; i < N; ++i) {
            CHECK(batch[i].pboSlot >= 0);
            CHECK(gpu.complete(batch[i]));
            const DepthCompare c = compareDepth(batch[i].result, cpu);
            CHECK(c.bothCovered > 0);
            CHECK(c.maxErr < 1e-3);
        }
    }

    // ============ GPU buffer / FBO 复用统计(§16.3) ============
    const SweepGpuStats s1 = gpu.stats();
    CHECK(s1.submitCount == 5);      // 1 sync + 1 async + 3 batch
    CHECK(s1.fboCreateCount == 1);   // 同一 ROI 复用 FBO,不重复创建
    CHECK(s1.fboAcquireCount == 5);
    CHECK(s1.fboCurrentBytes > 0);

    // ============ 提交元数据与过期结果丢弃(设计 §7) ============
    {
        const SweepSubmitInfo info{42, 7};

        // 提交时 baseVersion=7;以当前版本 8 完成 → 过期,丢弃读回。
        SweepAsync a = gpu.submit(DexelAxis::Z, grid, swept, tool, poses, info);
        CHECK(a.pboSlot >= 0);
        CHECK(a.result.motionSegmentId == 42);
        CHECK(a.result.triDexelBaseVersion == 7);
        CHECK(!gpu.complete(a, ~0ull, 8));
        CHECK(a.result.rays.size() == static_cast<std::size_t>(a.result.width) * a.result.height);
        CHECK(allRaysEmpty(a.result));
        CHECK(!a.result.warnings.empty());
        CHECK(a.result.warnings.back() == "stale readback discarded");

        // 同一版本完成 → 接受,且与同步 sample() 结果一致。
        SweepAsync b = gpu.submit(DexelAxis::Z, grid, swept, tool, poses, info);
        CHECK(gpu.complete(b, ~0ull, 7));
        CHECK(b.result.motionSegmentId == 42);
        CHECK(b.result.triDexelBaseVersion == 7);
        const SweepDepthResult ref = gpu.sample(DexelAxis::Z, grid, swept, tool, poses, info);
        CHECK(ref.motionSegmentId == 42);
        CHECK(ref.triDexelBaseVersion == 7);
        const DepthCompare c = compareDepth(b.result, ref);
        CHECK(c.bothCovered > 0);
        CHECK(c.coverMismatch == 0);
        CHECK(c.maxErr < 1e-9);
    }

    return camx::test::reportAndExit();
}
