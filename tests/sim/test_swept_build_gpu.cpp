// GPU 扫掠体建场后端验证(论文 §4.3.1.2 图 4-28,P5)。
// 1) 后端正确性:批量世界点的 GPU sweptToolSdf(粗扫描 + 黄金分割)与 CPU sweep.cpp 的
//    sweptToolSdf 对比——符号一致 + 量值在 float 容差内(GPU float vs CPU double)。
//    覆盖 LERP 直孔与 SLERP 斜置(五轴)两种位姿插值。
// 2) 集成:CAMX_HAS_OPENVDB 下 VdbSweptVolume::build(复用 SweptBuildBackend) 与传 nullptr(CPU 窄带)
//    在同一批采样点三线性插值结果一致(窄带结构相同,仅 float/double ~1e-6 差异)。
// 无 GPU / 不支持 4.3 计算着色器 → graceful skip(CPU sweptToolSdf 仍是生产路径)。

#include "Sim/gpu/swept_build.h"
#include "Sim/sweep.h"
#include "Sim/tool_profile.h"

#ifdef CAMX_HAS_OPENVDB
#include "Sim/vdb_sweep.h"
#endif

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace {

using namespace camx::sim;
using namespace camx::sim::gpu;

int g_failures = 0;
int g_checks = 0;

void check(bool cond, const char* file, int line, const char* expr) {
    ++g_checks;
    if (!cond) {
        ++g_failures;
        std::printf("FAIL %s:%d: %s\n", file, line, expr);
    }
}

} // namespace

#define CHECK(c) check((c), __FILE__, __LINE__, #c)

namespace {

// 批量对比 GPU vs CPU sweptToolSdf:符号(远离表面的点)一致 + 量值 float 容差。
void compareBatch(const Tool& tool, const Posture& from, const Posture& to,
                  double stepSize, bool slerp, const std::vector<Vec3>& pts,
                  const char* label, SweptBuildBackend& backend) {
    std::vector<float> gpu;
    const bool ok = backend.computeSweptSdf(tool, from, to, stepSize, slerp, pts, gpu);
    if (!ok) {
        std::printf("  %-22s GPU compute failed\n", label);
        CHECK(false);
        return;
    }
    double maxDiff = 0.0;
    int signFail = 0;
    for (std::size_t i = 0; i < pts.size(); ++i) {
        const double cpu = sweptToolSdf(tool, from, to, stepSize, pts[i], slerp);
        const double g = double(gpu[i]);
        maxDiff = std::max(maxDiff, std::fabs(g - cpu));
        if (std::fabs(cpu) > 1e-3 && ((g < 0.0) != (cpu < 0.0))) ++signFail;
    }
    std::printf("  %-22s n=%zu max|gpu-cpu|=%.3g signFail=%d\n", label, pts.size(),
                maxDiff, signFail);
    CHECK(maxDiff < 2e-3);
    CHECK(signFail == 0);
}

} // namespace

int main() {
    using namespace camx::sim;
    using namespace camx::sim::gpu;

    SweptBuildBackend backend;
    std::printf("GPU swept-build backend available: %s\n", backend.available() ? "YES" : "NO");
    if (!backend.available()) {
        std::printf("  (no GL context / no compute shader support -> skip, CPU sweptToolSdf remains production path)\n");
        std::printf("0 checks, 0 failures (SKIPPED)\n");
        return 0;
    }

    const Tool drill = makeTool(4.0, 0.0, 0.0, 10.0, 10.0);  // Φ4 平底刀

    // 采样点:钻孔区域规则格点 + 内部/远场探针。
    auto makeGrid = [&](double x0, double x1, double y0, double y1, double z0, double z1,
                        int n) {
        std::vector<Vec3> out;
        for (int i = 0; i <= n; ++i)
            for (int j = 0; j <= n; ++j)
                for (int k = 0; k <= n; ++k) {
                    const double t = n > 0 ? double(i) / double(n) : 0.0;
                    const double u = n > 0 ? double(j) / double(n) : 0.0;
                    const double v = n > 0 ? double(k) / double(n) : 0.0;
                    out.push_back({x0 + (x1 - x0) * t, y0 + (y1 - y0) * u,
                                   z0 + (z1 - z0) * v});
                }
        return out;
    };

    // 1) LERP 直孔:刀尖 (5,5,15)→(5,5,0),刀轴 +Z。
    {
        const Posture from{{5, 5, 15}, {0, 0, 1}};
        const Posture to{{5, 5, 0}, {0, 0, 1}};
        const auto pts = makeGrid(2.0, 8.0, 2.0, 8.0, 0.0, 15.0, 6);
        compareBatch(drill, from, to, 0.5, /*slerp=*/false, pts, "LERP drill", backend);
    }

    // 2) SLERP 斜置(五轴):刀轴 +Z → 斜向,位置 (0,0,12)→(10,0,10)。
    {
        const Vec3 dir0{0, 0, 1};
        const Vec3 dir1 = Vec3{1, 0, 1}.normalized();
        const Posture from{{0, 0, 12}, dir0};
        const Posture to{{10, 0, 10}, dir1};
        const auto pts = makeGrid(-2.0, 12.0, -3.0, 3.0, 0.0, 14.0, 6);
        compareBatch(drill, from, to, 0.5, /*slerp=*/true, pts, "SLERP tilted", backend);
    }

#ifdef CAMX_HAS_OPENVDB
    // 3) 集成:VdbSweptVolume::build GPU vs CPU 窄带,同一批采样点三线性插值一致。
    {
        const Aabb stock{{0, 0, 0}, {20, 20, 20}};
        const Posture from{{5, 5, 15}, {0, 0, 1}};
        const Posture to{{5, 5, 0}, {0, 0, 1}};

        VdbSweptVolume cpuVol, gpuVol;
        cpuVol.build(drill, from, to, stock, 5, 0.5, 3.0, false, nullptr, /*gpuBuild=*/nullptr);
        gpuVol.build(drill, from, to, stock, 5, 0.5, 3.0, false, nullptr, /*gpuBuild=*/&backend);

        CHECK(!cpuVol.empty());
        CHECK(!gpuVol.empty());

        double maxDiff = 0.0;
        int signFail = 0;
        const auto pts = makeGrid(2.0, 8.0, 2.0, 8.0, 0.0, 15.0, 8);
        for (const Vec3& p : pts) {
            const double c = cpuVol.sampleSdf(p);
            const double g = gpuVol.sampleSdf(p);
            maxDiff = std::max(maxDiff, std::fabs(g - c));
            if (std::fabs(c) > 1e-3 && ((g < 0.0) != (c < 0.0))) ++signFail;
        }
        std::printf("  VDB build gpu-vs-cpu    n=%zu max|gpu-cpu|=%.3g signFail=%d\n",
                    pts.size(), maxDiff, signFail);
        CHECK(maxDiff < 2e-3);
        CHECK(signFail == 0);
    }
#endif

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
