// M5.1 GPU 路线单元测试:TriDexel 五轴扫掠体 OpenGL 表面建模采样(论文 4.2.1)。
// 验收:GPU 实例化渲染 + 深度测试采样(sampleSweptDepthGpu / SweepGpuBackend::sampleSweptDepth)
//       与 CPU 参考 sampleSweptDepthCpu 在 float 容差内一致(同为面片深度,未矫正)。
// 无 GPU / 驱动不支持 4.3 核心上下文时 graceful skip(不判失败,CPU 路径仍是生产路径)。
// 运行:cmake --build build --target test_sim_sweep_gpu,或 ctest -R sim.sweep_gpu。

#include "Sim/gpu/sweep_gpu.h"
#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"
#include "Sim/tri_dexel.h"
#include "Sim/tri_dexel_sweep.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace {

int g_failures = 0;
int g_checks = 0;

void check(bool cond, const char* file, int line, const char* expr) {
    ++g_checks;
    if (!cond) {
        ++g_failures;
        std::printf("FAIL %s:%d: %s\n", file, line, expr);
    }
}

void checkNear(double a, double b, double tol, const char* file, int line,
               const char* ea, const char* eb) {
    ++g_checks;
    if (std::fabs(a - b) > tol) {
        ++g_failures;
        std::printf("FAIL %s:%d: |%s-%s| = |%.6f-%.6f| > %.1e\n", file, line, ea, eb, a, b, tol);
    }
}

camx::sim::TriMesh makeCube(const camx::sim::Vec3& mn, const camx::sim::Vec3& mx) {
    using namespace camx::sim;
    TriMesh m;
    for (int i = 0; i < 8; ++i)
        m.vertices.push_back({(i & 1) ? mx.x : mn.x, (i & 2) ? mx.y : mn.y,
                              (i & 4) ? mx.z : mn.z});
    auto face = [&](int a, int b, int c, int d) {
        m.triangles.push_back({uint32_t(a), uint32_t(b), uint32_t(c)});
        m.triangles.push_back({uint32_t(a), uint32_t(c), uint32_t(d)});
    };
    face(0, 1, 3, 2); face(4, 6, 7, 5); face(0, 4, 5, 1);
    face(2, 3, 7, 6); face(0, 2, 6, 4); face(1, 5, 7, 3);
    return m;
}

} // namespace

#define CHECK(c) check((c), __FILE__, __LINE__, #c)
#define CHECK_NEAR(a, b, tol) checkNear((a), (b), (tol), __FILE__, __LINE__, #a, #b)

int main() {
    using namespace camx::sim;
    using namespace camx::sim::gpu;

    // 平底圆柱垂直下插(与 test_tri_dexel_sweep 用例 8 相同)。
    const TriMesh cube = makeCube({0, 0, 0}, {10, 10, 10});
    TriDexelModel model;
    model.init(cube, 20);  // ul=0.5

    const Tool tool = makeTool(4.0, 0.0, 0.0, 10.0, 10.0);  // r=2, z 0..10
    const Posture last{{5, 5, 10}, {0, 0, 1}};   // 刀尖 z=10
    const Posture target{{5, 5, 5}, {0, 0, 1}};  // 下插到 z=5

    SweepGpuBackend gpu;
    std::printf("GPU sweep backend available: %s\n", gpu.available() ? "YES" : "NO");
    if (!gpu.available()) {
        std::printf("  (no GL 4.3 context / shader compile failed -> skip, CPU reference remains production path)\n");
        std::printf("0 checks, 0 failures (SKIPPED)\n");
        return 0;
    }

    const SweptDepth cpu = sampleSweptDepthCpu(tool, last, target, model, Dir::Z, 2.0);
    const SweptDepth gd = gpu.sampleSweptDepth(tool, last, target, model, Dir::Z, 2.0);

    CHECK(cpu.w() > 0 && cpu.h() > 0);
    CHECK(gd.w() == cpu.w() && gd.h() == cpu.h());

    // 1) 覆盖统计对比(非空格数 / hbot 最小 / htop 最大)。
    auto stats = [](const SweptDepth& sd, std::size_t& n, double& hbMin, double& htMax) {
        n = 0; hbMin = 1e30; htMax = -1e30;
        for (int b = 0; b < sd.h(); ++b)
            for (int a = 0; a < sd.w(); ++a) {
                if (sd.empty(a, b)) continue;
                ++n;
                const auto [hb, ht] = sd.at(a, b);
                hbMin = std::min(hbMin, hb);
                htMax = std::max(htMax, ht);
            }
    };
    std::size_t nCpu = 0, nGpu = 0;
    double hbCpu = 0, htCpu = 0, hbGpu = 0, htGpu = 0;
    stats(cpu, nCpu, hbCpu, htCpu);
    stats(gd, nGpu, hbGpu, htGpu);

    CHECK(nCpu > 0 && nGpu > 0);
    // 覆盖面积基本一致。圆盘周界为 24 边形,顶点恰落在格点上时,GPU 光栅化
    // (top-left 规则)与 CPU 精确射线-三角求交在边界格上的归属可能不同——
    // 该差异与下方 border-mismatch 是同一现象(这里允许 ±4 格)。
    CHECK(std::abs(long(nCpu) - long(nGpu)) <= 4);
    CHECK_NEAR(hbCpu, hbGpu, 0.05);   // 底 = 目标刀尖 z=5
    CHECK_NEAR(htCpu, htGpu, 0.05);   // 顶 = 起始刀尖 + 刀长 = 20
    std::printf("  coverage: cpu=%zu gpu=%zu | hbot cpu=%.3f gpu=%.3f | htop cpu=%.3f gpu=%.3f\n",
                nCpu, nGpu, hbCpu, hbGpu, htCpu, htGpu);

    // 2) 逐格对比(两者皆非空的格子):取最大绝对误差。
    double maxHb = 0.0, maxHt = 0.0;
    std::size_t compared = 0, mismatch = 0;
    for (int b = 0; b < cpu.h(); ++b)
        for (int a = 0; a < cpu.w(); ++a) {
            const bool eCpu = cpu.empty(a, b);
            const bool eGpu = gd.empty(a, b);
            if (eCpu && eGpu) continue;
            if (eCpu != eGpu) { ++mismatch; continue; }  // 边界覆盖差异,单独计数
            ++compared;
            const auto [hb1, ht1] = cpu.at(a, b);
            const auto [hb2, ht2] = gd.at(a, b);
            maxHb = std::max(maxHb, std::fabs(hb1 - hb2));
            maxHt = std::max(maxHt, std::fabs(ht1 - ht2));
        }
    CHECK(compared > 0);
    CHECK_NEAR(maxHb, 0.0, 0.05);   // 逐格 hbot 一致(float 容差)
    CHECK_NEAR(maxHt, 0.0, 0.05);   // 逐格 htop 一致
    // 边界覆盖差异应极少(圆盘周界 24 边形离散,允许少量格)。
    CHECK(mismatch <= 8);
    std::printf("  cell-wise: compared=%zu max|dHb|=%.5f max|dHt|=%.5f border-mismatch=%zu\n",
                compared, maxHb, maxHt, mismatch);

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
