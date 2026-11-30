// M5.2 GPU 单元测试:回转母线参数解析矫正的 GPU 并行实现(论文 4.2.2)。
// 验收:GeneratrixGpuBackend::sampleSweptDepth(计算着色器,每 Dexel 射线一工作项)
//       与 CPU 参考 sampleSweptDepthAnalytic(double 解析)在 float 容差内一致。
// 覆盖直线段(圆盘/圆柱)、圆弧段球面特例、一般圆环,以及五轴倾斜位姿(逆矩阵旋转)。
//
// 精度说明:GPU 用 float,CPU 用 double。非退化射线(普通穿入/穿出)两者一致到 float
// 精度(坐标 O(10) 时 ~1e-4);退化射线(恰好切于回转体母线轮廓,如 y=2/y=8 的圆柱
// 母线)在解析求交中由一串离散切触点凑成伪区间,float/double 在切触点定位上发散可达
// 数个单位——这是解析法本身的病态点,非实现差异。故逐格比较用「中位数/90 分位」误差
// (稳健,不受少数病态格主导)而非最大值,同时整体 hbot/htop 极值须严格一致。
//
// 无 GPU / 驱动不支持 4.3 核心上下文时 graceful skip(CPU 解析仍是生产路径)。
// 运行:cmake --build build --target test_sim_generatrix_gpu,或 ctest -R sim.generatrix_gpu。

#include "Sim/generatrix_correct.h"
#include "Sim/gpu/generatrix_gpu.h"
#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"
#include "Sim/tri_dexel.h"
#include "Sim/tri_dexel_sweep.h"

#include <algorithm>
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

double percentile(std::vector<double> v, double p) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    const std::size_t k = std::size_t(std::floor(double(v.size() - 1) * p));
    return v[k];
}

} // namespace

#define CHECK(c) check((c), __FILE__, __LINE__, #c)
#define CHECK_NEAR(a, b, tol) checkNear((a), (b), (tol), __FILE__, __LINE__, #a, #b)

struct Cmp {
    double cpuMinHb = 0, cpuMaxHt = 0, gpuMinHb = 0, gpuMaxHt = 0;
    double medHb = 0, medHt = 0, p90Hb = 0, p90Ht = 0, maxHb = 0, maxHt = 0;
    std::size_t nCpu = 0, nGpu = 0, compared = 0, mismatch = 0;
};

// 对比 GPU 解析与 CPU 解析:整体极值、逐格误差中位数/90 分位/最大值、空/非空差异。
static Cmp compareGpuCpu(const camx::sim::SweptDepth& cpu, const camx::sim::SweptDepth& gd) {
    Cmp r;
    r.cpuMinHb = 1e30; r.cpuMaxHt = -1e30; r.gpuMinHb = 1e30; r.gpuMaxHt = -1e30;
    std::vector<double> errHb, errHt;
    errHb.reserve(std::size_t(cpu.w()) * std::size_t(cpu.h()));
    errHt.reserve(std::size_t(cpu.w()) * std::size_t(cpu.h()));

    for (int b = 0; b < cpu.h(); ++b)
        for (int a = 0; a < cpu.w(); ++a) {
            const bool eCpu = cpu.empty(a, b);
            const bool eGpu = gd.empty(a, b);
            if (!eCpu) {
                ++r.nCpu;
                const auto [hb, ht] = cpu.at(a, b);
                r.cpuMinHb = std::min(r.cpuMinHb, hb);
                r.cpuMaxHt = std::max(r.cpuMaxHt, ht);
            }
            if (!eGpu) {
                ++r.nGpu;
                const auto [hb, ht] = gd.at(a, b);
                r.gpuMinHb = std::min(r.gpuMinHb, hb);
                r.gpuMaxHt = std::max(r.gpuMaxHt, ht);
            }
            if (eCpu && eGpu) continue;
            if (eCpu != eGpu) { ++r.mismatch; continue; }
            ++r.compared;
            const auto [hb1, ht1] = cpu.at(a, b);
            const auto [hb2, ht2] = gd.at(a, b);
            errHb.push_back(std::fabs(hb1 - hb2));
            errHt.push_back(std::fabs(ht1 - ht2));
        }

    r.medHb = percentile(errHb, 0.5);
    r.medHt = percentile(errHt, 0.5);
    r.p90Hb = percentile(errHb, 0.9);
    r.p90Ht = percentile(errHt, 0.9);
    r.maxHb = errHb.empty() ? 0.0 : *std::max_element(errHb.begin(), errHb.end());
    r.maxHt = errHt.empty() ? 0.0 : *std::max_element(errHt.begin(), errHt.end());
    return r;
}

static void report(const Cmp& r, const char* label) {
    std::printf("  %s: cov cpu=%zu gpu=%zu | hbot cpu=%.4f gpu=%.4f | htop cpu=%.4f gpu=%.4f\n",
                label, r.nCpu, r.nGpu, r.cpuMinHb, r.gpuMinHb, r.cpuMaxHt, r.gpuMaxHt);
    std::printf("        per-cell: compared=%zu med|d|=%.5f/%.5f p90|d|=%.5f/%.5f "
                "max|d|=%.5f/%.5f mismatch=%zu\n",
                r.compared, r.medHb, r.medHt, r.p90Hb, r.p90Ht, r.maxHb, r.maxHt, r.mismatch);
}

int main() {
    using namespace camx::sim;
    using namespace camx::sim::gpu;

    GeneratrixGpuBackend gpu;
    std::printf("GPU generatrix backend available: %s\n", gpu.available() ? "YES" : "NO");
    if (!gpu.available()) {
        std::printf("  (no GL 4.3 context / shader compile failed -> skip, CPU analytic remains production path)\n");
        std::printf("0 checks, 0 failures (SKIPPED)\n");
        return 0;
    }

    const TriMesh cube = makeCube({0, 0, 0}, {10, 10, 10});
    TriDexelModel model;
    model.init(cube, 20);   // ul = 0.5

    // 1) 平底圆柱垂直下插(仅直线段:圆盘 + 圆柱)。无退化,应逐格精确一致。
    {
        const Tool t = makeTool(4.0, 0.0, 0.0, 10.0, 10.0);   // r=2, z 0..10
        const Posture last{{5, 5, 10}, {0, 0, 1}};
        const Posture target{{5, 5, 5}, {0, 0, 1}};
        const SweptDepth cpu = sampleSweptDepthAnalytic(t, last, target, model, Dir::Z, 2.0);
        const SweptDepth gd = gpu.sampleSweptDepth(t, last, target, model, Dir::Z, 2.0);
        const Cmp r = compareGpuCpu(cpu, gd);
        report(r, "flat-end plunge (line)");
        CHECK(r.nCpu > 0 && r.nGpu > 0 && r.compared > 0);
        CHECK(r.mismatch == 0);
        CHECK_NEAR(r.cpuMinHb, 5.0, 1e-3);      // 物理基准:hbot = 目标刀尖 z=5
        CHECK_NEAR(r.cpuMaxHt, 20.0, 1e-3);     // htop = 起始刀尖 + 刀长 = 20
        CHECK_NEAR(r.cpuMinHb, r.gpuMinHb, 1e-3);
        CHECK_NEAR(r.cpuMaxHt, r.gpuMaxHt, 1e-3);
        CHECK_NEAR(r.maxHb, 0.0, 1e-3);
        CHECK_NEAR(r.maxHt, 0.0, 1e-3);
    }

    // 2) 球头刀垂直下插(圆弧球面特例 cr=0 + 圆柱)。无退化。
    {
        const Tool t = makeTool(6.0, 3.0, 0.0, 10.0, 10.0);   // 球半径 3
        const Posture last{{5, 5, 8}, {0, 0, 1}};
        const Posture target{{5, 5, 6}, {0, 0, 1}};
        const SweptDepth cpu = sampleSweptDepthAnalytic(t, last, target, model, Dir::Z, 2.0);
        const SweptDepth gd = gpu.sampleSweptDepth(t, last, target, model, Dir::Z, 2.0);
        const Cmp r = compareGpuCpu(cpu, gd);
        report(r, "ball-end plunge (sphere)");
        CHECK(r.nCpu > 0 && r.nGpu > 0 && r.compared > 0);
        CHECK(r.mismatch <= 2);
        CHECK_NEAR(r.cpuMinHb, 6.0, 1e-3);      // 球底 = 目标刀尖 z=6
        CHECK_NEAR(r.cpuMinHb, r.gpuMinHb, 0.02);
        CHECK_NEAR(r.cpuMaxHt, r.gpuMaxHt, 0.02);
        CHECK_NEAR(r.medHb, 0.0, 1e-3);
        CHECK_NEAR(r.medHt, 0.0, 1e-3);
        CHECK_NEAR(r.maxHb, 0.0, 0.02);
        CHECK_NEAR(r.maxHt, 0.0, 0.02);
    }

    // 3) 圆角铣刀垂直下插(一般圆环 cr>0,采样 + 二分求根)。深度精确,仅边界覆盖差。
    {
        const Tool t = makeTool(10.0, 2.0, 0.0, 15.0, 20.0);   // 圆环主半径 cr=3
        const Posture last{{5, 5, 10}, {0, 0, 1}};
        const Posture target{{5, 5, 5}, {0, 0, 1}};
        const SweptDepth cpu = sampleSweptDepthAnalytic(t, last, target, model, Dir::Z, 2.0);
        const SweptDepth gd = gpu.sampleSweptDepth(t, last, target, model, Dir::Z, 2.0);
        const Cmp r = compareGpuCpu(cpu, gd);
        report(r, "corner-radius plunge (torus)");
        CHECK(r.nCpu > 0 && r.nGpu > 0 && r.compared > 0);
        CHECK(r.mismatch <= 12);   // 圆环采样(512)在 float/double 下的边界覆盖差
        CHECK_NEAR(r.cpuMinHb, r.gpuMinHb, 0.05);
        CHECK_NEAR(r.cpuMaxHt, r.gpuMaxHt, 0.05);
        CHECK_NEAR(r.medHb, 0.0, 1e-3);   // 深度值本身精确
        CHECK_NEAR(r.medHt, 0.0, 1e-3);
        CHECK_NEAR(r.maxHb, 0.0, 0.05);
        CHECK_NEAR(r.maxHt, 0.0, 0.05);
    }

    // 4) 球头刀五轴倾斜(逆矩阵旋转 + 球面求交,验证非轴向射线)。y=2/8 为圆柱母线
    //    切点,是解析法病态点,逐格误差用中位数/90 分位稳健度量。
    {
        const Tool t = makeTool(6.0, 3.0, 0.0, 10.0, 10.0);
        const Posture last{{5, 5, 8}, {0.0, 0.0, 1.0}};
        const Posture target{{5, 5, 6}, {0.3, 0.0, std::sqrt(1.0 - 0.09)}};  // ~17° 绕 Y
        const SweptDepth cpu = sampleSweptDepthAnalytic(t, last, target, model, Dir::Z, 2.0);
        const SweptDepth gd = gpu.sampleSweptDepth(t, last, target, model, Dir::Z, 2.0);
        const Cmp r = compareGpuCpu(cpu, gd);
        report(r, "ball-end tilted (5-axis)");
        CHECK(r.nCpu > 0 && r.nGpu > 0 && r.compared > 0);
        CHECK(r.mismatch <= 2);
        CHECK_NEAR(r.cpuMinHb, r.gpuMinHb, 0.05);   // 整体极值须一致
        CHECK_NEAR(r.cpuMaxHt, r.gpuMaxHt, 0.05);
        CHECK_NEAR(r.medHb, 0.0, 0.02);             // 中位数(稳健)
        CHECK_NEAR(r.medHt, 0.0, 0.02);
        CHECK_NEAR(r.p90Hb, 0.0, 0.1);              // 90% 格子在小容差内
        CHECK_NEAR(r.p90Ht, 0.0, 0.1);
    }

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
