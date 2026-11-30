// M5.1 单元测试:TriDexel GPU 路线的 CPU 端几何/数据准备(论文 4.2.1)。
// 验收:离散次数 N(式 4-2)、位姿集(式 4-1)、模型矩阵(式 4-3)、扫掠体包围盒、
//       屏幕空间变换(式 4-5)、帧缓冲池(图 4-7/4-8)与 CPU 参考采样语义正确。
// 运行:cmake --build build --target test_sim_tri_dexel_sweep,或 ctest -R sim.tri_dexel_sweep。

#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"
#include "Sim/tri_dexel.h"
#include "Sim/tri_dexel_sweep.h"

#include <cmath>
#include <cstdio>
#include <cstdint>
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

} // namespace

#define CHECK(c) check((c), __FILE__, __LINE__, #c)
#define CHECK_NEAR(a, b, tol) checkNear((a), (b), (tol), __FILE__, __LINE__, #a, #b)

namespace camx {
namespace sim {

TriMesh makeCube(const Vec3& mn, const Vec3& mx) {
    TriMesh m;
    for (int i = 0; i < 8; ++i)
        m.vertices.push_back({(i & 1) ? mx.x : mn.x, (i & 2) ? mx.y : mn.y,
                              (i & 4) ? mx.z : mn.z});
    auto face = [&](int a, int b, int c, int d) {
        m.triangles.push_back({uint32_t(a), uint32_t(b), uint32_t(c)});
        m.triangles.push_back({uint32_t(a), uint32_t(c), uint32_t(d)});
    };
    face(0, 1, 3, 2);
    face(4, 6, 7, 5);
    face(0, 4, 5, 1);
    face(2, 3, 7, 6);
    face(0, 2, 6, 4);
    face(1, 5, 7, 3);
    return m;
}

} // namespace sim
} // namespace camx

int main() {
    using namespace camx::sim;

    // 1) 离散次数(式 4-2)
    {
        CHECK(discretizeCount(10.0, 1.0, 2.0) == 20);
        CHECK(discretizeCount(10.0, 1.0, 2.5) == 25);
        CHECK(discretizeCount(0.4, 1.0, 2.0) == 1);  // 至少 1
        std::printf("  discretizeCount: ok\n");
    }

    // 2) 位姿集(式 4-1)
    {
        const Posture last{{0, 0, 0}, {0, 0, 1}};
        const Posture target{{4, 0, 0}, {1, 0, 0}};
        const auto ps = discretizePostures(last, target, 4);
        CHECK(ps.size() == 5);
        CHECK((ps[0].position - last.position).length() < 1e-12);
        CHECK((ps[4].position - target.position).length() < 1e-12);
        CHECK_NEAR(ps[2].position.x, 2.0, 1e-12);  // 中点
        CHECK(ps[2].direction.length() > 0.99);    // 归一化
        std::printf("  discretizePostures: ok\n");
    }

    // 3) 模型矩阵(式 4-3)与逆矩阵
    {
        const Posture p{{1, 2, 3}, {1, 0, 0}};
        const Mat4 m = makeModelMatrix(p);
        // +Z 刀轴映射到 direction
        const Vec3 zAxis = transformDirection(m, {0, 0, 1});
        CHECK_NEAR(zAxis.x, 1.0, 1e-6);
        CHECK_NEAR(zAxis.y, 0.0, 1e-6);
        CHECK_NEAR(zAxis.z, 0.0, 1e-6);
        // 原点映射到 position
        const Vec3 pos = transformPoint(m, {0, 0, 0});
        CHECK_NEAR(pos.x, 1.0, 1e-6);
        CHECK_NEAR(pos.y, 2.0, 1e-6);
        CHECK_NEAR(pos.z, 3.0, 1e-6);
        // 逆矩阵还原
        const Mat4 inv = invertModelMatrix(m);
        const Vec3 r = transformPoint(inv, pos);
        CHECK_NEAR(r.x, 0.0, 1e-5);
        CHECK_NEAR(r.y, 0.0, 1e-5);
        CHECK_NEAR(r.z, 0.0, 1e-5);
        std::printf("  model-matrix: ok\n");
    }

    // 4) 刀具局部包围盒
    {
        const Tool t = makeTool(10.0, 0.0, 0.0, 15.0, 20.0);  // 平底圆柱 r=5, z 0..20
        const Aabb b = toolLocalBounds(t);
        CHECK_NEAR(b.min.x, -5.0, 1e-12);
        CHECK_NEAR(b.max.x, 5.0, 1e-12);
        CHECK_NEAR(b.min.z, 0.0, 1e-12);
        CHECK_NEAR(b.max.z, 20.0, 1e-12);
        std::printf("  toolLocalBounds: ok\n");
    }

    // 5) 网格范围(式 4-4)
    {
        const Aabb swept{{0, 0, 0}, {10, 10, 10}};
        const Aabb model{{0, 0, 0}, {20, 20, 20}};
        const SweptRange r = sweepGridRange(swept, model, 1.0, 21, /*axisA*/ 0, /*axisB*/ 1);
        CHECK(r.minA == 0 && r.minB == 0);
        CHECK(r.w == 11 && r.h == 11);
        std::printf("  sweepGridRange: ok\n");
    }

    // 6) 屏幕空间变换(式 4-5)
    {
        const Aabb swept{{0, 0, 0}, {10, 10, 10}};
        const Aabb model{{0, 0, 0}, {20, 20, 20}};
        const SweptRange r = sweepGridRange(swept, model, 1.0, 21, 0, 1);
        const Vec3 vMin = screenTransform({0, 0, 0}, swept, model, r, 2, 0, 1, 1.0);
        const Vec3 vMax = screenTransform({10, 10, 10}, swept, model, r, 2, 0, 1, 1.0);
        CHECK_NEAR(vMin.x, -1.0, 1e-12);
        CHECK_NEAR(vMin.y, -1.0, 1e-12);
        CHECK_NEAR(vMax.x, 1.0, 1e-12);
        CHECK_NEAR(vMax.y, 1.0, 1e-12);
        CHECK_NEAR(vMin.z, -1.0, 1e-12);
        CHECK_NEAR(vMax.z, 1.0, 1e-12);
        std::printf("  screenTransform: ok\n");
    }

    // 7) 帧缓冲池(图 4-7/4-8):梯度分级 + 延迟初始化 + 复用
    {
        FboPool pool(100);
        const auto* a = pool.acquire(150, 150);
        CHECK(a->p == 200 && a->q == 200);
        CHECK(pool.size() == 1);
        pool.release(a);
        const auto* b = pool.acquire(150, 150);
        CHECK(b == a);                 // 同尺寸复用
        CHECK(pool.size() == 1);
        const auto* c = pool.acquire(250, 150);
        CHECK(c->p == 300 && c->q == 200);
        CHECK(pool.size() == 2);       // 新尺寸
        std::printf("  fbo-pool: ok\n");
    }

    // 8) CPU 参考采样(未矫正面片深度):平底圆柱垂直下插。
    {
        const TriMesh cube = makeCube({0, 0, 0}, {10, 10, 10});
        TriDexelModel model;
        model.init(cube, 20);  // ul=0.5

        const Tool tool = makeTool(4.0, 0.0, 0.0, 10.0, 10.0);  // r=2, z 0..10
        const Posture last{{5, 5, 10}, {0, 0, 1}};   // 刀尖 z=10
        const Posture target{{5, 5, 5}, {0, 0, 1}};  // 下插到 z=5

        const SweptDepth sd = sampleSweptDepthCpu(tool, last, target, model, Dir::Z, 2.0);

        CHECK(sd.w() > 0 && sd.h() > 0);
        std::size_t nonEmpty = 0;
        double hbotMin = 1e30, htopMax = -1e30;
        for (int b = 0; b < sd.h(); ++b)
            for (int a = 0; a < sd.w(); ++a) {
                if (sd.empty(a, b)) continue;
                ++nonEmpty;
                const auto [hb, ht] = sd.at(a, b);
                hbotMin = std::min(hbotMin, hb);
                htopMax = std::max(htopMax, ht);
            }
        CHECK(nonEmpty > 0);
        CHECK_NEAR(hbotMin, 5.0, 0.05);   // 扫掠体底 = 目标刀尖 z=5
        CHECK_NEAR(htopMax, 20.0, 0.05);  // 扫掠体顶 = 起始刀尖 + 刀长 = 10 + 10
        // 圆盘覆盖面积 ≈ π·2² / 0.5² ≈ 50
        CHECK(nonEmpty >= 40 && nonEmpty <= 65);
        std::printf("  sampleSweptDepthCpu: %zu cells, hbot=%.3f htop=%.3f\n",
                    nonEmpty, hbotMin, htopMax);
    }

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
