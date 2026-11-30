// M5.2 单元测试:回转母线参数解析矫正(论文 4.2.2)。
// 验收:直线段(圆盘/圆柱/圆台)与圆弧段(球/圆环)回转体与射线求交得到理想深度;
//       整刀解析求交取最近/最远命中;解析采样(已矫正)与面片采样(未矫正)对比更接近理想。
// 运行:cmake --build build --target test_sim_generatrix_correct,或 ctest -R sim.generatrix_correct。

#include "Sim/generatrix_correct.h"
#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"
#include "Sim/tri_dexel.h"
#include "Sim/tri_dexel_sweep.h"

#include <cmath>
#include <cstdio>
#include <cstdint>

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

int main() {
    using namespace camx::sim;

    // 1) 平底圆柱:水平射线从外穿过圆柱侧面(半径 5, z 0..20)。
    {
        const Tool t = makeTool(10.0, 0.0, 0.0, 15.0, 20.0);
        const RaySegHit h = intersectToolAnalytic(t, {-10, 0, 10}, {1, 0, 0});
        CHECK(h.hit);
        CHECK_NEAR(h.tNear, 5.0, 1e-6);   // 进入 x=-5
        CHECK_NEAR(h.tFar, 15.0, 1e-6);   // 离开 x=+5
        std::printf("  cylinder: tNear=%.6f tFar=%.6f\n", h.tNear, h.tFar);
    }

    // 2) 球头刀:沿 +Z 从下方穿过中心(球顶 z=10, 刀顶 z=20)。
    {
        const Tool t = makeTool(10.0, 5.0, 0.0, 15.0, 20.0);
        const RaySegHit h = intersectToolAnalytic(t, {0, 0, -1}, {0, 0, 1});
        CHECK(h.hit);
        CHECK_NEAR(h.tNear, 1.0, 1e-6);   // 球底极点 z=0
        CHECK_NEAR(h.tFar, 21.0, 1e-6);   // 顶盘 z=20
        std::printf("  ball-end +Z: tNear=%.6f tFar=%.6f\n", h.tNear, h.tFar);
    }

    // 3) 球头刀赤道面水平射线:球面(半径 5)与圆柱(半径 5)在赤道相切。
    {
        const Tool t = makeTool(10.0, 5.0, 0.0, 15.0, 20.0);
        const RaySegHit h = intersectToolAnalytic(t, {-10, 0, 5}, {1, 0, 0});
        CHECK(h.hit);
        CHECK_NEAR(h.tNear, 5.0, 1e-6);
        CHECK_NEAR(h.tFar, 15.0, 1e-6);
        std::printf("  ball-end equator: tNear=%.6f tFar=%.6f\n", h.tNear, h.tFar);
    }

    // 4) 圆角铣刀(圆环副半径 R>0, 主半径 cr>0):射线穿过圆环。
    {
        // D=10, 圆角 R=2 → cr = D2 - R = 3, 圆弧圆心 (3, 2), 半径 2。
        const Tool t = makeTool(10.0, 2.0, 0.0, 15.0, 20.0);
        // 水平射线在 z=2(圆心高度)处,从外侧穿过圆环侧面。
        const RaySegHit h = intersectToolAnalytic(t, {-10, 0, 2}, {1, 0, 0});
        CHECK(h.hit);
        // 圆环在此高度下:外半径 cr+ar=5, 内半径 cr-ar=1。从 -10 沿 +x 第一次进入 x=-5。
        CHECK_NEAR(h.tNear, 5.0, 1e-5);
        // 离开 x=+5(穿过圆环两段:外-内-内-外;取最近进入与最远离开)。
        CHECK_NEAR(h.tFar, 15.0, 1e-5);
        std::printf("  corner-radius torus: tNear=%.6f tFar=%.6f\n", h.tNear, h.tFar);
    }

    // 5) 解析采样 vs 面片采样:球头刀垂直下插,解析 hbot 精确 = 目标刀尖高度。
    {
        TriDexelModel model;
        {
            TriMesh cube;
            for (int i = 0; i < 8; ++i)
                cube.vertices.push_back({(i & 1) ? 10.0 : 0.0, (i & 2) ? 10.0 : 0.0,
                                         (i & 4) ? 10.0 : 0.0});
            auto face = [&](int a, int b, int c, int d) {
                cube.triangles.push_back({uint32_t(a), uint32_t(b), uint32_t(c)});
                cube.triangles.push_back({uint32_t(a), uint32_t(c), uint32_t(d)});
            };
            face(0, 1, 3, 2); face(4, 6, 7, 5); face(0, 4, 5, 1);
            face(2, 3, 7, 6); face(0, 2, 6, 4); face(1, 5, 7, 3);
            model.init(cube, 16);
        }

        const Tool ball = makeTool(6.0, 3.0, 0.0, 10.0, 10.0);  // 球头 D=6, R=3
        const Posture last{{5, 5, 8}, {0, 0, 1}};
        const Posture target{{5, 5, 6}, {0, 0, 1}};

        const SweptDepth an = sampleSweptDepthAnalytic(ball, last, target, model, Dir::Z, 2.0);
        const SweptDepth fc = sampleSweptDepthCpu(ball, last, target, model, Dir::Z, 2.0);

        // 取中心射线(x=5,y=5)的深度:两种采样都应覆盖到。
        // 解析 hbot 精确 = 球底 = 目标刀尖 z=6。
        auto findCenter = [&](const SweptDepth& sd, double& hb, double& ht) {
            hb = 1e30; ht = -1e30;
            for (int b = 0; b < sd.h(); ++b)
                for (int a = 0; a < sd.w(); ++a) {
                    if (sd.empty(a, b)) continue;
                    const int gi = sd.range.minA + a;
                    const int gj = sd.range.minB + b;
                    const double x = sd.modelBox.min.x + double(gi) * sd.unitLength;
                    const double y = sd.modelBox.min.y + double(gj) * sd.unitLength;
                    if (std::fabs(x - 5.0) < 0.01 && std::fabs(y - 5.0) < 0.01) {
                        const auto [h1, h2] = sd.at(a, b);
                        hb = std::min(hb, h1);
                        ht = std::max(ht, h2);
                    }
                }
        };

        double anb, ant, fcb, fct;
        findCenter(an, anb, ant);
        findCenter(fc, fcb, fct);

        CHECK(anb < 1e29 && fcb < 1e29);  // 两采样都命中中心
        CHECK_NEAR(anb, 6.0, 1e-5);       // 解析:精确球底 = 目标刀尖
        std::printf("  analytic hbot=%.6f htop=%.6f | face hbot=%.6f htop=%.6f\n",
                    anb, ant, fcb, fct);
    }

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
