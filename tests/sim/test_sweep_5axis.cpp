// 单元测试:五轴刀轴 SLERP 插值与角度感知的扫掠采样(D1)。
// 验收:
//   1) slerpDirection 端点 / 中点 / 反平行退化正确;
//   2) 纯 90° 刀轴旋转(刀尖不动)时,扫掠体在 45° 平分线上的点判为内部
//      (旧实现只按刀尖位移采样,漏采该点、判为外部);
//   3) 扫掠包围盒包含旋转过程中的刀具包络(纯旋转时不退化为只含首末位姿)。
// 运行:cmake --build build --target test_sim_sweep5 后执行,或 ctest -R sim.sweep5。

#include "Sim/sim_types.h"
#include "Sim/sweep.h"
#include "Sim/tool_profile.h"

#include <cmath>
#include <cstdio>

namespace {

constexpr double kSqrt2 = 1.4142135623730950488;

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
               const char* exprA, const char* exprB) {
    ++g_checks;
    if (std::fabs(a - b) > tol) {
        ++g_failures;
        std::printf("FAIL %s:%d: |%s - %s| = |%.6f - %.6f| > %.1e\n", file,
                    line, exprA, exprB, a, b, tol);
    }
}

} // namespace

#define CHECK(c) check((c), __FILE__, __LINE__, #c)
#define CHECK_NEAR(a, b, tol) \
    checkNear((a), (b), (tol), __FILE__, __LINE__, #a, #b)

int main() {
    using namespace camx::sim;

    const Vec3 x{1, 0, 0};
    const Vec3 y{0, 1, 0};
    const Vec3 z{0, 0, 1};

    // 1) SLERP 数学性质
    {
        // 端点
        const Vec3 a = slerpDirection(x, y, 0.0);
        CHECK_NEAR(a.x, 1.0, 1e-12);
        CHECK_NEAR(a.y, 0.0, 1e-12);
        const Vec3 b = slerpDirection(x, y, 1.0);
        CHECK_NEAR(b.x, 0.0, 1e-12);
        CHECK_NEAR(b.y, 1.0, 1e-12);

        // 90° 中点:x→y 在 t=0.5 应到 45° 平分线 (1,1,0)/√2,且保持单位长度
        const Vec3 m = slerpDirection(x, y, 0.5);
        CHECK_NEAR(m.x, 1.0 / kSqrt2, 1e-12);
        CHECK_NEAR(m.y, 1.0 / kSqrt2, 1e-12);
        CHECK_NEAR(m.z, 0.0, 1e-12);
        CHECK_NEAR(m.length(), 1.0, 1e-12);

        // 反平行退化:+z → -z 在 t=0.5 应得到与 z 正交的单位向量
        const Vec3 ap = slerpDirection(z, z * -1.0, 0.5);
        CHECK_NEAR(ap.length(), 1.0, 1e-12);
        CHECK_NEAR(ap.dot(z), 0.0, 1e-12);
    }

    // 2) 纯 90° 刀轴旋转扫掠:45° 平分线上的点应为内部(材料被切到)
    {
        const Tool tool = makeTool(2.0, 0.0, 0.0, 10.0, 10.0);  // 平底刀 φ2,刃长/总长 10
        const Posture from{{0, 0, 0}, z};                       // 刀尖原点,刀轴 +Z
        const Posture to{{0, 0, 0}, x};                         // 刀尖不动,刀轴转到 +X

        // 45° 平分线上、离刀尖 5mm 的点,径向偏移 0.5(在 R=1 内)→ 扫掠体内部。
        const Vec3 d45 = (x + z).normalized();
        const Vec3 side{0, 1, 0};  // 垂直于 d45 的水平方向
        const Vec3 p = d45 * 5.0 + side * 0.5;

        const double sdf = sweptToolSdf(tool, from, to, 0.5, p);
        std::printf("  pure-rotation swept sdf @45deg = %.6f\n", sdf);
        CHECK(sdf < 0.0);  // 该点在扫掠体内(旧实现漏采、判为外部)
    }

    // 3) 扫掠包围盒包含旋转过程中的刀具包络(纯旋转时不应退化为只含首末位姿)
    {
        const Tool tool = makeTool(2.0, 0.0, 0.0, 10.0, 10.0);
        const Posture from{{0, 0, 0}, z};
        const Posture to{{0, 0, 0}, x};
        const Aabb bb = sweptToolBounds(tool, from, to, 0.5);
        // 45° 位姿的刀顶(沿 (x+z)/√2 走 10mm)应在包围盒内。
        const Vec3 d45 = (x + z).normalized();
        const Vec3 top = d45 * 10.0;
        CHECK(bb.contains(top));
    }

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
