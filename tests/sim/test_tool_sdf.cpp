// P2 单元测试:五参数刀具回转母线 + 刀具有向距离场。
// 验收:平底/球头/圆角刀的 SDF 符号与距离正确(内负外正)。
// 运行:cmake --build build --target test_sim_tool 后执行,或 ctest -R sim.tool_sdf。

#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"
#include "Sim/tool_sdf.h"

#include <cmath>
#include <cstdio>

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

    // 1) 平底铣刀:D=2(R=1),R=0,A=0,FL=L=10
    {
        const Tool t = makeTool(2.0, 0.0, 0.0, 10.0, 10.0);
        CHECK(!t.profile.empty());
        CHECK_NEAR(toolSdf(t, {0.5, 0.0, 5.0}), -0.5, 1e-12);  // 内部,距侧壁 0.5
        CHECK_NEAR(toolSdf(t, {1.5, 0.0, 5.0}), 0.5, 1e-12);   // 侧壁外
        CHECK_NEAR(toolSdf(t, {0.0, 0.0, -1.0}), 1.0, 1e-12);  // 刀尖下方
        CHECK_NEAR(toolSdf(t, {0.0, 0.0, 11.0}), 1.0, 1e-12);  // 刀顶上方
        // 回转降维正确性:离轴点 (0.3,0.4) 的 ρ=0.5,与轴上 (0.5,0) 等价
        CHECK_NEAR(toolSdf(t, {0.3, 0.4, 5.0}), -0.5, 1e-12);
    }

    // 2) 球头铣刀:D=2,R=1(2R=D),A=0,FL=L=10
    {
        const Tool t = makeTool(2.0, 1.0, 0.0, 10.0, 10.0);
        CHECK_NEAR(toolSdf(t, {0.0, 0.0, 1.0}), -1.0, 1e-9);  // 球心,距球面 1
        CHECK_NEAR(toolSdf(t, {0.0, 0.0, 0.0}), 0.0, 1e-9);   // 刀尖(表面)
        CHECK_NEAR(toolSdf(t, {2.0, 0.0, 1.0}), 1.0, 1e-9);   // 赤道外
    }

    // 3) 圆角铣刀:D=4(R_tool=2),R=1,A=0,FL=L=10
    {
        const Tool t = makeTool(4.0, 1.0, 0.0, 10.0, 10.0);
        CHECK_NEAR(toolSdf(t, {0.5, 0.0, 0.5}), -0.5, 1e-9);  // 底部平刃上方
        CHECK_NEAR(toolSdf(t, {1.0, 0.0, 1.0}), -1.0, 1e-9);  // 圆角圆心,距表面 1
        CHECK_NEAR(toolSdf(t, {3.0, 0.0, 5.0}), 1.0, 1e-9);   // 侧壁外
    }

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
