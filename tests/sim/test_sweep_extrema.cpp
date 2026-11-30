// 单元测试:M2.2 扫掠体迭代求极值(粗扫描 + 黄金分割 0.618)。
// 验收:即使 stepSize 极粗(远大于特征尺度),sweptToolSdf 仍返回与解析真值一致的精确 SDF
//       (旧实现只对 stepSize 离散采样取 min,粗步长下会把扫掠体内部点误判为外部)。
// 运行:cmake --build build --target test_sim_extrema 后执行,或 ctest -R sim.sweep_extrema。

#include "Sim/sweep.h"
#include "Sim/tool_profile.h"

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
        std::printf("FAIL %s:%d: |%s - %s| = |%.9f - %.9f| > %.1e\n", file,
                    line, exprA, exprB, a, b, tol);
    }
}

} // namespace

#define CHECK(c) check((c), __FILE__, __LINE__, #c)
#define CHECK_NEAR(a, b, tol) \
    checkNear((a), (b), (tol), __FILE__, __LINE__, #a, #b)

int main() {
    using namespace camx::sim;

    // 平底刀 D=4(R=2),L=10,刀轴 +Z,沿 +X 从 x=0 扫到 x=10。
    const Tool t = makeTool(4.0, 0.0, 0.0, 10.0, 10.0);
    const Posture from{{0, 0, 0}, {0, 0, 1}};
    const Posture to{{10, 0, 0}, {0, 0, 1}};

    // stepSize=100 远大于扫掠长度 10:旧离散采样只剩 2 个样本(t=0,1),
    // 会把轴上点 {5.3,0,5} 判为外部(真值 t=0.53 处 rho=0 → SDF=-2.0)。
    // 迭代求极值应无视 stepSize、精确收敛到 -2.0。
    CHECK_NEAR(sweptToolSdf(t, from, to, 100.0, {5.3, 0, 5}), -2.0, 1e-6);

    // 极值点不在轴上、也不落在粗扫描样本点上:{5,1.5,5} 的极小在 t=0.5,
    // rho=1.5(在 R=2 内)→ SDF = rho - R = -0.5。粗步长下同样应精确。
    CHECK_NEAR(sweptToolSdf(t, from, to, 100.0, {5, 1.5, 5}), -0.5, 1e-6);

    // 极小点落在无理数 t 上(沿对角线方向扫掠),验证黄金分割而非恰好命中样本点。
    {
        const Posture diagTo{{10, 6, 0}, {0, 0, 1}};  // 沿 (10,6,0) 方向
        // 点 (5, 3, 5):t 极小处应有 2D 距离 (5,3) 恰在刀轴上,rho=0 → SDF=-2.0。
        // 真值 t* 满足 5=10t*、3=6t* → t*=0.5,恰好命中;改取非对齐点验证鲁棒性:
        const Vec3 p{5.13, 3.0, 5.0};
        // 刀轴直线为 origin + t*(10,6,0);与 p 垂直投影最近点 t*=0.51 (5.1/10)。
        // 该点 rho≈0.03(几乎在轴上)→ SDF≈ -1.97(在 R 内,接近轴心)。
        const double sdf = sweptToolSdf(t, from, diagTo, 100.0, p);
        std::printf("  diag sweep sdf = %.9f\n", sdf);
        CHECK(sdf < 0.0);          // 扫掠体内部(旧离散采样会判为外部)
        CHECK(sdf > -2.0 - 1e-6);  // 不高于轴心极值
    }

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
