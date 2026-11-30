// 单元测试:旋转轴位姿换算 + 五轴圆弧刀轴同步变化(D2)。
// 验收:
//   1) rotaryToDirection(A,B,C) 约定(先绕 X=A,再绕 Y=B,最后绕 Z=C)正确:
//      B=+90° → +X;A=+90° → -Y;C 不改变 +Z(绕自身轴)。
//   2) tessellateArc 五轴圆弧:刀尖沿圆弧、刀轴从 startDir 到 endDir SLERP,
//      中点 (t=0.5) 位置与刀轴均为解析值。
//   3) 三轴圆弧(startDir==endDir)刀轴恒定(回归)。
// 运行:ctest -R sim.rotary_arc。

#include "Sim/rotary.h"
#include "Sim/sim_types.h"
#include "Sim/simulation.h"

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

bool nearVec3(const camx::sim::Vec3& a, const camx::sim::Vec3& b, double tol) {
    return std::fabs(a.x - b.x) <= tol && std::fabs(a.y - b.y) <= tol &&
           std::fabs(a.z - b.z) <= tol;
}

} // namespace

#define CHECK(c) check((c), __FILE__, __LINE__, #c)
#define CHECK_VEC(a, b, tol) \
    check(nearVec3((a), (b), (tol)), __FILE__, __LINE__, #a " ≈ " #b)

int main() {
    using namespace camx::sim;

    const Vec3 x{1, 0, 0};
    const Vec3 y{0, 1, 0};
    const Vec3 z{0, 0, 1};
    const double h = 3.14159265358979323846 / 2.0;  // 90°

    // 1) rotaryToDirection(A,B,C) → 刀轴方向
    {
        CHECK_VEC(rotaryToDirection(0, 0, 0), z, 1e-12);
        CHECK_VEC(rotaryToDirection(0, h, 0), x, 1e-12);   // B=+90° → +X
        CHECK_VEC(rotaryToDirection(h, 0, 0), y * -1.0, 1e-12);  // A=+90° → -Y
        CHECK_VEC(rotaryToDirection(0, 0, h), z, 1e-12);   // C=+90° 不改变 +Z
        CHECK_VEC(rotaryToDirection(0, h, h), y, 1e-12);   // B=90°→+X,再 C=90°→+Y
    }

    // 2) 五轴圆弧:刀尖沿 +X→+Y 的 90° 圆弧,刀轴 +Z→+X SLERP
    {
        const Vec3 center{0, 0, 0};
        const Vec3 startPos{10, 0, 0};
        const Vec3 endPos{0, 10, 0};
        const int seg = 4;

        const std::vector<Posture> arc =
            tessellateArc(center, 10.0, startPos, endPos, z, x, false, seg);

        CHECK(arc.size() == std::size_t(seg + 1));
        CHECK_VEC(arc.front().position, startPos, 1e-9);
        CHECK_VEC(arc.front().direction, z, 1e-9);
        CHECK_VEC(arc.back().position, endPos, 1e-9);
        CHECK_VEC(arc.back().direction, x, 1e-9);

        // 中点 t=0.5:位置 (10/√2, 10/√2, 0),刀轴 (1/√2, 0, 1/√2)
        const Posture mid = arc[2];
        const Vec3 midPos{10.0 / kSqrt2, 10.0 / kSqrt2, 0.0};
        const Vec3 midDir{1.0 / kSqrt2, 0.0, 1.0 / kSqrt2};
        CHECK_VEC(mid.position, midPos, 1e-6);
        CHECK_VEC(mid.direction, midDir, 1e-9);
    }

    // 3) 三轴圆弧(startDir==endDir):刀轴恒定(回归)
    {
        const std::vector<Posture> arc =
            tessellateArc(Vec3{0, 0, 0}, 10.0, Vec3{10, 0, 0}, Vec3{0, 10, 0},
                          z, z, false, 4);
        for (const Posture& p : arc)
            CHECK_VEC(p.direction, z, 1e-12);
    }

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
