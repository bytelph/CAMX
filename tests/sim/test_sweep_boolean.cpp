// P3 单元测试:刀具扫掠体 SDF + CSG 布尔差(离散切除)。
// 验收:直线扫掠体 SDF 符号/距离正确;平底刀钻通孔后孔内为空、孔外材料完好。
// 运行:cmake --build build --target test_sim_sweep 后执行,或 ctest -R sim.sweep_boolean。

#include "Sim/instruction.h"
#include "Sim/sdf_grid.h"
#include "Sim/sim_types.h"
#include "Sim/sweep.h"
#include "Sim/tool_profile.h"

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

namespace camx {
namespace sim {

// 轴对齐立方体网格(与 test_octree_sdf 相同)
TriMesh makeCube(const Vec3& mn, const Vec3& mx) {
    TriMesh m;
    for (int i = 0; i < 8; ++i) {
        m.vertices.push_back({(i & 1) ? mx.x : mn.x, (i & 2) ? mx.y : mn.y,
                              (i & 4) ? mx.z : mn.z});
    }
    auto face = [&](int a, int b, int c, int d) {
        m.triangles.push_back({uint32_t(a), uint32_t(b), uint32_t(c)});
        m.triangles.push_back({uint32_t(a), uint32_t(c), uint32_t(d)});
    };
    face(0, 1, 3, 2);  // z=0
    face(4, 6, 7, 5);  // z=1
    face(0, 4, 5, 1);  // y=0
    face(2, 3, 7, 6);  // y=1
    face(0, 2, 6, 4);  // x=0
    face(1, 5, 7, 3);  // x=1
    return m;
}

} // namespace sim
} // namespace camx

int main() {
    using namespace camx::sim;

    // 1) 直线扫掠体 SDF:平底刀 D=4(R=2),L=10,刀轴 +Z,沿 +X 从 0 扫到 10
    {
        const Tool t = makeTool(4.0, 0.0, 0.0, 10.0, 10.0);
        const Posture from{{0, 0, 0}, {0, 0, 1}};
        const Posture to{{10, 0, 0}, {0, 0, 1}};
        CHECK_NEAR(sweptToolSdf(t, from, to, 0.5, {5, 0, 5}), -2.0, 1e-9);  // 中段内部
        CHECK_NEAR(sweptToolSdf(t, from, to, 0.5, {5, 3, 5}), 1.0, 1e-9);   // 侧壁外
        CHECK_NEAR(sweptToolSdf(t, from, to, 0.5, {5, 0, -1}), 1.0, 1e-9);  // 刀尖下方
        CHECK_NEAR(sweptToolSdf(t, from, to, 0.5, {5, 0, 11}), 1.0, 1e-9);  // 刀顶上方
    }

    // 2) 布尔差:平底刀钻通孔(立方体 [0,10]³,分辨率 40,cell=0.25)
    {
        const TriMesh cube = makeCube({0, 0, 0}, {10, 10, 10});
        SdfGrid grid;
        grid.initialize(cube, 40);
        const Tool t = makeTool(4.0, 0.0, 0.0, 10.0, 10.0);
        const Posture from{{5, 5, 12}, {0, 0, 1}};
        const Posture to{{5, 5, 0}, {0, 0, 1}};
        grid.subtractSweptTool(t, from, to, 0.5);

        CHECK_NEAR(grid.sampleSdf({5, 5, 5}), 2.0, 1e-9);        // 孔中心(空)
        CHECK_NEAR(grid.sampleSdf({5, 6.5, 5}), 0.5, 1e-9);      // 孔内 r=1.5(空)
        CHECK_NEAR(grid.sampleSdf({5, 7.5, 5}), -0.5, 1e-9);     // 孔外 r=2.5(材料)
        CHECK_NEAR(grid.sampleSdf({0.25, 0.25, 0.25}), -0.25, 1e-9);  // 远处完好
    }

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
