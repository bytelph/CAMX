// P7 单元测试:窄带裁剪(bbox 早退)精确性 + 并行的确定性。
// 验收:钻孔后,离孔远的网格点与未切削毛坯逐位一致(裁剪未误伤);
//       孔内被正确切除;孔壁邻近点被正确改写(裁剪未漏切);
//       同一场景两次运行结果逐位一致(并行确定性)。
// 运行:cmake --build build --target test_sim_culling 后执行,或 ctest -R sim.culling。

#include "Sim/sdf_grid.h"
#include "Sim/sim_types.h"
#include "Sim/sweep.h"
#include "Sim/tool_profile.h"

#include <cmath>
#include <cstdint>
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

    const TriMesh cube = makeCube({0, 0, 0}, {10, 10, 10});
    const int res = 24;                                  // 25³ 网格点,cell=10/24
    const Tool tool = makeTool(4.0, 0.0, 0.0, 10.0, 10.0);  // 半径 2
    const Posture from{{5, 5, 12}, {0, 0, 1}};
    const Posture to{{5, 5, 0}, {0, 0, 1}};

    SdfGrid plain;
    plain.initialize(cube, res);

    SdfGrid cut;
    cut.initialize(cube, res);
    cut.subtractSweptTool(tool, from, to, 0.5);

    // 1) 远离孔的角区网格点应逐位一致(裁剪早退未误伤)。
    //    角区 i,j,k ∈ [1,3] 世界坐标 ∈ [0.42,1.25],到孔轴(5,5)远、埋深浅,必被裁剪跳过。
    int exact = 0, checked = 0;
    for (int i = 1; i <= 3; ++i)
        for (int j = 1; j <= 3; ++j)
            for (int k = 1; k <= 3; ++k) {
                ++checked;
                if (plain.value(i, j, k) == cut.value(i, j, k)) ++exact;
            }
    CHECK(checked == 27);
    CHECK(exact == 27);
    std::printf("  corner far points: %d/%d bit-identical\n", exact, checked);

    // 2) 孔中心被正确切除(空),且原为材料
    const int c = res / 2;  // 世界坐标 (5,5,5)
    CHECK(plain.value(c, c, c) < 0.0);
    CHECK(cut.value(c, c, c) > 0.0);

    // 3) 孔壁邻近点(世界 (5,2.5,5),半径 2.5 处)应被改写:刀具表面成为新的最近表面
    //    (原埋深 -2.5 → 现 -0.5),裁剪未漏切。索引 (12,6,12)。
    const int wi = 12, wj = 6, wk = 12;
    CHECK(plain.value(wi, wj, wk) < cut.value(wi, wj, wk));  // SDF 变大(更靠近表面)
    CHECK(cut.value(wi, wj, wk) < 0.0);                      // 仍为材料
    CHECK_NEAR(cut.value(wi, wj, wk), -0.5, 0.15);
    std::printf("  hole wall: plain %.4f -> cut %.4f\n", plain.value(wi, wj, wk),
                cut.value(wi, wj, wk));

    // 4) 确定性:同一场景再跑一遍,全网格 SDF 逐位一致(并行/单线程结果相同)
    SdfGrid cut2;
    cut2.initialize(cube, res);
    cut2.subtractSweptTool(tool, from, to, 0.5);
    int same = 0;
    for (int i = 0; i <= res; ++i)
        for (int j = 0; j <= res; ++j)
            for (int k = 0; k <= res; ++k)
                if (cut.value(i, j, k) == cut2.value(i, j, k)) ++same;
    const std::size_t total =
        std::size_t(res + 1) * std::size_t(res + 1) * std::size_t(res + 1);
    CHECK(same == int(total));
    std::printf("  determinism: %d/%zu bit-identical\n", same, total);

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
