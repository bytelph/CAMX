// 单元测试:M3 静态细分 sweptId 去重(论文 4.3.2.1 算法 4-4 步9-13)。
// 验收:多段切削(同一叶节点受多把扫掠体影响)时,静态细分只用叶子 8 顶点 sweptId 去重
//       后的扫掠体重算 SDF_micro,不回放全部 cuts,但结果与全量回放一致 ——
//       两把重叠钻孔的并集被正确重构(去重不丢扫掠体)。
// 运行:cmake --build build --target test_sim_subdiv_dedup 后执行,或 ctest -R sim.subdiv_dedup。

#include "Sim/octree_stock.h"
#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"

#include <algorithm>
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

// 网格顶点到目标点的最近距离(近似网格几何)。
double minDistTo(const camx::sim::TriMesh& mesh, const camx::sim::Vec3& p) {
    double d = 1e30;
    for (const camx::sim::Vec3& v : mesh.vertices)
        d = std::min(d, (v - p).length());
    return d;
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
    const Tool tool = makeTool(4.0, 0.0, 0.0, 10.0, 10.0);  // 平底刀 φ4(R=2)

    // 两把重叠钻孔:孔 A 中心 (5,5)、孔 B 中心 (5,7),二者沿 +y 相切/重叠(圆心距 2 < 2R=4)。
    // 并集扫掠体跨 y ∈ [3,9]:孔 A 底壁 y=3,孔 B 顶壁 y=9。
    // 重叠区内(如 (5,6,5))的叶节点会同时受两把扫掠体影响,sweptId 去重须同时保留二者。
    const Vec3 z{0, 0, 1};
    OctreeStock oct;
    oct.initialize(cube, 5);
    oct.subtractSweptTool(tool, {{5, 5, 12}, z}, {{5, 5, 0}, z}, 0.5);  // 孔 A
    oct.subtractSweptTool(tool, {{5, 7, 12}, z}, {{5, 7, 0}, z}, 0.5);  // 孔 B

    // 1) 动态 SDF(细分前,布尔已把两把扫掠体都切除;顺带验证布尔与 sweptId 记录)。
    CHECK(oct.sampleSdf({5, 5, 5}) > 0.0);    // 孔 A 中心(空)
    CHECK(oct.sampleSdf({5, 7, 5}) > 0.0);    // 孔 B 中心(空)
    CHECK(oct.sampleSdf({5, 6, 5}) > 0.0);    // 重叠区(空)
    CHECK(oct.sampleSdf({5, 2, 5}) < 0.0);    // 孔 A 下壁外(y=2 < 3,材料)
    CHECK(oct.sampleSdf({5, 9.5, 5}) < 0.0);  // 孔 B 上壁外(y=9.5 > 9,材料)

    // 2) 静态细分后重构:并集孔洞的顶壁(y=9)与底壁(y=3)都必须出现。
    //    若 sweptId 去重丢失孔 B(仅回放孔 A),则顶壁会停在 y≈7,minDistTo({5,9,5}) 会远大于微体素。
    const TriMesh m0 = oct.reconstructSurface();          // 细分前
    oct.staticSubdivide(2);                               // 细分(M3:去重回放)
    const TriMesh m2 = oct.reconstructSurface();          // 细分后

    CHECK(m2.triangles.size() > m0.triangles.size());     // 细分更细腻
    CHECK(minDistTo(m2, {5, 9, 5}) < 0.3);                // 孔 B 顶壁(去重未丢孔 B)
    CHECK(minDistTo(m2, {5, 3, 5}) < 0.3);                // 孔 A 底壁(去重未丢孔 A)
    CHECK(minDistTo(m2, {5, 6, 5}) > 0.3);                // 重叠区中心为空洞(非实体表面)

    std::printf("  union: base %zu tris -> subdiv2 %zu tris\n",
                m0.triangles.size(), m2.triangles.size());
    std::printf("  minDist top(5,9,5)=%.4f bottom(5,3,5)=%.4f mid(5,6,5)=%.4f\n",
                minDistTo(m2, {5, 9, 5}), minDistTo(m2, {5, 3, 5}),
                minDistTo(m2, {5, 6, 5}));

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
