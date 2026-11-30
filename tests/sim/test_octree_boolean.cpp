// 单元测试:自适应八叉树 SDF 的布尔减 + 静态细分 + Face 误差合并。
// 验收:
//   1) 初始化内外符号正确(Dexel 判内外 + BVH 精确距离);
//   2) 钻孔布尔减(式 4-26)后孔内为空、远处完好、重建网格包络正确;
//   3) staticSubdivide 后重建网格更细腻;
//   4) Face 局部误差 K 合并(errorK>0)减少叶子数,且 SDF 符号仍正确。
// 运行:cmake --build build --target test_sim_octree_boolean 后执行,或 ctest -R sim.octree_boolean。

#include "Sim/octree_stock.h"
#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace {

constexpr double kPi = 3.14159265358979323846;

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

TriMesh makeSphere(const Vec3& center, double radius, int stacks, int sectors) {
    TriMesh m;
    for (int i = 0; i <= stacks; ++i) {
        const double phi = kPi * double(i) / double(stacks);
        const double sp = std::sin(phi), cp = std::cos(phi);
        for (int j = 0; j <= sectors; ++j) {
            const double theta = 2.0 * kPi * double(j) / double(sectors);
            m.vertices.push_back(center + Vec3(radius * sp * std::cos(theta),
                                               radius * sp * std::sin(theta),
                                               radius * cp));
        }
    }
    for (int i = 0; i < stacks; ++i)
        for (int j = 0; j < sectors; ++j) {
            const int a = i * (sectors + 1) + j;
            const int b = a + 1;
            const int c = a + (sectors + 1);
            const int d = c + 1;
            m.triangles.push_back({uint32_t(a), uint32_t(c), uint32_t(b)});
            m.triangles.push_back({uint32_t(b), uint32_t(c), uint32_t(d)});
        }
    return m;
}

} // namespace sim
} // namespace camx

int main() {
    using namespace camx::sim;

    // 1) 初始化:内外符号正确(Dexel 判内外 + BVH 精确距离,式 3-14)
    {
        const TriMesh cube = makeCube({0, 0, 0}, {10, 10, 10});
        OctreeStock oct;
        oct.initialize(cube, 4);
        CHECK(oct.leafCount() > 0);
        CHECK(oct.sampleSdf({5, 5, 5}) < 0.0);             // 内部(材料)
        CHECK(oct.sampleSdf({12, 5, 5}) > 0.0);            // 外部(空)
        CHECK(oct.sampleSdf({0.5, 0.5, 0.5}) < 0.0);       // 近角内部
        CHECK_NEAR(oct.sampleSdf({5, 5, 5}), -5.0, 0.15);  // 中心到面的距离
    }

    // 2) 钻孔布尔减(式 4-26):孔内空、远处完好、重建网格包络正确
    {
        const TriMesh cube = makeCube({0, 0, 0}, {10, 10, 10});
        const Tool tool = makeTool(4.0, 0.0, 0.0, 10.0, 10.0);  // 平底刀 φ4
        OctreeStock oct;
        oct.initialize(cube, 5);
        oct.subtractSweptTool(tool, {{5, 5, 12}, {0, 0, 1}},
                              {{5, 5, 0}, {0, 0, 1}}, 0.5);

        CHECK(oct.sampleSdf({5, 5, 5}) > 0.0);           // 孔中心(空)
        CHECK(oct.sampleSdf({5, 6.5, 5}) > 0.0);         // 孔内 r=1.5(空)
        CHECK(oct.sampleSdf({5, 7.5, 5}) < 0.0);         // 孔外 r=2.5(材料)
        CHECK(oct.sampleSdf({0.25, 0.25, 0.25}) < 0.0);  // 远处完好(材料)

        const TriMesh mesh = oct.reconstructSurface();
        CHECK(mesh.triangles.size() > 0u);
        const Aabb bb = mesh.boundingBox();
        CHECK_NEAR(bb.min.x, 0.0, 0.3);
        CHECK_NEAR(bb.max.x, 10.0, 0.3);
        CHECK_NEAR(bb.min.z, 0.0, 0.3);
        CHECK_NEAR(bb.max.z, 10.0, 0.3);
        std::printf("  drill: %zu triangles, %zu leaves\n",
                    mesh.triangles.size(), oct.leafCount());
    }

    // 3) 静态细分:Bricks 重建网格更细腻(三角形更多)
    {
        const TriMesh cube = makeCube({0, 0, 0}, {10, 10, 10});
        const Tool tool = makeTool(4.0, 0.0, 0.0, 10.0, 10.0);

        OctreeStock coarse;
        coarse.initialize(cube, 5);
        coarse.subtractSweptTool(tool, {{5, 5, 12}, {0, 0, 1}},
                                 {{5, 5, 0}, {0, 0, 1}}, 0.5);
        const TriMesh m0 = coarse.reconstructSurface();

        OctreeStock fine;
        fine.initialize(cube, 5);
        fine.subtractSweptTool(tool, {{5, 5, 12}, {0, 0, 1}},
                               {{5, 5, 0}, {0, 0, 1}}, 0.5);
        fine.staticSubdivide(2);
        const TriMesh m2 = fine.reconstructSurface();

        CHECK(m2.triangles.size() > m0.triangles.size());
        std::printf("  subdiv: base %zu tris -> subdiv2 %zu tris\n",
                    m0.triangles.size(), m2.triangles.size());
    }

    // 4) Face 局部误差 K 合并(errorK>0):叶子数减少,且 SDF 符号仍正确
    {
        const TriMesh sphere = makeSphere({0, 0, 0}, 1.0, 32, 32);

        OctreeStock noMerge;
        noMerge.initialize(sphere, 5, 0.0);
        OctreeStock merged;
        merged.initialize(sphere, 5, 0.1);

        std::printf("  sphere errorK: %zu -> %zu leaves\n",
                    noMerge.leafCount(), merged.leafCount());
        CHECK(merged.leafCount() < noMerge.leafCount());
        CHECK(merged.sampleSdf({0, 0, 0}) < 0.0);      // 球心(内部)
        CHECK(merged.sampleSdf({1.5, 0, 0}) > 0.0);    // 球外(空)
    }

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
