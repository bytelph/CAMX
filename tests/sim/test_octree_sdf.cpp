// P1 单元测试:有向距离场 + 八叉树 SDF 初始化。
// 验收:立方体/球体 SDF 符号与距离正确。
// 运行:cmake --build build --target test_sim_octree 后执行,或 ctest -R sim.octree_sdf。

#include "Sim/distance_field.h"
#include "Sim/octree_stock.h"
#include "Sim/sim_types.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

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

// 轴对齐立方体网格(8 顶点 + 12 三角形),顶点索引按 (x<<0)|(y<<1)|(z<<2) 编码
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

// UV 球网格
TriMesh makeSphere(const Vec3& center, double radius, int stacks, int sectors) {
    TriMesh m;
    for (int i = 0; i <= stacks; ++i) {
        const double phi = kPi * double(i) / double(stacks);
        const double sp = std::sin(phi), cp = std::cos(phi);
        for (int j = 0; j <= sectors; ++j) {
            const double theta = 2.0 * kPi * double(j) / double(sectors);
            m.vertices.push_back(
                center + Vec3(radius * sp * std::cos(theta),
                              radius * sp * std::sin(theta), radius * cp));
        }
    }
    for (int i = 0; i < stacks; ++i) {
        for (int j = 0; j < sectors; ++j) {
            const int a = i * (sectors + 1) + j;
            const int b = a + 1;
            const int c = a + (sectors + 1);
            const int d = c + 1;
            m.triangles.push_back({uint32_t(a), uint32_t(c), uint32_t(b)});
            m.triangles.push_back({uint32_t(b), uint32_t(c), uint32_t(d)});
        }
    }
    return m;
}

} // namespace sim
} // namespace camx

int main() {
    using namespace camx::sim;

    // 1) Vec3 基础
    const Vec3 ex{1, 0, 0}, ey{0, 1, 0};
    CHECK(ex.cross(ey).z == 1.0);
    CHECK_NEAR(Vec3(3, 0, 4).length(), 5.0, 1e-12);
    CHECK_NEAR(ex.dot(ey), 0.0, 1e-12);

    // 2) 点-三角距离:z=0 平面上的三角形
    CHECK_NEAR(pointTriangleDistance({0.2, 0.2, 0.5}, {0, 0, 0}, {1, 0, 0},
                                     {0, 1, 0}),
               0.5, 1e-12);
    CHECK_NEAR(pointTriangleDistance({0.5, 0.5, 0.0}, {0, 0, 0}, {1, 0, 0},
                                     {0, 1, 0}),
               0.0, 1e-12);

    // 3) 立方体有向距离
    const TriMesh cube = makeCube({0, 0, 0}, {1, 1, 1});
    CHECK_NEAR(signedDistance(cube, {0.5, 0.5, 0.5}), -0.5, 1e-12);
    CHECK_NEAR(signedDistance(cube, {2.0, 0.5, 0.5}), 1.0, 1e-12);
    CHECK_NEAR(signedDistance(cube, {0.5, 0.5, -1.0}), 1.0, 1e-12);

    // 4) 球体有向距离
    const TriMesh sphere = makeSphere({0, 0, 0}, 1.0, 32, 32);
    CHECK_NEAR(signedDistance(sphere, {0, 0, 0}), -1.0, 0.05);
    CHECK_NEAR(signedDistance(sphere, {2.0, 0, 0}), 1.0, 0.05);

    // 5) 八叉树 SDF:立方体(中心在内部,距离正确)
    OctreeStock octCube;
    octCube.initialize(cube, 5);
    CHECK(octCube.leafCount() > 0);
    CHECK_NEAR(octCube.sampleSdf({0.5, 0.5, 0.5}), -0.5, 1e-6);

    // 6) 八叉树 SDF:球体(内部负,根部盒内近角点正)
    OctreeStock octSphere;
    octSphere.initialize(sphere, 4);
    CHECK(octSphere.leafCount() > 0);
    CHECK_NEAR(octSphere.sampleSdf({0, 0, 0}), -1.0, 0.05);
    const double outside = octSphere.sampleSdf({0.9, 0.9, 0.9});
    CHECK(outside > 0.0);

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
