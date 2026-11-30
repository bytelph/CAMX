// M4 单元测试:四棱柱表面重构(论文 2.4.1)。
// 验收:TriDexel 立方体重构水密(体积≈1、包围盒≈[0,1]³、外法向一致);
//       球体重构体积≈4π/3、包围盒≈[-1,1]³;
//       动态阈值剔除陡峭面片(高阈值下三角形数显著减少)。
// 运行:cmake --build build --target test_sim_quad_pillar 后执行,或 ctest -R sim.quad_pillar。

#include "Sim/quad_pillar.h"
#include "Sim/tri_dexel.h"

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

// 有符号体积(外法向一致时为正):V = (1/6) Σ a·(b×c)。
double volume(const TriMesh& m) {
    double v = 0.0;
    for (const auto& t : m.triangles) {
        const Vec3& a = m.vertices[t[0]];
        const Vec3& b = m.vertices[t[1]];
        const Vec3& c = m.vertices[t[2]];
        v += a.dot(b.cross(c));
    }
    return v / 6.0;
}

} // namespace sim
} // namespace camx

int main() {
    using namespace camx::sim;

    // 1) 立方体 [0,1]³:水密 + 体积 + 外法向一致。
    {
        TriDexelModel model;
        model.init(makeCube({0, 0, 0}, {1, 1, 1}), 32);
        const TriMesh rec = triDexelQuadPillar(model);

        CHECK(rec.triangles.size() > 0u);
        CHECK(rec.vertices.size() > 0u);

        const Aabb bb = rec.boundingBox();
        CHECK_NEAR(bb.min.x, 0.0, 0.02);
        CHECK_NEAR(bb.min.y, 0.0, 0.02);
        CHECK_NEAR(bb.min.z, 0.0, 0.02);
        CHECK_NEAR(bb.max.x, 1.0, 0.02);
        CHECK_NEAR(bb.max.y, 1.0, 0.02);
        CHECK_NEAR(bb.max.z, 1.0, 0.02);

        const double vol = volume(rec);
        CHECK_NEAR(vol, 1.0, 0.05);
        std::printf("  cube: %zu tris, volume = %.5f\n", rec.triangles.size(), vol);
    }

    // 2) 球体(半径 1):体积 + 包围盒(阈值剔除陡峭面片后仍覆盖球体)。
    {
        TriDexelModel model;
        model.init(makeSphere({0, 0, 0}, 1.0, 48, 48), 64);
        const TriMesh rec = triDexelQuadPillar(model);

        CHECK(rec.triangles.size() > 0u);

        const Aabb bb = rec.boundingBox();
        CHECK_NEAR(bb.min.x, -1.0, 0.15);
        CHECK_NEAR(bb.min.y, -1.0, 0.15);
        CHECK_NEAR(bb.min.z, -1.0, 0.15);
        CHECK_NEAR(bb.max.x, 1.0, 0.15);
        CHECK_NEAR(bb.max.y, 1.0, 0.15);
        CHECK_NEAR(bb.max.z, 1.0, 0.15);

        const double vol = volume(rec);
        const double expect = 4.0 * kPi / 3.0;
        // 三向 cap 互补 + 阈值剔除会在赤道附近欠覆盖,体积略小于理想值。
        CHECK(vol > expect * 0.75);
        CHECK(vol < expect * 1.05);
        std::printf("  sphere: %zu tris, volume = %.5f (expect %.5f)\n",
                    rec.triangles.size(), vol, expect);
    }

    // 3) 动态阈值:阈值升到 cos(1°) 几乎剔除所有非纯平面对齐的面片,三角形数应显著减少。
    {
        TriDexelModel model;
        model.init(makeSphere({0, 0, 0}, 1.0, 48, 48), 64);
        const TriMesh loose = triDexelQuadPillar(model, 0.7071067811865476);
        const TriMesh tight = triDexelQuadPillar(model, 0.999);
        CHECK(loose.triangles.size() > 0u);
        CHECK(tight.triangles.size() < loose.triangles.size());
        std::printf("  threshold: loose=%zu tris, tight=%zu tris\n",
                    loose.triangles.size(), tight.triangles.size());
    }

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
