// P4 单元测试:Marching Cubes 等值面重建。
// 验收:SDF 网格的零等值面(SDF=0)被正确重建为三角网格;球体重建顶点落在球面附近;
//       立方体重建顶点落在表面;钻孔后仍能重建出完整包络。
// 运行:cmake --build build --target test_sim_mc 后执行,或 ctest -R sim.marching_cubes。

#include "Sim/marching_cubes.h"
#include "Sim/sdf_grid.h"
#include "Sim/sim_types.h"
#include "Sim/sweep.h"
#include "Sim/tool_profile.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdint>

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

    // 1) 球体重建:所有顶点应落在半径 1 的球面附近
    {
        const TriMesh sphere = makeSphere({0, 0, 0}, 1.0, 32, 32);
        SdfGrid grid;
        grid.initialize(sphere, 32);
        const TriMesh rec = marchingCubes(grid, 0.0);

        CHECK(rec.triangles.size() > 500u);
        CHECK(rec.triangles.size() < 20000u);
        double maxDev = 0.0;
        for (const Vec3& p : rec.vertices) {
            maxDev = std::max(maxDev, std::fabs(p.length() - 1.0));
        }
        CHECK(maxDev < 0.08);
        std::printf("  sphere: %zu triangles, max |r-1| = %.5f\n",
                    rec.triangles.size(), maxDev);
    }

    // 2) 立方体重建:顶点落在表面,包围盒符合立方体
    {
        const TriMesh cube = makeCube({0, 0, 0}, {2, 2, 2});
        SdfGrid grid;
        grid.initialize(cube, 8);
        const TriMesh rec = marchingCubes(grid, 0.0);

        CHECK(rec.triangles.size() > 0u);
        CHECK(rec.triangles.size() < 5000u);
        const Aabb bb = rec.boundingBox();
        CHECK_NEAR(bb.min.x, 0.0, 0.05);
        CHECK_NEAR(bb.min.y, 0.0, 0.05);
        CHECK_NEAR(bb.min.z, 0.0, 0.05);
        CHECK_NEAR(bb.max.x, 2.0, 0.05);
        CHECK_NEAR(bb.max.y, 2.0, 0.05);
        CHECK_NEAR(bb.max.z, 2.0, 0.05);

        // 每个顶点到最近表面的距离应接近 0(落在立方体表面)
        double worst = 0.0;
        for (const Vec3& p : rec.vertices) {
            const double d = std::min({p.x, 2.0 - p.x, p.y, 2.0 - p.y,
                                       p.z, 2.0 - p.z});
            worst = std::max(worst, d);
        }
        CHECK(worst < 0.05);
        std::printf("  cube: %zu triangles, worst surface dist = %.5f\n",
                    rec.triangles.size(), worst);
    }

    // 3) 钻孔后重建(闭环冒烟):网格非空,包络仍覆盖整块毛坯
    {
        const TriMesh cube = makeCube({0, 0, 0}, {10, 10, 10});
        SdfGrid grid;
        grid.initialize(cube, 40);
        const Tool t = makeTool(4.0, 0.0, 0.0, 10.0, 10.0);
        const Posture from{{5, 5, 12}, {0, 0, 1}};
        const Posture to{{5, 5, 0}, {0, 0, 1}};
        grid.subtractSweptTool(t, from, to, 0.5);
        const TriMesh rec = marchingCubes(grid, 0.0);

        CHECK(rec.triangles.size() > 0u);
        const Aabb bb = rec.boundingBox();
        CHECK_NEAR(bb.min.x, 0.0, 0.2);
        CHECK_NEAR(bb.min.y, 0.0, 0.2);
        CHECK_NEAR(bb.min.z, 0.0, 0.2);
        CHECK_NEAR(bb.max.x, 10.0, 0.2);
        CHECK_NEAR(bb.max.y, 10.0, 0.2);
        CHECK_NEAR(bb.max.z, 10.0, 0.2);
        std::printf("  drilled: %zu triangles\n", rec.triangles.size());
    }

    // 4) 查找表自洽性核对(论文 2.4.2「核对/补齐查找表」)。
    CHECK(marchingCubesLookupTableValid());

    // 5) 线性插值公式核对(iso=0):t = |sdf_a|/(|sdf_a|+|sdf_b|)。
    {
        // 单个体素:仅顶点 0 在内(sdf=-1),其余 +3 → case 1,三角面片在边 {0,8,3}。
        std::vector<double> sdf(8, 3.0);
        sdf[0] = -1.0;
        const TriMesh rec = marchingCubes(sdf, 1, {0, 0, 0}, 1.0, 0.0);
        CHECK(rec.triangles.size() == 1u);

        // 期望插值点(沿边 t = 1/4):
        const Vec3 expect[3] = {{0.25, 0, 0}, {0, 0, 0.25}, {0, 0.25, 0}};
        bool ok = rec.vertices.size() == 3;
        if (ok) {
            for (int k = 0; k < 3; ++k) {
                const Vec3& p = rec.vertices[k];
                double best = 1e9;
                for (int e = 0; e < 3; ++e)
                    best = std::min(best, (p - expect[e]).length());
                if (best > 1e-9) ok = false;
            }
        }
        CHECK(ok);
        std::printf("  interpolation: %zu vertices, all at t=0.25 -> %s\n",
                    rec.vertices.size(), ok ? "ok" : "FAIL");
    }

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
