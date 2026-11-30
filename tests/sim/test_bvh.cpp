// P7(优化)单元测试:BVH 加速的点-三角距离 / 内外判定与暴力计算严格一致。
// 验收:球 / 立方体网格上,BVH 的最近距离、内外、有向距离与暴力结果逐位一致;
//       并打印 BVH vs 暴力的计时,佐证 O(log T) 加速。
// 运行:cmake --build build --target test_sim_bvh 后执行,或 ctest -R sim.bvh。

#include "Sim/bvh.h"
#include "Sim/distance_field.h"
#include "Sim/sim_types.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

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

void checkEq(double a, double b, const char* file, int line, const char* ea,
             const char* eb) {
    ++g_checks;
    if (!(a == b)) {
        ++g_failures;
        std::printf("FAIL %s:%d: %s != %s  (%.17g vs %.17g)\n", file, line, ea,
                    eb, a, b);
    }
}

} // namespace

#define CHECK(c) check((c), __FILE__, __LINE__, #c)
#define CHECK_EQ(a, b) checkEq((a), (b), __FILE__, __LINE__, #a, #b)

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

// 暴力最近距离(与 TriangleBvh 应逐位一致)
double bruteNearest(const TriMesh& m, const Vec3& p) {
    double dmin = 1e300;
    for (const auto& t : m.triangles)
        dmin = std::min(dmin, pointTriangleDistance(p, m.vertices[t[0]],
                                                    m.vertices[t[1]],
                                                    m.vertices[t[2]]));
    return dmin;
}

} // namespace sim
} // namespace camx

int main() {
    using namespace camx::sim;
    using Clock = std::chrono::steady_clock;

    const TriMesh sphere = makeSphere({0, 0, 0}, 5.0, 24, 24);  // 1152 三角
    const TriMesh cube = makeCube({0, 0, 0}, {10, 10, 10});     // 12 三角

    TriangleBvh bvhSphere(sphere);
    TriangleBvh bvhCube(cube);
    CHECK(!bvhSphere.empty());
    CHECK(!bvhCube.empty());

    // 1) 球 AABB 内/外采样 16³ 点,三项结果逐位一致
    {
        const int N = 16;
        const double lo = -6.0, hi = 6.0;
        int exactD = 0, exactI = 0, exactS = 0, tot = 0;
        for (int i = 0; i < N; ++i)
            for (int j = 0; j < N; ++j)
                for (int k = 0; k < N; ++k) {
                    const Vec3 p = {lo + (hi - lo) * i / (N - 1),
                                    lo + (hi - lo) * j / (N - 1),
                                    lo + (hi - lo) * k / (N - 1)};
                    ++tot;
                    if (bvhSphere.nearestDistance(p) == bruteNearest(sphere, p))
                        ++exactD;
                    if (bvhSphere.isInside(p) == pointInsideMesh(sphere, p))
                        ++exactI;
                    if (bvhSphere.signedDistance(p) == signedDistance(sphere, p))
                        ++exactS;
                }
        CHECK(exactD == tot);
        CHECK(exactI == tot);
        CHECK(exactS == tot);
        std::printf("  sphere %d pts: nearest %d/%d, inside %d/%d, signed %d/%d "
                    "bit-identical\n",
                    tot, exactD, tot, exactI, tot, exactS, tot);
    }

    // 2) 立方体内部/表面/角点/外部点一致
    {
        const Vec3 pts[] = {{5, 5, 5}, {0, 0, 0},  {10, 10, 10}, {5, 5, 10},
                            {5, 5, 0}, {15, 5, 5}, {-1, 5, 5}};
        for (const Vec3& p : pts) {
            CHECK_EQ(bvhCube.signedDistance(p), signedDistance(cube, p));
            CHECK(bvhCube.isInside(p) == pointInsideMesh(cube, p));
        }
        std::printf("  cube interior/surface/corner/outside pts consistent\n");
    }

    // 3) 计时:暴力 vs BVH(球,2 万随机点)
    {
        std::vector<Vec3> pts;
        pts.reserve(20000);
        uint32_t s = 12345u;
        for (int i = 0; i < 20000; ++i) {
            auto rnd = [&]() {
                s = s * 1664525u + 1013904223u;
                return double(s % 1000000u) / 1000000.0 * 12.0 - 6.0;
            };
            pts.push_back({rnd(), rnd(), rnd()});
        }

        auto timeMs = [&](auto&& fn) {
            const auto t0 = Clock::now();
            fn();
            return std::chrono::duration<double, std::milli>(Clock::now() -
                                                             t0)
                .count();
        };

        double sink = 0.0;
        const double msBruteNear =
            timeMs([&] { for (const Vec3& p : pts) sink += bruteNearest(sphere, p); });
        const double msBvhNear =
            timeMs([&] { for (const Vec3& p : pts) sink += bvhSphere.nearestDistance(p); });
        const double msBruteIn =
            timeMs([&] { int c = 0; for (const Vec3& p : pts) c += pointInsideMesh(sphere, p); sink += c; });
        const double msBvhIn =
            timeMs([&] { int c = 0; for (const Vec3& p : pts) c += bvhSphere.isInside(p); sink += c; });
        const double msBruteSdf =
            timeMs([&] { for (const Vec3& p : pts) sink += signedDistance(sphere, p); });
        const double msBvhSdf =
            timeMs([&] { for (const Vec3& p : pts) sink += bvhSphere.signedDistance(p); });

        std::printf("  timing(20000 pts, 1152 tris):\n");
        std::printf("    nearestDistance: brute %.1f ms vs bvh %.1f ms (%.1fx)\n",
                    msBruteNear, msBvhNear, msBruteNear / msBvhNear);
        std::printf("    isInside:        brute %.1f ms vs bvh %.1f ms (%.1fx)\n",
                    msBruteIn, msBvhIn, msBruteIn / msBvhIn);
        std::printf("    signedDistance:  brute %.1f ms vs bvh %.1f ms (%.1fx) "
                    "(sink=%.1f)\n",
                    msBruteSdf, msBvhSdf, msBruteSdf / msBvhSdf, sink);
        CHECK(msBvhSdf < msBruteSdf);
        CHECK(msBvhIn < msBruteIn);
    }

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
