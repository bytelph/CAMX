// M5.3 单元测试:Dexel 一维布尔(论文 4.2.1.4, 图 4-9 五类情况)。
// 验收:扫掠体深度区间 (Hbot,Htop) 与 Dexel 节点 (start,end) 的差运算覆盖 5 类情况;
//       链表级与数组级集成正确重建、isInside 判定正确。
// 运行:cmake --build build --target test_sim_dexel_boolean,或 ctest -R sim.dexel_boolean。

#include "Sim/dexel_boolean.h"
#include "Sim/sim_types.h"
#include "Sim/tri_dexel.h"

#include <cmath>
#include <cstdio>
#include <cstdint>
#include <utility>
#include <vector>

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
               const char* ea, const char* eb) {
    ++g_checks;
    if (std::fabs(a - b) > tol) {
        ++g_failures;
        std::printf("FAIL %s:%d: |%s-%s| = |%.6f-%.6f| > %.1e\n", file, line, ea, eb, a, b, tol);
    }
}

using Segs = std::vector<std::pair<double, double>>;

} // namespace

#define CHECK(c) check((c), __FILE__, __LINE__, #c)
#define CHECK_NEAR(a, b, tol) checkNear((a), (b), (tol), __FILE__, __LINE__, #a, #b)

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

    // 1) 五类情况(区间级)
    {
        const Segs node = std::vector<std::pair<double, double>>{{0.0, 4.0}};

        // 情况 1:完全覆盖 → 删除
        {
            const Segs r = dexelSubtractSegments(node, 0.0, 4.0);
            CHECK(r.empty());
        }
        // 情况 2:左端截断 → [Htop, e]
        {
            const Segs r = dexelSubtractSegments(node, 0.0, 1.0);
            CHECK(r.size() == 1);
            CHECK(r.size() == 1 && r[0] == std::make_pair(1.0, 4.0));
        }
        // 情况 3:右端截断 → [s, Hbot]
        {
            const Segs r = dexelSubtractSegments(node, 3.0, 5.0);
            CHECK(r.size() == 1 && r[0] == std::make_pair(0.0, 3.0));
        }
        // 情况 4:中间挖空 → 分裂
        {
            const Segs r = dexelSubtractSegments(node, 1.0, 3.0);
            CHECK(r.size() == 2);
            CHECK(r.size() == 2 && r[0] == std::make_pair(0.0, 1.0) &&
                  r[1] == std::make_pair(3.0, 4.0));
        }
        // 情况 5:无交集 → 原样(右/左两侧)
        {
            const Segs r1 = dexelSubtractSegments(node, 5.0, 6.0);
            CHECK(r1.size() == 1 && r1[0] == std::make_pair(0.0, 4.0));
            const Segs r2 = dexelSubtractSegments(node, -2.0, -1.0);
            CHECK(r2.size() == 1 && r2[0] == std::make_pair(0.0, 4.0));
        }
        // 边界接触不切除
        {
            const Segs r = dexelSubtractSegments(node, 4.0, 6.0);
            CHECK(r.size() == 1 && r[0] == std::make_pair(0.0, 4.0));
        }
        std::printf("  cases5: ok\n");
    }

    // 2) 多节点链表跨越切除
    {
        const Segs in = std::vector<std::pair<double, double>>{{0.0, 1.0}, {2.0, 3.0}, {4.0, 5.0}};
        const Segs r = dexelSubtractSegments(in, 1.5, 4.5);
        CHECK(r.size() == 2);
        CHECK(r.size() == 2 && r[0] == std::make_pair(0.0, 1.0) &&
              r[1] == std::make_pair(4.5, 5.0));
        std::printf("  multi-node: ok\n");
    }

    // 3) 数组级集成:立方体 Z 向 Dexel,中心射线挖去 [2,3]。
    {
        const TriMesh cube = makeCube({0, 0, 0}, {10, 10, 10});
        TriDexelModel model;
        model.init(cube, 8);  // dexelLength=10, ul=1.25

        const int ci = 4, cj = 4;  // x=5, y=5(中心)
        const double v0 = model.volume();

        CHECK(model.z.head(ci, cj) != nullptr);
        CHECK(model.z.isInside(ci, cj, 5.0));

        const bool changed = dexelArraySubtract(model.z, ci, cj, 2.0, 3.0);
        CHECK(changed);

        const DexelNode* n = model.z.head(ci, cj);
        CHECK(n != nullptr);
        CHECK(n != nullptr && n->start >= -1e-12 && n->start <= 1e-12);
        CHECK(n != nullptr && std::fabs(n->end - 2.0) < 1e-12);
        CHECK(n != nullptr && n->next != nullptr);
        CHECK(n != nullptr && n->next != nullptr && std::fabs(n->next->start - 3.0) < 1e-12);
        CHECK(n != nullptr && n->next != nullptr && std::fabs(n->next->end - 10.0) < 1e-12);
        CHECK(n != nullptr && n->next != nullptr && n->next->next == nullptr);

        CHECK(!model.z.isInside(ci, cj, 2.5));
        CHECK(model.z.isInside(ci, cj, 1.0));
        CHECK(model.z.isInside(ci, cj, 4.0));

        const double v1 = model.volume();
        CHECK_NEAR(v0 - v1, 1.25 * 1.25 * 1.0, 1e-9);
        std::printf("  array-subtract: volume %.6f -> %.6f\n", v0, v1);
    }

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
