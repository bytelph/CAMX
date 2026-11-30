// 回归测试:OctreeStock 跨线程 std::move 后 BVH 悬垂指针(曾导致「S件」按钮崩溃)。
// 根因:TriangleBvh 持指向毛坯 TriMesh 的裸指针;若 stockMesh_ 是值成员,默认移动会把它
// 搬移到新对象地址,BVH 的 mesh_ 仍指旧地址 → use-after-free 在首个布尔 refineSdf 的
// nearestRecursive 崩溃(访问冲突 0xc0000005)。修复:stockMesh_ 改为 unique_ptr(堆上稳定
// 地址),移动只转移所有权、对象地址不变。
// 验收:
//   1) 移动构造后执行布尔减 + 重建表面不崩溃,且与未移动参照结果逐点一致;
//   2) 移动赋值(先初始化另一网格再接管)同样正确。
// 运行:cmake --build build --target test_sim_octree_move 后执行,或 ctest -R sim.octree_move。

#include "Sim/octree_stock.h"
#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <utility>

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

// 沿 +Z 向下钻一个 φ4 通孔(与 test_octree_boolean 相同刀路),用于触发 refineSdf 的 BVH 查询。
void drillOnce(OctreeStock& oct, const Tool& tool) {
    oct.subtractSweptTool(tool, {{5, 5, 12}, {0, 0, 1}},
                          {{5, 5, 0}, {0, 0, 1}}, 0.5);
}

} // namespace sim
} // namespace camx

int main() {
    using namespace camx::sim;

    const TriMesh cube = makeCube({0, 0, 0}, {10, 10, 10});
    const Tool tool = makeTool(4.0, 0.0, 0.0, 10.0, 10.0);

    // 参照:从未移动的 OctreeStock,一次布尔后采样 + 重建。
    OctreeStock ref;
    ref.initialize(cube, 5);
    drillOnce(ref, tool);
    const TriMesh refMesh = ref.reconstructSurface();
    const std::size_t refLeaves = ref.leafCount();
    CHECK(refMesh.triangles.size() > 0u);
    const double refCenter = ref.sampleSdf({5, 5, 5});       // 孔中心(空,>0)
    const double refMaterial = ref.sampleSdf({0.5, 0.5, 0.5}); // 远处完好(材料,<0)
    CHECK(refCenter > 0.0);
    CHECK(refMaterial < 0.0);

    // 1) 移动构造:初始化 → std::move 到新对象 → 布尔 + 重建,须与参照逐点一致。
    {
        OctreeStock src;
        src.initialize(cube, 5);
        OctreeStock dst = std::move(src);  // 移动构造(崩溃点:move 后 BVH 悬垂)
        drillOnce(dst, tool);              // 触发 refineSdf → stockBvh_->nearestDistance

        CHECK(dst.leafCount() == refLeaves);
        CHECK_NEAR(dst.sampleSdf({5, 5, 5}), refCenter, 1e-9);
        CHECK_NEAR(dst.sampleSdf({0.5, 0.5, 0.5}), refMaterial, 1e-9);

        const TriMesh mesh = dst.reconstructSurface();
        CHECK(mesh.triangles.size() == refMesh.triangles.size());
        CHECK(mesh.vertices.size() == refMesh.vertices.size());
        std::printf("  move-ctor: %zu tris / %zu leaves (== ref)\n",
                    mesh.triangles.size(), dst.leafCount());
    }

    // 2) 移动赋值:目标已持有另一网格,再被 std::move 接管(旧资源先释放,新 BVH 指向新毛坯)。
    {
        OctreeStock src;
        src.initialize(cube, 5);

        OctreeStock dst;
        dst.initialize(makeCube({0, 0, 0}, {1, 1, 1}), 3);  // 不同的初始网格
        dst = std::move(src);  // 移动赋值:先销毁旧树,再接管 src 的堆毛坯/BVH

        drillOnce(dst, tool);

        CHECK(dst.leafCount() == refLeaves);
        CHECK_NEAR(dst.sampleSdf({5, 5, 5}), refCenter, 1e-9);
        CHECK_NEAR(dst.sampleSdf({0.5, 0.5, 0.5}), refMaterial, 1e-9);

        const TriMesh mesh = dst.reconstructSurface();
        CHECK(mesh.triangles.size() == refMesh.triangles.size());
        CHECK(mesh.vertices.size() == refMesh.vertices.size());
        std::printf("  move-assign: %zu tris / %zu leaves (== ref)\n",
                    mesh.triangles.size(), dst.leafCount());
    }

    // 3) 移出对象本身可被再次 initialize 复用(unique_ptr 重置不残留悬垂)。
    {
        OctreeStock a;
        a.initialize(cube, 5);
        OctreeStock b = std::move(a);
        a.initialize(makeCube({0, 0, 0}, {5, 5, 5}), 4);  // 移出后重新初始化
        CHECK(a.sampleSdf({2.5, 2.5, 2.5}) < 0.0);         // 内部(材料)
        CHECK(b.sampleSdf({5, 5, 5}) < 0.0);               // 原 10 立方体中心仍材料
    }

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
