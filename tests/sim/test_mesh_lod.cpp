// 单元测试:decimateMesh(顶点聚类网格抽稀,优化 #4 / 视口 LOD)。
// 覆盖:空输入/非法 clusterSize 守卫、退化三角形丢弃(全塌缩)、无合并恒等、
// 抽稀降三角形/顶点数、索引有效性、确定性(同一输入两次调用逐位一致)。
// 运行:cmake --build build --target test_sim_mesh_lod 后执行,或 ctest -R sim.mesh_lod。

#include "Sim/mesh_lod.h"
#include "Sim/sim_types.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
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

} // namespace

#define CHECK(c) check((c), __FILE__, __LINE__, #c)

namespace camx {
namespace sim {

// 单位立方体(8 顶点,顶点间距 1,12 三角),绕向任意。
TriMesh makeCube() {
    TriMesh m;
    for (int i = 0; i < 8; ++i)
        m.vertices.push_back({double(i & 1), double((i >> 1) & 1), double((i >> 2) & 1)});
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

// n×n 平面网格(z=0,间距 1):(n+1)² 顶点、2n² 三角形。
TriMesh makeGrid(int n) {
    TriMesh m;
    for (int j = 0; j <= n; ++j)
        for (int i = 0; i <= n; ++i)
            m.vertices.push_back({double(i), double(j), 0.0});
    auto idx = [&](int i, int j) { return uint32_t(j * (n + 1) + i); };
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i) {
            m.triangles.push_back({idx(i, j), idx(i + 1, j), idx(i + 1, j + 1)});
            m.triangles.push_back({idx(i, j), idx(i + 1, j + 1), idx(i, j + 1)});
        }
    return m;
}

bool indicesValid(const TriMesh& m) {
    const uint32_t n = uint32_t(m.vertices.size());
    for (const auto& t : m.triangles)
        if (t[0] >= n || t[1] >= n || t[2] >= n)
            return false;
    return true;
}

bool meshEq(const TriMesh& a, const TriMesh& b) {
    if (a.vertices.size() != b.vertices.size() || a.triangles.size() != b.triangles.size())
        return false;
    for (std::size_t i = 0; i < a.vertices.size(); ++i)
        if (a.vertices[i].x != b.vertices[i].x || a.vertices[i].y != b.vertices[i].y ||
            a.vertices[i].z != b.vertices[i].z)
            return false;
    for (std::size_t i = 0; i < a.triangles.size(); ++i)
        if (a.triangles[i] != b.triangles[i])
            return false;
    return true;
}

} // namespace sim
} // namespace camx

int main() {
    using namespace camx::sim;

    // 1) 非法/空输入守卫。
    const TriMesh cube = makeCube();
    CHECK(decimateMesh(cube, 0.0).vertices.empty());
    CHECK(decimateMesh(cube, -1.0).triangles.empty());
    CHECK(decimateMesh(TriMesh{}, 1.0).vertices.empty());

    // 2) 无合并恒等:clusterSize 小于最小顶点间距,顶点/三角形数不变,索引有效。
    const TriMesh id = decimateMesh(cube, 0.4);
    CHECK(id.vertices.size() == cube.vertices.size());
    CHECK(id.triangles.size() == cube.triangles.size());
    CHECK(indicesValid(id));

    // 3) 全塌缩:所有顶点落入同一簇 → 1 顶点、0 三角形(退化全部丢弃)。
    const TriMesh collapsed = decimateMesh(cube, 100.0);
    CHECK(collapsed.vertices.size() == 1);
    CHECK(collapsed.triangles.empty());

    // 4) 抽稀:细平面网格在粗簇下三角形/顶点数下降,仍为非空、索引有效。
    const TriMesh grid = makeGrid(20);   // 441 顶点 / 800 三角
    const TriMesh lod = decimateMesh(grid, 2.5);
    CHECK(!lod.vertices.empty());
    CHECK(lod.triangles.size() < grid.triangles.size());
    CHECK(lod.vertices.size() < grid.vertices.size());
    CHECK(indicesValid(lod));

    // 5) 确定性:同一输入两次调用逐位一致。
    CHECK(meshEq(decimateMesh(grid, 2.5), decimateMesh(grid, 2.5)));
    CHECK(meshEq(decimateMesh(cube, 0.4), decimateMesh(cube, 0.4)));

    std::printf("\n%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
