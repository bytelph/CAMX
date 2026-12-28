// Tri-Dexel 毛坯装料测试：轴对齐长方体快速路径、一般闭合网格射线体素化、
// 表面 Chunk 收集（不含内部 Chunk）。

#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Stock/mesh_stock.h"
#include "test_runner.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace {

using namespace camx::sim;

TriMesh boxMesh(const Vec3& lo, const Vec3& hi) {
    TriMesh m;
    const Vec3 c[8] = {{lo.x, lo.y, lo.z}, {hi.x, lo.y, lo.z}, {hi.x, hi.y, lo.z},
                       {lo.x, hi.y, lo.z}, {lo.x, lo.y, hi.z}, {hi.x, lo.y, hi.z},
                       {hi.x, hi.y, hi.z}, {lo.x, hi.y, hi.z}};
    const int faces[6][4] = {{0, 2, 1, 3}, {4, 5, 6, 7}, {0, 1, 5, 4},
                             {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}};
    for (const auto& f : faces) {
        const std::uint32_t base = static_cast<std::uint32_t>(m.vertices.size());
        for (int k = 0; k < 4; ++k) m.vertices.push_back(c[f[k]]);
        m.triangles.push_back({base, base + 1, base + 2});
        m.triangles.push_back({base, base + 2, base + 3});
    }
    return m;
}

TriMesh tetraMesh() {
    TriMesh m;
    m.vertices = {Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}};
    m.triangles = {{0, 2, 1}, {0, 1, 3}, {0, 3, 2}, {1, 2, 3}};
    return m;
}

bool contains(const std::vector<ChunkCoord>& v, ChunkCoord c) {
    return std::find(v.begin(), v.end(), c) != v.end();
}

} // namespace

int main() {
    // ---- 1. 轴对齐长方体：快速填充三方向网格 ----
    {
        const TriMesh mesh = boxMesh({-20, -10, -4}, {20, 10, 4});
        CHECK(isAxisAlignedBox(mesh));

        const MeshStockResult r = makeStockFromMesh(mesh, 2.0);
        CHECK(r.ok);
        CHECK(r.axisAlignedBox);
        CHECK(r.error.empty());

        const TriDexelModel& model = r.model;
        CHECK(model.zGrid.uCount == 21); // (40/2)+1
        CHECK(model.zGrid.vCount == 11); // (20/2)+1
        CHECK_NEAR(model.zGrid.uMin, -20.0, 1e-12);
        CHECK_NEAR(model.zGrid.vMin, -10.0, 1e-12);
        const DexelIntervals& zRay = model.zGrid.ray(10, 5); // (0,0)
        CHECK(zRay.size() == 1u);
        CHECK_NEAR(zRay.front().begin, -4.0, 1e-12);
        CHECK_NEAR(zRay.front().end, 4.0, 1e-12);

        const Aabb aabb = triDexelModelAabb(model);
        CHECK_NEAR(aabb.min.x, -20.0, 1e-9);
        CHECK_NEAR(aabb.min.y, -10.0, 1e-9);
        CHECK_NEAR(aabb.min.z, -4.0, 1e-9);
        CHECK_NEAR(aabb.max.x, 20.0, 1e-9);
        CHECK_NEAR(aabb.max.y, 10.0, 1e-9);
        CHECK_NEAR(aabb.max.z, 4.0, 1e-9);
    }

    // ---- 2. 表面 Chunk 收集：只标记表面，不含内部 chunk ----
    {
        const TriMesh mesh = boxMesh({-50, -30, -30}, {50, 30, 30});
        const MeshStockResult r = makeStockFromMesh(mesh, 5.0);
        CHECK(r.ok);
        const Aabb aabb = triDexelModelAabb(r.model);
        const std::vector<ChunkCoord> surface =
            collectStockSurfaceChunks(r.model, aabb.min, 20.0);
        CHECK(!surface.empty());
        CHECK(contains(surface, ChunkCoord{0, 0, 0})); // 角 chunk
        // 内部 chunk (1..3, 1, 1) 完全在毛坯内，不应被标记。
        CHECK(!contains(surface, ChunkCoord{1, 1, 1}));
        CHECK(!contains(surface, ChunkCoord{2, 1, 1}));
        CHECK(!contains(surface, ChunkCoord{3, 1, 1}));
    }

    // ---- 3. 一般闭合网格（四面体）：射线奇偶体素化 ----
    {
        const TriMesh mesh = tetraMesh();
        CHECK(!isAxisAlignedBox(mesh));
        const MeshStockResult r = makeStockFromMesh(mesh, 0.05);
        CHECK(r.ok);
        CHECK(!r.axisAlignedBox);
        // z 网格: u=x, v=y; 取 (0.25,0.25) 附近射线,顶面 z=1-x-y=0.5。
        const int u = static_cast<int>(std::lround((0.25 - r.model.zGrid.uMin) /
                                                  r.model.zGrid.du));
        const int v = static_cast<int>(std::lround((0.25 - r.model.zGrid.vMin) /
                                                  r.model.zGrid.dv));
        const DexelIntervals& ray = r.model.zGrid.ray(u, v);
        CHECK(ray.size() == 1u);
        CHECK_NEAR(ray.front().begin, 0.0, 0.06);
        CHECK_NEAR(ray.front().end, 0.5, 0.06);
    }

    // ---- 3b. 非整数倍尺寸：各轴步长微调使包围盒两端都落在网格节点上 ----
    {
        const TriMesh mesh = boxMesh({0, 0, 0}, {10, 20, 10.5});
        const MeshStockResult r = makeStockFromMesh(mesh, 1.0);
        CHECK(r.ok);
        CHECK(r.axisAlignedBox);
        const Aabb aabb = triDexelModelAabb(r.model);
        CHECK_NEAR(aabb.min.x, 0.0, 1e-9);
        CHECK_NEAR(aabb.max.x, 10.0, 1e-9);
        CHECK_NEAR(aabb.min.y, 0.0, 1e-9);
        CHECK_NEAR(aabb.max.y, 20.0, 1e-9);
        CHECK_NEAR(aabb.min.z, 0.0, 1e-9);
        CHECK_NEAR(aabb.max.z, 10.5, 1e-9);
        const DexelGrid& gx = r.model.xGrid; // v 轴 = Z
        CHECK_NEAR(gx.vMin, 0.0, 1e-12);
        CHECK_NEAR(gx.vMin + static_cast<double>(gx.vCount - 1) * gx.dv, 10.5,
                   1e-12);
        const DexelGrid& gz = r.model.zGrid; // u 轴 = X
        CHECK_NEAR(gz.uMin, 0.0, 1e-12);
        CHECK_NEAR(gz.uMin + static_cast<double>(gz.uCount - 1) * gz.du, 10.0,
                   1e-12);
    }

    // ---- 4. 空网格失败 ----
    {
        const MeshStockResult r = makeStockFromMesh(TriMesh{}, 1.0);
        CHECK(!r.ok);
        CHECK(!r.error.empty());
    }

    return camx::test::reportAndExit();
}
