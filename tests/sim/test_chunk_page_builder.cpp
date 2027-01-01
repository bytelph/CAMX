// 分页构建器：首帧整体替换、增量只含变化页、空页移除。

#include "Sim/Chunk/chunk.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Render/chunk_edge_stitch.h"
#include "Sim/Render/chunk_page_builder.h"
#include "test_runner.h"

#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <vector>

namespace {
using namespace camx::sim;

MeshVertex topVertex(double x, double y, double z) {
    return MeshVertex{static_cast<float>(x), static_cast<float>(y),
                      static_cast<float>(z), 0.0f, 0.0f, 1.0f};
}

// 一个平面矩形条带网格：x∈[x0,x1], y 按 step 细分，法线 +Z。
ChunkMesh makeTopGrid(double x0, double x1, double y0, double y1, double yStep) {
    ChunkMesh m;
    const int rows = std::max(1, static_cast<int>(std::llround((y1 - y0) / yStep)));
    for (int r = 0; r < rows; ++r) {
        const double ya = y0 + (y1 - y0) * static_cast<double>(r) / rows;
        const double yb = y0 + (y1 - y0) * static_cast<double>(r + 1) / rows;
        const std::uint32_t base = static_cast<std::uint32_t>(m.vertices.size());
        m.vertices.push_back(topVertex(x0, ya, 10.0));
        m.vertices.push_back(topVertex(x1, ya, 10.0));
        m.vertices.push_back(topVertex(x1, yb, 10.0));
        m.vertices.push_back(topVertex(x0, yb, 10.0));
        m.indices.push_back(base);
        m.indices.push_back(base + 1);
        m.indices.push_back(base + 2);
        m.indices.push_back(base);
        m.indices.push_back(base + 2);
        m.indices.push_back(base + 3);
    }
    return m;
}

// 统计合并后位于 chunk 共享面 x=10,z=10 上的边界/非流形边数量。
std::pair<std::size_t, std::size_t> seamEdgeStats(
    const std::map<ChunkCoord, ChunkMesh>& chunks) {
    struct K {
        long long x, y, z;
        bool operator==(const K& o) const { return x == o.x && y == o.y && z == o.z; }
        bool operator<(const K& o) const {
            if (x != o.x) return x < o.x;
            if (y != o.y) return y < o.y;
            return z < o.z;
        }
    };
    auto key = [](const MeshVertex& v) {
        return K{static_cast<long long>(std::llround(v.px * 1e4)),
                 static_cast<long long>(std::llround(v.py * 1e4)),
                 static_cast<long long>(std::llround(v.pz * 1e4))};
    };
    std::map<K, Vec3> pos;
    std::map<std::pair<K, K>, int> edges;
    for (const auto& kv : chunks) {
        const ChunkMesh& m = kv.second;
        for (std::size_t i = 0; i + 2 < m.indices.size(); i += 3u) {
            const MeshVertex& a = m.vertices[m.indices[i]];
            const MeshVertex& b = m.vertices[m.indices[i + 1]];
            const MeshVertex& c = m.vertices[m.indices[i + 2]];
            const K ks[3] = {key(a), key(b), key(c)};
            const MeshVertex* vs[3] = {&a, &b, &c};
            for (int k = 0; k < 3; ++k)
                pos.emplace(ks[k], Vec3{vs[k]->px, vs[k]->py, vs[k]->pz});
            for (int e = 0; e < 3; ++e) {
                K u = ks[e], v = ks[(e + 1) % 3];
                if (u == v) continue;
                if (v < u) std::swap(u, v);
                ++edges[{u, v}];
            }
        }
    }
    std::size_t open = 0, nonManifold = 0;
    for (const auto& ev : edges) {
        const Vec3& a = pos.at(ev.first.first);
        const Vec3& b = pos.at(ev.first.second);
        const bool onSeam = std::fabs(a.x - 10.0) < 1e-3 && std::fabs(b.x - 10.0) < 1e-3 &&
                            std::fabs(a.z - 10.0) < 1e-3 && std::fabs(b.z - 10.0) < 1e-3;
        if (!onSeam) continue;
        if (ev.second == 1) ++open;
        else if (ev.second > 2) ++nonManifold;
    }
    return {open, nonManifold};
}

ChunkMesh makeMesh(std::uint64_t version) {
    ChunkMesh m;
    m.meshVersion = version;
    m.vertices = {MeshVertex{0, 0, 0, 0, 0, 1}, MeshVertex{1, 0, 0, 0, 0, 1},
                  MeshVertex{0, 1, 0, 0, 0, 1}};
    m.indices = {0, 1, 2};
    return m;
}
} // namespace

int main() {
    using namespace camx::sim;

    const Aabb stock{{0, 0, 0}, {80, 80, 80}};
    ChunkPageBuilder builder;
    builder.reset(stock);

    std::map<ChunkCoord, ChunkMesh> visible;
    visible[{0, 0, 0}] = makeMesh(1);
    visible[{4, 0, 0}] = makeMesh(1); // 新页 (1,0,0)
    visible[{0, 4, 0}] = makeMesh(1); // 新页 (0,1,0)

    const ChunkPageBatch first = builder.build(visible, true);
    CHECK(first.replaceAll);
    CHECK(first.fit);
    CHECK(first.pages.size() == 3);
    CHECK(first.removals.empty());
    CHECK(first.stockBounds.min.x == 0.0);
    CHECK(first.chunks.size() == 3);
    for (const auto& ck : first.chunks) {
        CHECK(ck.second != nullptr);
        if (ck.second) CHECK(ck.second->meshVersion == 1);
    }

    // 只改一个 chunk → 只返回它所在的页。
    visible[{0, 0, 0}] = makeMesh(2);
    const ChunkPageBatch delta = builder.build(visible, false);
    CHECK(!delta.replaceAll);
    CHECK(delta.pages.size() == 1);
    if (delta.pages.size() == 1) CHECK(delta.pages[0].key.x == 0);
    CHECK(delta.chunks.size() == 1);
    if (delta.chunks.size() == 1) {
        CHECK(delta.chunks[0].first.x == 0);
        CHECK(delta.chunks[0].second && delta.chunks[0].second->meshVersion == 2);
    }

    // 无变化 → 空增量。
    const ChunkPageBatch none = builder.build(visible, false);
    CHECK(!none.replaceAll);
    CHECK(none.pages.empty());
    CHECK(none.removals.empty());
    CHECK(none.chunks.empty());

    // 页 (1,0,0) 与 (0,1,0) 消失 → removals 包含两页。
    visible.erase({4, 0, 0});
    visible.erase({0, 4, 0});
    const ChunkPageBatch removed = builder.build(visible, false);
    CHECK(removed.removals.size() == 2);
    CHECK(removed.chunks.size() == 2);
    for (const auto& ck : removed.chunks) {
        CHECK(ck.second != nullptr && ck.second->empty());
    }

    // ---- 毛坯直显块(2 三角形大面片) 与重建密网格块共享 Chunk 边界时的 T 型缝合 ----
    {
        std::map<ChunkCoord, ChunkMesh> vis;
        const ChunkCoord stockKey{0, 0, 0};
        const ChunkCoord denseKey{1, 0, 0};
        ChunkMesh stock;
        stock.stockTile = true;
        stock.vertices = {topVertex(0, 0, 10), topVertex(10, 0, 10),
                          topVertex(10, 10, 10), topVertex(0, 10, 10)};
        stock.indices = {0, 1, 2, 0, 2, 3};
        vis[stockKey] = stock;
        vis[denseKey] = makeTopGrid(10.0, 20.0, 0.0, 10.0, 1.0);
        vis[denseKey].meshVersion = 1;
        vis[denseKey].stockTile = false;

        const auto before = seamEdgeStats(vis);
        CHECK(before.first > 0u); // 毛坯块 x=10 整条边与邻块 10 段短边不匹配
        const std::size_t stitched = stitchStockChunkBoundaries(
            vis, {denseKey}, Vec3{0.0, 0.0, 0.0}, 10.0);
        CHECK(stitched == 1u);
        CHECK(vis[stockKey].vertices.size() > 4u);
        const auto after = seamEdgeStats(vis);
        CHECK(after.first == 0u);
        CHECK(after.second == 0u);
        std::printf("stitchStock: seam open %zu -> %zu, stockTris=%zu\n",
                    before.first, after.first, vis[stockKey].indices.size() / 3u);
    }

    // ---- 双向公共细化：两个密块共享面细分不同，stitchAll 后接缝闭合 ----
    {
        std::map<ChunkCoord, ChunkMesh> chunks;
        chunks[ChunkCoord{0, 0, 0}] = makeTopGrid(0.0, 10.0, 0.0, 10.0, 2.0);
        chunks[ChunkCoord{1, 0, 0}] = makeTopGrid(10.0, 20.0, 0.0, 10.0, 1.0);
        const auto before = seamEdgeStats(chunks);
        CHECK(before.first > 0u);
        CHECK(stitchAllChunkBoundaries(chunks, Vec3{0.0, 0.0, 0.0}, 10.0) > 0u);
        const auto after = seamEdgeStats(chunks);
        CHECK(after.first == 0u);
        CHECK(after.second == 0u);
    }

    return camx::test::reportAndExit();
}
