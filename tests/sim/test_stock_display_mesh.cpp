// 毛坯显示网格：长方体按 Chunk 裁剪后面积守恒、顶点不出 Chunk。

#include "Sim/Render/stock_display_mesh.h"
#include "test_runner.h"

#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <set>

namespace {
using namespace camx::sim;

double triArea(const Vec3& a, const Vec3& b, const Vec3& c) {
    const Vec3 ab = b - a;
    const Vec3 ac = c - a;
    return 0.5 * ab.cross(ac).length();
}

double meshArea(const TriMesh& m) {
    double area = 0.0;
    for (const auto& t : m.triangles)
        area += triArea(m.vertices[t[0]], m.vertices[t[1]], m.vertices[t[2]]);
    return area;
}
} // namespace

int main() {
    using namespace camx::sim;

    const Aabb box{{0, 0, 0}, {20, 10, 10}};
    const TriMesh stock = makeBoxStockMesh(box);
    CHECK(stock.triangles.size() == 12);
    CHECK_NEAR(meshArea(stock), 2.0 * (20 * 10 + 20 * 10 + 10 * 10), 1e-9);

    const auto chunks = buildStockChunkMeshes(stock, Vec3{0, 0, 0}, 10.0);
    CHECK(!chunks.empty());

    double area = 0.0;
    for (const auto& kv : chunks) {
        const Aabb b{{kv.first.x * 10.0, kv.first.y * 10.0, kv.first.z * 10.0},
                     {(kv.first.x + 1) * 10.0, (kv.first.y + 1) * 10.0,
                      (kv.first.z + 1) * 10.0}};
        const double eps = 1e-9;
        for (const MeshVertex& v : kv.second.vertices) {
            CHECK(v.px >= b.min.x - eps && v.px <= b.max.x + eps);
            CHECK(v.py >= b.min.y - eps && v.py <= b.max.y + eps);
            CHECK(v.pz >= b.min.z - eps && v.pz <= b.max.z + eps);
        }
        for (std::size_t i = 0; i + 2 < kv.second.indices.size(); i += 3) {
            const MeshVertex& a = kv.second.vertices[kv.second.indices[i]];
            const MeshVertex& bb = kv.second.vertices[kv.second.indices[i + 1]];
            const MeshVertex& c = kv.second.vertices[kv.second.indices[i + 2]];
            area += triArea({a.px, a.py, a.pz}, {bb.px, bb.py, bb.pz},
                            {c.px, c.py, c.pz});
        }
    }
    CHECK_NEAR(area, 2.0 * (20 * 10 + 20 * 10 + 10 * 10), 1e-6);

    // 轴对齐长方体毛坯按 tile 直接生成：每个 tile 顶面统一 2 三角形、4 个角点，
    // 不出现全局大三角形对角线斜跨 tile 产生的多余裁剪碎面。
    {
        const std::map<ChunkCoord, ChunkMesh> tiles =
            buildStockTileMeshes(makeBoxStockMesh(box), box, 10.0);
        CHECK(tiles.size() == 2u);
        for (const auto& kv : tiles) {
            const double x0 = kv.first.x * 10.0;
            const double x1 = x0 + 10.0;
            const ChunkMesh& mesh = kv.second;
            int topTris = 0;
            std::set<std::array<long long, 2>> topPts;
            for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
                const MeshVertex& a = mesh.vertices[mesh.indices[i]];
                if (a.nz < 0.9f) continue;
                ++topTris;
                for (int k = 0; k < 3; ++k) {
                    const MeshVertex& v = mesh.vertices[mesh.indices[i + k]];
                    topPts.insert({std::llround(v.px * 1e4f),
                                   std::llround(v.py * 1e4f)});
                }
            }
            CHECK(topTris == 2);
            CHECK(topPts.size() == 4u);
            auto hasCorner = [&](double x, double y) {
                return topPts.count({std::llround(x * 1e4),
                                     std::llround(y * 1e4)}) == 1u;
            };
            CHECK(hasCorner(x0, 0.0));
            CHECK(hasCorner(x1, 0.0));
            CHECK(hasCorner(x1, 10.0));
            CHECK(hasCorner(x0, 10.0));
        }
    }

    // 3D Chunk 路径同样按面片直接生成：顶面每个 XY tile 2 三角形/4 角点。
    {
        const std::map<ChunkCoord, ChunkMesh> chunks3 =
            buildStockChunkMeshes(stock, Vec3{0, 0, 0}, 10.0);
        std::size_t topTileChunks = 0;
        for (const auto& kv : chunks3) {
            const ChunkMesh& mesh = kv.second;
            int topTris = 0;
            std::set<std::array<long long, 2>> topPts;
            for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
                const MeshVertex& a = mesh.vertices[mesh.indices[i]];
                if (a.nz < 0.9f) continue;
                ++topTris;
                for (int k = 0; k < 3; ++k) {
                    const MeshVertex& v = mesh.vertices[mesh.indices[i + k]];
                    topPts.insert({std::llround(v.px * 1e4f),
                                   std::llround(v.py * 1e4f)});
                }
            }
            if (topTris == 0) continue;
            ++topTileChunks;
            CHECK(topTris == 2);
            CHECK(topPts.size() == 4u);
            const double x0 = kv.first.x * 10.0;
            const double x1 = x0 + 10.0;
            auto hasCorner = [&](double x, double y) {
                return topPts.count({std::llround(x * 1e4),
                                     std::llround(y * 1e4)}) == 1u;
            };
            CHECK(hasCorner(x0, 0.0));
            CHECK(hasCorner(x1, 0.0));
            CHECK(hasCorner(x1, 10.0));
            CHECK(hasCorner(x0, 10.0));
        }
        CHECK(topTileChunks == 2u);
    }

    return camx::test::reportAndExit();
}
