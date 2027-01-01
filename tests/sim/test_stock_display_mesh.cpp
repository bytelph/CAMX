// 毛坯显示网格：长方体按 Chunk 裁剪后面积守恒、顶点不出 Chunk。

#include "Sim/Render/stock_display_mesh.h"
#include "test_runner.h"
#include "Sim/Render/chunk_edge_stitch.h"

#include <algorithm>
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

    // 非长方体毛坯（如半圆柱平顶面）：原 STL 面片被任意三角剖分时，逐个裁剪会
    // 产生跨 tile 的杂乱斜三角；应按 tile 合并共面碎片并恢复整齐的两三角形剖分。
    {
        TriMesh irregular;
        auto addV = [&](double x, double y, double z) {
            irregular.vertices.push_back({x, y, z});
            return static_cast<std::uint32_t>(irregular.vertices.size() - 1);
        };
        auto addT = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c) {
            irregular.triangles.push_back({a, b, c});
        };
        // 顶面 z=20：40×20 矩形被内部点 (7,6) 向不规则边界点扇形剖分。
        const std::uint32_t center = addV(7, 6, 20);
        const std::vector<std::pair<double, double>> rim = {
            {0, 0},  {13, 0}, {27, 0}, {40, 0},  {40, 9},
            {40, 20}, {23, 20}, {9, 20}, {0, 20}, {0, 8}};
        std::vector<std::uint32_t> rimIds;
        for (const auto& p : rim) rimIds.push_back(addV(p.first, p.second, 20));
        for (std::size_t i = 0; i < rimIds.size(); ++i)
            addT(center, rimIds[i], rimIds[(i + 1) % rimIds.size()]);
        // 底面 z=0：外向法线 -Z。
        const std::uint32_t b0 = addV(0, 0, 0);
        const std::uint32_t b1 = addV(0, 20, 0);
        const std::uint32_t b2 = addV(40, 20, 0);
        const std::uint32_t b3 = addV(40, 0, 0);
        addT(b0, b1, b2);
        addT(b0, b2, b3);

        const Aabb bounds{{0, 0, 0}, {40, 20, 20}};
        const std::map<ChunkCoord, ChunkMesh> tiles =
            buildStockTileMeshes(irregular, bounds, 10.0);
        CHECK(tiles.size() == 8u);
        for (const auto& kv : tiles) {
            const double x0 = kv.first.x * 10.0;
            const double x1 = x0 + 10.0;
            const double y0 = kv.first.y * 10.0;
            const double y1 = y0 + 10.0;
            int topTris = 0;
            int topTrisRightDiagonal = 0;
            std::set<std::array<long long, 2>> topPts;
            const ChunkMesh& mesh = kv.second;
            for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
                const MeshVertex& a = mesh.vertices[mesh.indices[i]];
                const MeshVertex& b = mesh.vertices[mesh.indices[i + 1]];
                const MeshVertex& c = mesh.vertices[mesh.indices[i + 2]];
                if (a.nz < 0.9f) continue;
                ++topTris;
                for (int k = 0; k < 3; ++k) {
                    const MeshVertex& v = mesh.vertices[mesh.indices[i + k]];
                    topPts.insert({std::llround(v.px * 1e4f),
                                   std::llround(v.py * 1e4f)});
                }
                // 与长方体顶面一致：统一从左下角连到右上角。
                auto has = [&](double x, double y) {
                    for (int k = 0; k < 3; ++k) {
                        const MeshVertex& v = mesh.vertices[mesh.indices[i + k]];
                        if (std::llround(v.px * 1e4) == std::llround(x * 1e4) &&
                            std::llround(v.py * 1e4) == std::llround(y * 1e4))
                            return true;
                    }
                    return false;
                };
                const bool diag = (has(x0, y0) && has(x1, y1)) ||
                                  (has(x1, y0) && has(x0, y1));
                if (diag) ++topTrisRightDiagonal;
            }
            CHECK(topTris == 2);
            CHECK(topPts.size() == 4u);
            CHECK(topTrisRightDiagonal == 2);
            CHECK(topPts.count({std::llround(x0 * 1e4), std::llround(y0 * 1e4)}) ==
                  1u);
            CHECK(topPts.count({std::llround(x1 * 1e4), std::llround(y0 * 1e4)}) ==
                  1u);
            CHECK(topPts.count({std::llround(x1 * 1e4), std::llround(y1 * 1e4)}) ==
                  1u);
            CHECK(topPts.count({std::llround(x0 * 1e4), std::llround(y1 * 1e4)}) ==
                  1u);
        }

        // 3D Chunk 路径同样按共面合并恢复整齐顶面剖分。
        const std::map<ChunkCoord, ChunkMesh> chunks3 =
            buildStockChunkMeshes(irregular, Vec3{0, 0, 0}, 10.0);
        std::size_t topChunks = 0;
        for (const auto& kv : chunks3) {
            const double x0 = kv.first.x * 10.0;
            const double y0 = kv.first.y * 10.0;
            int topTris = 0;
            std::set<std::array<long long, 2>> topPts;
            const ChunkMesh& mesh = kv.second;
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
            ++topChunks;
            CHECK(topTris == 2);
            CHECK(topPts.size() == 4u);
            CHECK(topPts.count({std::llround(x0 * 1e4),
                                std::llround(y0 * 1e4)}) == 1u);
            CHECK(topPts.count({std::llround((x0 + 10.0) * 1e4),
                                std::llround((y0 + 10.0) * 1e4)}) == 1u);
        }
        CHECK(topChunks == 8u);
    }

    // 凹多边形平面（L 形）在同一 tile 内合并后应走耳切路径，面积守恒。
    {
        TriMesh lshape;
        auto addV = [&](double x, double y, double z) {
            lshape.vertices.push_back({x, y, z});
            return static_cast<std::uint32_t>(lshape.vertices.size() - 1);
        };
        auto addT = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c) {
            lshape.triangles.push_back({a, b, c});
        };
        const double z = 10.0;
        const std::uint32_t p00 = addV(0, 0, z);
        const std::uint32_t p10 = addV(10, 0, z);
        const std::uint32_t p11 = addV(10, 4, z);
        const std::uint32_t p41 = addV(4, 4, z);
        const std::uint32_t p42 = addV(4, 10, z);
        const std::uint32_t p02 = addV(0, 10, z);
        // 两个矩形分别用不同方向的斜分三角形。
        addT(p00, p10, p11);
        addT(p00, p11, p41);
        addT(p00, p41, p42);
        addT(p00, p42, p02);
        // 加一个底面凑出非退化包围盒，避免被判成长方体表面。
        const std::uint32_t b0 = addV(0, 0, 0);
        const std::uint32_t b1 = addV(0, 10, 0);
        const std::uint32_t b2 = addV(10, 0, 0);
        addT(b0, b1, b2);

        const Aabb bounds{{0, 0, 0}, {10, 10, 10}};
        const std::map<ChunkCoord, ChunkMesh> tiles =
            buildStockTileMeshes(lshape, bounds, 10.0);
        CHECK(tiles.size() == 1u);
        if (!tiles.empty()) {
            const ChunkMesh& mesh = tiles.begin()->second;
            double area = 0.0;
            int topTris = 0;
            for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
                const MeshVertex& a = mesh.vertices[mesh.indices[i]];
                const MeshVertex& b = mesh.vertices[mesh.indices[i + 1]];
                const MeshVertex& c = mesh.vertices[mesh.indices[i + 2]];
                if (a.nz < 0.9f) continue;
                ++topTris;
                area += triArea({a.px, a.py, a.pz}, {b.px, b.py, b.pz},
                                {c.px, c.py, c.pz});
            }
            // L 形 64 = 4 个三角形；底面 1 个（若法线一致）。
            CHECK(topTris == 4);
            CHECK_NEAR(area, 64.0, 1e-6);
        }
    }

    // 半圆柱毛坯（竖直轴）：顶/底平面被扇形剖分、侧壁为斜分四边形。
    // 分块后平顶应恢复整齐的两三角形剖分，整体面积守恒、顶点不出块。
    {
        TriMesh semi;
        auto addV = [&](double x, double y, double z) {
            semi.vertices.push_back({x, y, z});
            return static_cast<std::uint32_t>(semi.vertices.size() - 1);
        };
        auto addT = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c) {
            semi.triangles.push_back({a, b, c});
        };
        constexpr int kSegments = 8;
        const double cx = 10.0;
        const double cy = 10.0;
        const double r = 10.0;
        const double zTop = 10.0;
        std::vector<std::pair<double, double>> arc;
        for (int i = 0; i <= kSegments; ++i) {
            const double a = 3.14159265358979323846 * i / kSegments;
            arc.push_back({cx + r * std::cos(a), cy + r * std::sin(a)});
        }
        // 顶面 z=10：从圆心（直径中点）向弧上各点扇形剖分，法线 +Z。
        const std::uint32_t topCenter = addV(cx, cy, zTop);
        std::vector<std::uint32_t> topArc;
        for (const auto& p : arc) topArc.push_back(addV(p.first, p.second, zTop));
        for (int i = 0; i < kSegments; ++i)
            addT(topCenter, topArc[i], topArc[i + 1]);
        // 底面 z=0：法线 -Z（绕序反向）。
        const std::uint32_t botCenter = addV(cx, cy, 0.0);
        std::vector<std::uint32_t> botArc;
        for (const auto& p : arc) botArc.push_back(addV(p.first, p.second, 0.0));
        // 故意交错底面三角形绕序，验证共面合并对法向/绕序不一致的 STL 仍有效。
        for (int i = 0; i < kSegments; ++i) {
            if (i % 2 == 0)
                addT(botCenter, botArc[i + 1], botArc[i]);
            else
                addT(botCenter, botArc[i], botArc[i + 1]);
        }
        // 弧形侧壁：每段两个三角形构成同一竖直平面四边形，对角线任取。
        for (int i = 0; i < kSegments; ++i) {
            const std::uint32_t b0 = botArc[i];
            const std::uint32_t b1 = botArc[i + 1];
            const std::uint32_t t0 = topArc[i];
            const std::uint32_t t1 = topArc[i + 1];
            addT(b0, b1, t1);
            addT(b0, t1, t0);
        }

        double stockArea = meshArea(semi);
        const Aabb bounds{{0, 0, 0}, {20, 20, 10}};
        const std::map<ChunkCoord, ChunkMesh> tiles =
            buildStockTileMeshes(semi, bounds, 5.0);
        CHECK(!tiles.empty());
        double tileArea = 0.0;
        for (const auto& kv : tiles) {
            const double x0 = kv.first.x * 5.0;
            const double y0 = kv.first.y * 5.0;
            const double eps = 1e-6;
            for (const MeshVertex& v : kv.second.vertices) {
                CHECK(v.px >= x0 - eps && v.px <= x0 + 5.0 + eps);
                CHECK(v.py >= y0 - eps && v.py <= y0 + 5.0 + eps);
                CHECK(v.pz >= -eps && v.pz <= 10.0 + eps);
            }
            for (std::size_t i = 0; i + 2 < kv.second.indices.size(); i += 3) {
                const MeshVertex& a = kv.second.vertices[kv.second.indices[i]];
                const MeshVertex& b =
                    kv.second.vertices[kv.second.indices[i + 1]];
                const MeshVertex& c =
                    kv.second.vertices[kv.second.indices[i + 2]];
                tileArea += triArea({a.px, a.py, a.pz}, {b.px, b.py, b.pz},
                                    {c.px, c.py, c.pz});
            }
        }
        CHECK_NEAR(tileArea, stockArea, 1e-5 * stockArea);

        // 完全落在半圆内的 tile (x 5..10, y 10..15)：顶面应为统一两三角形。
        const auto it = tiles.find(ChunkCoord{1, 2, 0});
        CHECK(it != tiles.end());
        if (it != tiles.end()) {
            int topTris = 0;
            std::set<std::array<long long, 2>> topPts;
            const ChunkMesh& mesh = it->second;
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
            CHECK(topPts.count({50000, 100000}) == 1u);
            CHECK(topPts.count({100000, 100000}) == 1u);
            CHECK(topPts.count({100000, 150000}) == 1u);
            CHECK(topPts.count({50000, 150000}) == 1u);

            int botTris = 0;
            std::set<std::array<long long, 2>> botPts;
            for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
                const MeshVertex& a = mesh.vertices[mesh.indices[i]];
                if (a.nz > -0.9f) continue;
                ++botTris;
                for (int k = 0; k < 3; ++k) {
                    const MeshVertex& v = mesh.vertices[mesh.indices[i + k]];
                    botPts.insert({std::llround(v.px * 1e4f),
                                   std::llround(v.py * 1e4f)});
                }
            }
            CHECK(botTris == 2);
            CHECK(botPts.size() == 4u);
        }
    }

    // 缓弯曲/微扭曲的近似平面片（如复杂毛坯大面）由大量细长条三角形组成，
    // 分块后应按近共面容差合并并恢复为整齐的两三角形。
    {
        TriMesh warped;
        auto addV = [&](double x, double y) {
            const double z = 0.05 * x + 0.05 * y +
                             0.0005 * (x - 10.0) * (y - 10.0);
            warped.vertices.push_back({x, y, z});
            return static_cast<std::uint32_t>(warped.vertices.size() - 1);
        };
        for (int i = 0; i < 20; ++i) {
            const double x0 = static_cast<double>(i);
            const double x1 = static_cast<double>(i + 1);
            const std::uint32_t a = addV(x0, 0.0);
            const std::uint32_t b = addV(x1, 0.0);
            const std::uint32_t c = addV(x1, 20.0);
            const std::uint32_t d = addV(x0, 20.0);
            warped.triangles.push_back({a, b, c});
            warped.triangles.push_back({a, c, d});
        }
        const Aabb bounds{{0, 0, -1}, {20, 20, 3}};
        const auto tiles = buildStockTileMeshes(warped, bounds, 20.0);
        CHECK(tiles.size() == 1u);
        if (!tiles.empty()) {
            const ChunkMesh& mesh = tiles.begin()->second;
            CHECK(mesh.indices.size() / 3 == 2u);
        }
    }

    // 带孔平面：块内共面碎片应合并出外环 + 孔环并完成带孔三角化，面积守恒。
    {
        TriMesh ring;
        auto addV = [&](double x, double y) {
            ring.vertices.push_back({x, y, 5.0});
            return static_cast<std::uint32_t>(ring.vertices.size() - 1);
        };
        auto addQuad = [&](double x0, double y0, double x1, double y1) {
            const std::uint32_t a = addV(x0, y0);
            const std::uint32_t b = addV(x1, y0);
            const std::uint32_t c = addV(x1, y1);
            const std::uint32_t d = addV(x0, y1);
            ring.triangles.push_back({a, b, c});
            ring.triangles.push_back({a, c, d});
        };
        addQuad(0, 0, 20, 8);
        addQuad(0, 12, 20, 20);
        addQuad(0, 8, 8, 12);
        addQuad(12, 8, 20, 12);
        const Aabb bounds{{0, 0, 0}, {20, 20, 10}};
        const auto tiles = buildStockTileMeshes(ring, bounds, 20.0);
        CHECK(tiles.size() == 1u);
        if (!tiles.empty()) {
            const ChunkMesh& mesh = tiles.begin()->second;
            double area = 0.0;
            for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
                const MeshVertex& a = mesh.vertices[mesh.indices[i]];
                const MeshVertex& b = mesh.vertices[mesh.indices[i + 1]];
                const MeshVertex& c = mesh.vertices[mesh.indices[i + 2]];
                area += triArea({a.px, a.py, a.pz}, {b.px, b.py, b.pz},
                                {c.px, c.py, c.pz});
            }
            CHECK_NEAR(area, 384.0, 1e-5);
        }
    }

    // 圆柱壁（多分块）：不能把弯曲侧壁按近共面并成平面片（会丢面积/出现漏洞），
    // 分块后整体面积必须守恒。
    {
        TriMesh cyl;
        auto addV = [&](double x, double y, double z) {
            cyl.vertices.push_back({x, y, z});
            return static_cast<std::uint32_t>(cyl.vertices.size() - 1);
        };
        auto addT = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c) {
            cyl.triangles.push_back({a, b, c});
        };
        constexpr int kSeg = 48;
        const double R = 20.0;
        const double z0 = 0.0;
        const double z1 = 30.0;
        std::vector<std::uint32_t> bot, top;
        for (int i = 0; i < kSeg; ++i) {
            const double a = 2.0 * 3.14159265358979323846 * i / kSeg;
            const double x = R * std::cos(a);
            const double y = R * std::sin(a);
            bot.push_back(addV(x, y, z0));
            top.push_back(addV(x, y, z1));
        }
        const std::uint32_t bc = addV(0, 0, z0);
        const std::uint32_t tc = addV(0, 0, z1);
        for (int i = 0; i < kSeg; ++i) {
            const int j = (i + 1) % kSeg;
            addT(bot[i], bot[j], top[j]);
            addT(bot[i], top[j], top[i]);
            addT(bc, bot[j], bot[i]);
            addT(tc, top[i], top[j]);
        }
        const Aabb bounds = cyl.boundingBox();
        const double stockArea2 = meshArea(cyl);
        const auto chunksCyl = buildStockChunkMeshes(cyl, bounds.min, 10.0);
        double outArea = 0.0;
        for (const auto& kv : chunksCyl) {
            const double x0 = bounds.min.x + kv.first.x * 10.0;
            const double y0 = bounds.min.y + kv.first.y * 10.0;
            const double z0c = bounds.min.z + kv.first.z * 10.0;
            for (const MeshVertex& v : kv.second.vertices) {
                CHECK(v.px >= x0 - 1e-5 && v.px <= x0 + 10.0 + 1e-5);
                CHECK(v.py >= y0 - 1e-5 && v.py <= y0 + 10.0 + 1e-5);
                CHECK(v.pz >= z0c - 1e-5 && v.pz <= z0c + 10.0 + 1e-5);
            }
            for (std::size_t i = 0; i + 2 < kv.second.indices.size(); i += 3) {
                const MeshVertex& a = kv.second.vertices[kv.second.indices[i]];
                const MeshVertex& b = kv.second.vertices[kv.second.indices[i + 1]];
                const MeshVertex& c = kv.second.vertices[kv.second.indices[i + 2]];
                outArea += triArea({a.px, a.py, a.pz}, {b.px, b.py, b.pz},
                                   {c.px, c.py, c.pz});
            }
        }
        CHECK_NEAR(outArea, stockArea2, 1e-4 * stockArea2);
    }

    // 同一圆弧两侧有不同的中间采样点，缝合后每条接缝边必须恰有两面。
    {
        std::map<ChunkCoord, ChunkMesh> tiles;
        auto& left = tiles[{0, 0, 0}];
        auto& right = tiles[{1, 0, 0}];
        left.stockTile = true;
        left.vertices = {{1,0,0}, {1,0.4f,0.02f}, {1,1,0}, {0,0.5f,0}};
        right.vertices = {{1,0,0}, {1,0.6f,0.02f}, {1,1,0}, {2,0.5f,0}};
        left.indices = {0,1,3, 1,2,3};
        right.indices = {1,0,3, 2,1,3};
        const std::vector<ChunkCoord> dirty{{1,0,0}};
        stitchStockChunkBoundaries(tiles, dirty, {}, 1, 0.01);
        CHECK(left.indices.size() == 6 && right.indices.size() == 6);
        stitchStockChunkBoundaries(tiles, dirty, {}, 1, 1);
        std::map<std::pair<float,float>, int> incidence;
        for (const auto* m : {&left, &right}) {
            for (std::size_t f = 0; f < m->indices.size(); f += 3) {
                for (int j = 0; j < 3; ++j) {
                    const auto& a = m->vertices[m->indices[f+j]];
                    const auto& b = m->vertices[m->indices[f+(j+1)%3]];
                    if (a.px == 1 && b.px == 1) ++incidence[std::minmax(a.py, b.py)];
                }
            }
        }
        CHECK(incidence.size() == 3);
        for (const auto& edge : incidence) CHECK(edge.second == 2);
        stitchStockChunkBoundaries(tiles, dirty, {}, 1, 1);
        CHECK(left.indices.size() == 9 && right.indices.size() == 9);
    }
    // 圆柱壁与采样面交界的三边闭环。仅拆分毛坯边，保持球刀采样点。
    {
        std::map<ChunkCoord, ChunkMesh> tiles;
        auto& stockTile = tiles[{0, 0, 0}];
        auto& sampled = tiles[{1, 0, 0}];
        stockTile.stockTile = true;
        stockTile.vertices = {{1,0,0.5f}, {1,1,0.5f}, {0,0.5f,0.5f}};
        stockTile.indices = {0,1,2};
        sampled.vertices = {{1,0,0.5f}, {1,0.5f,0.23f}, {1,1,0.5f}, {2,0.5f,0.5f}};
        sampled.indices = {1,0,3, 2,1,3};
        stitchStockChunkBoundaries(tiles, {{1,0,0}}, {}, 1, 0.5);
        CHECK(stockTile.indices.size() == 6);
        CHECK(sampled.indices.size() == 6);
        CHECK_NEAR(stockTile.vertices.back().pz, 0.23, 1e-6);
    }
    // 圆柱壁两条长折线在同一个结点相遇，交汇点有四条单边。
    {
        std::map<ChunkCoord, ChunkMesh> tiles;
        auto& left = tiles[{0, 0, 0}];
        auto& right = tiles[{1, 0, 0}];
        left.stockTile = true;
        left.vertices = {{20,0,1}, {20,10,1}, {20,20,1}, {19,10,1}};
        left.indices = {0,1,3, 1,2,3};
        right.vertices.push_back({21,10,1});
        for (unsigned i=0; i<=20; ++i) {
            right.vertices.push_back({20,float(i),i%10 == 0 ? 1.f : 1.01f});
            if (i) right.indices.insert(right.indices.end(), {i+1,i,0});
        }
        stitchStockChunkBoundaries(tiles, {{1,0,0}}, {}, 20, 1);
        CHECK(left.indices.size() == 60);
        CHECK(right.indices.size() == 60);
        stitchStockChunkBoundaries(tiles, {{1,0,0}}, {}, 20, 1);
        CHECK(left.indices.size() == 60);
    }
    return camx::test::reportAndExit();
}
