#include "Sim/Chunk/chunk_mesh_builder.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>

namespace camx::sim {

ChunkMesh ChunkMeshBuilder::build(const ChunkSnapshot& snap) const {
    ChunkMesh out;
    out.sourceTriDexelVersion = snap.sourceVersion;
    out.meshVersion = snap.sourceVersion; // v1:mesh 代数与源版本一致

    // 重建预过滤:Chunk AABB 外扩一个采样单元。内部 Chunk 不再生成/解析整块毛坯的
    // 外表面(它们随后会被质心裁剪丢弃),显著降低每 Chunk 的重叠解析开销。
    Aabb clipBounds = snap.chunkWorldBounds;
    double margin = 0.0;
    for (int a = 0; a < 3; ++a) {
        const camx::sim::DexelGrid& g = snap.model.grid(static_cast<DexelAxis>(a));
        margin = std::max(margin, std::max(g.du, g.dv));
    }
    if (margin > 0.0) {
        clipBounds.min.x -= margin;
        clipBounds.min.y -= margin;
        clipBounds.min.z -= margin;
        clipBounds.max.x += margin;
        clipBounds.max.y += margin;
        clipBounds.max.z += margin;
    }

    const ReconstructionResult r = rec_.reconstruct(snap.model, &clipBounds);
    if (r.mesh.triangles.empty()) {
        out.bounds = snap.chunkWorldBounds;
        return out;
    }

    // 按三角形质心裁剪到 chunk 权威 AABB(半开 [min,max)):每个三角形恰好归属一个
    // chunk,避免边界三角形被两侧重复收录(§10.6)。相邻 chunk 共享的边界顶点由全局
    // Dexel 索引计算,坐标一致,无裂缝。flat shading:每三角形复制 3 个顶点并携带该面
    // 法线(§11.1 VBO 顶点含位置+法线)。
    const Aabb& cb = snap.chunkWorldBounds;
    const auto inChunk = [&cb](const Vec3& p) {
        return p.x >= cb.min.x && p.x < cb.max.x && p.y >= cb.min.y && p.y < cb.max.y &&
               p.z >= cb.min.z && p.z < cb.max.z;
    };

    // 顶点去重(仍保持 flat shading):相同 (位置, 面法线) 的顶点只存一份。平面区域
    // (轴对齐顶面/底面/壁面)的相邻三角形共享顶点,顶点数与索引数显著下降。
    struct VertexKey {
        std::int64_t p[3];
        std::int64_t n[3];
        bool operator==(const VertexKey& o) const {
            return p[0] == o.p[0] && p[1] == o.p[1] && p[2] == o.p[2] && n[0] == o.n[0] &&
                   n[1] == o.n[1] && n[2] == o.n[2];
        }
    };
    struct VertexKeyHash {
        std::size_t operator()(const VertexKey& k) const {
            std::uint64_t h = 1469598103934665603ull;
            const std::int64_t values[6] = {k.p[0], k.p[1], k.p[2], k.n[0], k.n[1], k.n[2]};
            for (std::int64_t v : values) {
                h ^= static_cast<std::uint64_t>(v);
                h *= 1099511628211ull;
            }
            return static_cast<std::size_t>(h);
        }
    };
    constexpr double kQuant = 1e-6;
    auto q = [kQuant](double v) { return static_cast<std::int64_t>(std::llround(v / kQuant)); };
    std::unordered_map<VertexKey, std::uint32_t, VertexKeyHash> vertexCache;

    auto addVertex = [&](const Vec3& p, const Vec3& n) -> std::uint32_t {
        const VertexKey key{{q(p.x), q(p.y), q(p.z)}, {q(n.x), q(n.y), q(n.z)}};
        const auto it = vertexCache.find(key);
        if (it != vertexCache.end()) return it->second;
        const std::uint32_t idx = static_cast<std::uint32_t>(out.vertices.size());
        out.vertices.push_back({static_cast<float>(p.x), static_cast<float>(p.y),
                                static_cast<float>(p.z), static_cast<float>(n.x),
                                static_cast<float>(n.y), static_cast<float>(n.z)});
        vertexCache.emplace(key, idx);
        return idx;
    };

    for (std::size_t t = 0; t < r.mesh.triangles.size(); ++t) {
        const auto& tri = r.mesh.triangles[t];
        const Vec3 a = r.mesh.positions[tri[0]];
        const Vec3 b = r.mesh.positions[tri[1]];
        const Vec3 c = r.mesh.positions[tri[2]];
        const Vec3 cen = (a + b + c) * (1.0 / 3.0);
        if (!inChunk(cen)) continue;

        const Vec3 n = r.mesh.faceNormals[t];
        out.indices.push_back(addVertex(a, n));
        out.indices.push_back(addVertex(b, n));
        out.indices.push_back(addVertex(c, n));
    }

    out.bounds = cb;
    return out;
}

} // namespace camx::sim
