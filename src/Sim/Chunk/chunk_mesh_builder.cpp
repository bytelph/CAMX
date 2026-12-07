#include "Sim/Chunk/chunk_mesh_builder.h"

#include <algorithm>
#include <cstdint>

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

    for (std::size_t t = 0; t < r.mesh.triangles.size(); ++t) {
        const auto& tri = r.mesh.triangles[t];
        const Vec3 a = r.mesh.positions[tri[0]];
        const Vec3 b = r.mesh.positions[tri[1]];
        const Vec3 c = r.mesh.positions[tri[2]];
        const Vec3 cen = (a + b + c) * (1.0 / 3.0);
        if (!inChunk(cen)) continue;

        const Vec3 n = r.mesh.faceNormals[t];
        const std::uint32_t base = static_cast<std::uint32_t>(out.vertices.size());
        out.vertices.push_back({static_cast<float>(a.x), static_cast<float>(a.y),
                                static_cast<float>(a.z), static_cast<float>(n.x),
                                static_cast<float>(n.y), static_cast<float>(n.z)});
        out.vertices.push_back({static_cast<float>(b.x), static_cast<float>(b.y),
                                static_cast<float>(b.z), static_cast<float>(n.x),
                                static_cast<float>(n.y), static_cast<float>(n.z)});
        out.vertices.push_back({static_cast<float>(c.x), static_cast<float>(c.y),
                                static_cast<float>(c.z), static_cast<float>(n.x),
                                static_cast<float>(n.y), static_cast<float>(n.z)});
        out.indices.push_back(base);
        out.indices.push_back(base + 1u);
        out.indices.push_back(base + 2u);
    }

    out.bounds = cb;
    return out;
}

} // namespace camx::sim
