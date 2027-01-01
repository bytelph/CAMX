#include "Sim/Chunk/chunk_mesh_builder.h"


#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace camx::sim {
namespace {

double axisOf(const Vec3& p, int axis) {
    return axis == 0 ? p.x : (axis == 1 ? p.y : p.z);
}

void setAxis(Vec3& p, int axis, double v) {
    if (axis == 0) p.x = v;
    else if (axis == 1) p.y = v;
    else p.z = v;
}

// 与 ZMap Chunk 一致的精确六面裁剪：相邻 Chunk/初始毛坯 tile 在权威 AABB 平面
// 上使用相同裁剪交点，消除“质心归属”导致的跨 Chunk 重叠三角齿与孔洞。
void clipPolygonToBox(std::vector<Vec3>& poly, const Aabb& box) {
    constexpr double kEps = 1e-9;
    for (int axis = 0; axis < 3 && !poly.empty(); ++axis) {
        for (int side = 0; side < 2 && !poly.empty(); ++side) {
            const double plane =
                axisOf(side == 0 ? box.min : box.max, axis);
            const bool keepGreater = side == 0;
            std::vector<Vec3> out;
            out.reserve(poly.size() + 2);
            for (std::size_t i = 0; i < poly.size(); ++i) {
                const Vec3& a = poly[i];
                const Vec3& b = poly[(i + 1) % poly.size()];
                const double va = axisOf(a, axis);
                const double vb = axisOf(b, axis);
                const bool ain = keepGreater ? (va >= plane - kEps) : (va <= plane + kEps);
                const bool bin = keepGreater ? (vb >= plane - kEps) : (vb <= plane + kEps);
                if (ain) out.push_back(a);
                if (ain != bin) {
                    const double denom = vb - va;
                    if (std::fabs(denom) > 1e-18) {
                        const double t = std::clamp((plane - va) / denom, 0.0, 1.0);
                        Vec3 p = a + (b - a) * t;
                        setAxis(p, axis, plane);
                        out.push_back(p);
                    }
                }
            }
            poly.swap(out);
        }
    }
    // 去掉裁剪产生的相邻重复点。
    std::vector<Vec3> clean;
    clean.reserve(poly.size());
    for (const Vec3& p : poly) {
        if (!clean.empty() && (p - clean.back()).lengthSq() <= 1e-20) continue;
        clean.push_back(p);
    }
    if (clean.size() > 1 && (clean.front() - clean.back()).lengthSq() <= 1e-20)
        clean.pop_back();
    poly.swap(clean);
}

} // namespace

ChunkMesh ChunkMeshBuilder::build(const ChunkSnapshot& snap, BoundaryCellCache* cache) const {
    ChunkMesh out;
    out.sourceTriDexelVersion = snap.sourceVersion;
    out.meshVersion = snap.sourceVersion; // v1:mesh 代数与源版本一致

    // 重建预过滤:Chunk AABB 外扩一个采样单元。内部 Chunk 不再生成/解析整块毛坯的
    // 外表面(它们随后会被裁剪丢弃),显著降低每 Chunk 的重叠解析开销。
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

    const Aabb* stockBounds =
        snap.sourceModelBounds.empty() ? nullptr : &snap.sourceModelBounds;
    const ReconstructionResult r = rec_.reconstruct(snap.model, &clipBounds, stockBounds, cache);
    if (r.mesh.triangles.empty()) {
        out.bounds = snap.chunkWorldBounds;
        return out;
    }

    // 精确裁剪到 chunk 权威 AABB:相邻 chunk 以及初始毛坯 tile 的裁剪边界使用相同
    // 几何交点,不再让跨边界三角形按质心整块归属而侵入邻块形成重叠/锯齿漏洞。
    // flat shading:每三角形复制 3 个顶点并携带该面法线(§11.1 VBO 顶点含位置+法线)。
    const Aabb& cb = snap.chunkWorldBounds;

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
    vertexCache.reserve(r.mesh.positions.size());
    out.vertices.reserve(r.mesh.positions.size());
    out.indices.reserve(3 * r.mesh.triangles.size());

    auto addVertex = [&](const Vec3& p, const Vec3& n) -> std::uint32_t {
        const VertexKey key{{q(p.x), q(p.y), q(p.z)}, {q(n.x), q(n.y), q(n.z)}};
        const std::uint32_t idx = static_cast<std::uint32_t>(out.vertices.size());
        const auto [it, inserted] = vertexCache.try_emplace(key, idx);
        if (!inserted) return it->second;
        out.vertices.push_back({static_cast<float>(p.x), static_cast<float>(p.y),
                                static_cast<float>(p.z), static_cast<float>(n.x),
                                static_cast<float>(n.y), static_cast<float>(n.z)});
        return idx;
    };

    std::vector<Vec3> poly;
    for (std::size_t t = 0; t < r.mesh.triangles.size(); ++t) {
        const auto& tri = r.mesh.triangles[t];
        const Vec3 a = r.mesh.positions[tri[0]];
        const Vec3 b = r.mesh.positions[tri[1]];
        const Vec3 c = r.mesh.positions[tri[2]];
        // 快速 AABB 拒绝。
        if (std::max({a.x, b.x, c.x}) < cb.min.x - 1e-9 ||
            std::min({a.x, b.x, c.x}) > cb.max.x + 1e-9 ||
            std::max({a.y, b.y, c.y}) < cb.min.y - 1e-9 ||
            std::min({a.y, b.y, c.y}) > cb.max.y + 1e-9 ||
            std::max({a.z, b.z, c.z}) < cb.min.z - 1e-9 ||
            std::min({a.z, b.z, c.z}) > cb.max.z + 1e-9)
            continue;
        poly = {a, b, c};
        // 块内三角形不需要逐面裁剪。保留同一套最大面归属和退化面过滤。
        if (!cb.contains(a) || !cb.contains(b) || !cb.contains(c)) {
            clipPolygonToBox(poly, cb);
        } else if ((a - b).lengthSq() <= 1e-20 || (b - c).lengthSq() <= 1e-20 ||
                   (c - a).lengthSq() <= 1e-20) {
            continue;
        }
        if (poly.size() < 3u) continue;
        // 与半开归属 [min,max) 一致：恰好落在 chunk 最大面平面上的共面三角形
        // 归相邻的更大 chunk，不在本块重复生成。
        bool onMaxFace = false;
        for (int axis = 0; axis < 3 && !onMaxFace; ++axis) {
            const double mx = axisOf(cb.max, axis);
            bool all = true;
            for (const Vec3& p : poly) {
                if (std::fabs(axisOf(p, axis) - mx) > 1e-9) {
                    all = false;
                    break;
                }
            }
            if (all) onMaxFace = true;
        }
        if (onMaxFace) continue;
        const Vec3 n = r.mesh.faceNormals[t];
        for (std::size_t k = 1; k + 1 < poly.size(); ++k) {
            Vec3 p0 = poly[0];
            Vec3 p1 = poly[k];
            Vec3 p2 = poly[k + 1];
            const Vec3 cr = (p1 - p0).cross(p2 - p0);
            if (cr.lengthSq() <= 1e-24) continue;
            if (cr.dot(n) < 0.0) std::swap(p1, p2);
            out.indices.push_back(addVertex(p0, n));
            out.indices.push_back(addVertex(p1, n));
            out.indices.push_back(addVertex(p2, n));
        }
    }

    out.bounds = cb;
    return out;
}

} // namespace camx::sim
