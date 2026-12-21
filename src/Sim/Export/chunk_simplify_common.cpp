#include "Sim/Export/chunk_simplify_internal.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <tuple>
#include <unordered_map>

namespace camx::sim::chunk_detail {
namespace {

int maxChunkIndex(double origin, double upper, double chunkSize) {
    const double extent = upper - origin;
    if (!(extent > 0.0)) return 0;
    const int n = static_cast<int>(std::ceil(extent / chunkSize - 1e-12));
    return std::max(0, n - 1);
}

int axisChunkIndex(double v, double origin, double chunkSize, int maxIdx) {
    const long long raw = static_cast<long long>(
        std::floor((v - origin) / chunkSize - 1e-9));
    long long idx = raw;
    if (idx < 0) idx = 0;
    if (idx > maxIdx) idx = maxIdx;
    return static_cast<int>(idx);
}

} // namespace

std::map<ChunkCoord, PartitionedChunk> partitionIntoChunks(
    const TriMesh& weldedMesh, const ChunkSimplifyParams& params) {
    std::map<ChunkCoord, PartitionedChunk> out;
    if (weldedMesh.triangles.empty() || weldedMesh.vertices.empty()) return out;
    Aabb bounds = params.layoutBounds;
    const bool degenerateBounds =
        bounds.max.x <= bounds.min.x && bounds.max.y <= bounds.min.y &&
        bounds.max.z <= bounds.min.z;
    if (bounds.empty() || degenerateBounds) bounds = weldedMesh.boundingBox();
    const double chunkSize = params.chunkSize > 0.0 ? params.chunkSize : 1.0;
    const Vec3 origin = params.chunkOrigin;
    const int maxX = maxChunkIndex(origin.x, bounds.max.x, chunkSize);
    const int maxY = maxChunkIndex(origin.y, bounds.max.y, chunkSize);
    const int maxZ = maxChunkIndex(origin.z, bounds.max.z, chunkSize);

    struct LocalState {
        std::unordered_map<std::uint32_t, std::uint32_t> globalToLocal;
    };
    std::map<ChunkCoord, LocalState> localMaps;
    const auto vertexCount = static_cast<std::uint32_t>(weldedMesh.vertices.size());

    for (const auto& t : weldedMesh.triangles) {
        if (t[0] >= vertexCount || t[1] >= vertexCount || t[2] >= vertexCount) continue;
        const Vec3& a = weldedMesh.vertices[t[0]];
        const Vec3& b = weldedMesh.vertices[t[1]];
        const Vec3& c = weldedMesh.vertices[t[2]];
        const Vec3 cen = (a + b + c) * (1.0 / 3.0);
        ChunkCoord key;
        key.x = axisChunkIndex(cen.x, origin.x, chunkSize, maxX);
        key.y = axisChunkIndex(cen.y, origin.y, chunkSize, maxY);
        key.z = params.twoPointFiveAxis
                    ? 0
                    : axisChunkIndex(cen.z, origin.z, chunkSize, maxZ);
        PartitionedChunk& chunk = out[key];
        LocalState& st = localMaps[key];
        std::array<std::uint32_t, 3> lt{};
        const std::uint32_t src[3] = {t[0], t[1], t[2]};
        for (int k = 0; k < 3; ++k) {
            const auto it = st.globalToLocal.find(src[k]);
            if (it == st.globalToLocal.end()) {
                const std::uint32_t li =
                    static_cast<std::uint32_t>(chunk.positions.size());
                chunk.positions.push_back(weldedMesh.vertices[src[k]]);
                st.globalToLocal.emplace(src[k], li);
                lt[k] = li;
            } else {
                lt[k] = it->second;
            }
        }
        chunk.triangles.push_back(lt);
    }
    // 按三角形质心切块可能把一个顶点的扇形拆成多个不相连的扇区（同一位置在本块
    // 内属于多个扇区 → 捏合非流形顶点）。按"共享含该顶点的边"的连通分量拆分该顶点。
    auto splitSingularVertices = [](PartitionedChunk& chunk) {
        const std::size_t origV = chunk.positions.size();
        const std::size_t triCount = chunk.triangles.size();
        if (origV == 0 || triCount == 0) return;
        const std::vector<std::array<std::uint32_t, 3>> origTriangles =
            chunk.triangles;
        std::map<std::pair<std::uint32_t, std::uint32_t>,
                 std::vector<std::uint32_t>>
            edgeTris;
        for (std::uint32_t ti = 0; ti < static_cast<std::uint32_t>(triCount); ++ti) {
            const auto& t = origTriangles[ti];
            for (int e = 0; e < 3; ++e) {
                std::uint32_t u = t[e];
                std::uint32_t v = t[(e + 1) % 3];
                if (u > v) std::swap(u, v);
                edgeTris[{u, v}].push_back(ti);
            }
        }
        std::vector<std::vector<std::uint32_t>> incident(origV);
        for (std::uint32_t ti = 0; ti < static_cast<std::uint32_t>(triCount); ++ti) {
            const auto& t = origTriangles[ti];
            incident[t[0]].push_back(ti);
            incident[t[1]].push_back(ti);
            incident[t[2]].push_back(ti);
        }
        for (std::size_t v = 0; v < origV; ++v) {
            const auto& tris = incident[v];
            if (tris.size() <= 1) continue;
            std::vector<int> parent(tris.size());
            for (std::size_t k = 0; k < tris.size(); ++k) parent[k] = static_cast<int>(k);
            auto findRoot = [&](int x) {
                while (parent[static_cast<std::size_t>(x)] != x)
                    x = parent[static_cast<std::size_t>(x)];
                return x;
            };
            auto unite = [&](int a, int b) {
                a = findRoot(a);
                b = findRoot(b);
                if (a != b) parent[static_cast<std::size_t>(b)] = a;
            };
            std::unordered_map<std::uint32_t, int> posOfTri;
            posOfTri.reserve(tris.size());
            for (std::size_t k = 0; k < tris.size(); ++k)
                posOfTri[tris[k]] = static_cast<int>(k);
            for (std::size_t k = 0; k < tris.size(); ++k) {
                const auto& t = origTriangles[tris[k]];
                const std::uint32_t vv = static_cast<std::uint32_t>(v);
                std::uint32_t other[2];
                int nOther = 0;
                for (int c = 0; c < 3; ++c) {
                    if (t[c] != vv) other[nOther++] = t[c];
                }
                if (nOther < 2) continue;
                for (int oi = 0; oi < 2; ++oi) {
                    std::uint32_t a = vv;
                    std::uint32_t b = other[oi];
                    if (a > b) std::swap(a, b);
                    const auto it = edgeTris.find({a, b});
                    if (it == edgeTris.end()) continue;
                    for (std::uint32_t t2 : it->second) {
                        if (t2 == tris[k]) continue;
                        const auto pit = posOfTri.find(t2);
                        if (pit != posOfTri.end()) unite(static_cast<int>(k), pit->second);
                    }
                }
            }
            std::map<int, std::uint32_t> compVertex;
            bool anySplit = false;
            for (std::size_t k = 0; k < tris.size(); ++k) {
                const int root = findRoot(static_cast<int>(k));
                auto it = compVertex.find(root);
                if (it == compVertex.end()) {
                    if (compVertex.empty()) {
                        compVertex.emplace(root, static_cast<std::uint32_t>(v));
                    } else {
                        const std::uint32_t nv =
                            static_cast<std::uint32_t>(chunk.positions.size());
                        chunk.positions.push_back(chunk.positions[v]);
                        compVertex.emplace(root, nv);
                        anySplit = true;
                    }
                    it = compVertex.find(root);
                }
                if (it->second == static_cast<std::uint32_t>(v)) continue;
                auto& t = chunk.triangles[tris[k]];
                for (int c = 0; c < 3; ++c) {
                    if (t[c] == static_cast<std::uint32_t>(v)) t[c] = it->second;
                }
            }
            (void)anySplit;
        }
    };
    for (auto& kv : out) splitSingularVertices(kv.second);
    return out;
}

ChunkMesh makeFlatChunkMesh(
    const std::vector<Vec3>& positions,
    const std::vector<std::array<std::uint32_t, 3>>& triangles) {
    ChunkMesh out;
    const std::size_t vCount = positions.size();
    constexpr double kQuant = 1e-6;
    auto q = [kQuant](double v) {
        return static_cast<std::int64_t>(std::llround(v / kQuant));
    };
    struct VertexKey {
        std::int64_t p[3];
        std::int64_t n[3];
        bool operator==(const VertexKey& o) const {
            return p[0] == o.p[0] && p[1] == o.p[1] && p[2] == o.p[2] &&
                   n[0] == o.n[0] && n[1] == o.n[1] && n[2] == o.n[2];
        }
    };
    struct VertexKeyHash {
        std::size_t operator()(const VertexKey& k) const {
            std::uint64_t h = 1469598103934665603ull;
            const std::int64_t values[6] = {k.p[0], k.p[1], k.p[2],
                                            k.n[0], k.n[1], k.n[2]};
            for (std::int64_t v : values) {
                h ^= static_cast<std::uint64_t>(v);
                h *= 1099511628211ull;
            }
            return static_cast<std::size_t>(h);
        }
    };
    std::unordered_map<VertexKey, std::uint32_t, VertexKeyHash> cache;
    auto addVertex = [&](const Vec3& p, const Vec3& n) -> std::uint32_t {
        const VertexKey key{{q(p.x), q(p.y), q(p.z)},
                            {q(n.x), q(n.y), q(n.z)}};
        const auto it = cache.find(key);
        if (it != cache.end()) return it->second;
        const std::uint32_t idx = static_cast<std::uint32_t>(out.vertices.size());
        out.vertices.push_back({static_cast<float>(p.x), static_cast<float>(p.y),
                                static_cast<float>(p.z), static_cast<float>(n.x),
                                static_cast<float>(n.y), static_cast<float>(n.z)});
        cache.emplace(key, idx);
        return idx;
    };

    bool any = false;
    Vec3 lo{};
    Vec3 hi{};
    out.indices.reserve(triangles.size() * 3u);
    for (const auto& t : triangles) {
        if (t[0] >= vCount || t[1] >= vCount || t[2] >= vCount) continue;
        const Vec3& a = positions[t[0]];
        const Vec3& b = positions[t[1]];
        const Vec3& c = positions[t[2]];
        const Vec3 n = (b - a).cross(c - a).normalized();
        if (n.lengthSq() <= 0.0) continue;
        if (!any) {
            lo = hi = a;
            lo = {(std::min)({lo.x, b.x, c.x}), (std::min)({lo.y, b.y, c.y}),
                  (std::min)({lo.z, b.z, c.z})};
            hi = {(std::max)({a.x, b.x, c.x}), (std::max)({a.y, b.y, c.y}),
                  (std::max)({a.z, b.z, c.z})};
            any = true;
        } else {
            lo.x = (std::min)({lo.x, a.x, b.x, c.x});
            lo.y = (std::min)({lo.y, a.y, b.y, c.y});
            lo.z = (std::min)({lo.z, a.z, b.z, c.z});
            hi.x = (std::max)({hi.x, a.x, b.x, c.x});
            hi.y = (std::max)({hi.y, a.y, b.y, c.y});
            hi.z = (std::max)({hi.z, a.z, b.z, c.z});
        }
        out.indices.push_back(addVertex(a, n));
        out.indices.push_back(addVertex(b, n));
        out.indices.push_back(addVertex(c, n));
    }
    out.bounds.min = lo;
    out.bounds.max = hi;
    return out;
}

} // namespace camx::sim::chunk_detail
