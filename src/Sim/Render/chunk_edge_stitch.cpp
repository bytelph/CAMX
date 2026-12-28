#include "Sim/Render/chunk_edge_stitch.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <set>
#include <utility>
#include <vector>

namespace camx::sim {
namespace {

Vec3 toVec(const MeshVertex& v) { return Vec3{v.px, v.py, v.pz}; }

using PosKey = std::array<long long, 3>;

PosKey posKeyOf(const Vec3& p) {
    constexpr double kQ = 1e-4;
    return {static_cast<long long>(std::llround(p.x / kQ)),
            static_cast<long long>(std::llround(p.y / kQ)),
            static_cast<long long>(std::llround(p.z / kQ))};
}

bool pointOnOpenSegment(const Vec3& p, const Vec3& a, const Vec3& b, double tol) {
    const Vec3 ab = b - a;
    const double l2 = ab.lengthSq();
    if (l2 <= 1e-18) return false;
    const double t = (p - a).dot(ab) / l2;
    if (t <= 1e-6 || t >= 1.0 - 1e-6) return false;
    const Vec3 q = a + ab * t;
    return (p - q).lengthSq() <= tol * tol;
}

// 点是否在三角形内/边界（含边界，用于避免耳切把共线顶点吞掉）。
bool pointInTriangleInclusive(const Vec3& p, const Vec3& a, const Vec3& b,
                              const Vec3& c, const Vec3& n) {
    const double eps = 1e-9;
    const double e0 = (b - a).cross(p - a).dot(n);
    const double e1 = (c - b).cross(p - b).dot(n);
    const double e2 = (a - c).cross(p - c).dot(n);
    return e0 >= -eps && e1 >= -eps && e2 >= -eps;
}

double distToLine(const Vec3& p, const Vec3& a, const Vec3& b) {
    const Vec3 ab = b - a;
    const double l2 = ab.lengthSq();
    if (l2 <= 1e-18) return (p - a).length();
    const double t = (p - a).dot(ab) / l2;
    return (p - (a + ab * t)).length();
}

// 用已有边界顶点（原三角形角点 + 各边插入点）对凸多边形做耳切；不新增内部顶点。
// origEdge[3] 为原三角形三条边，用于禁止把同一条原边上的 3 个顶点切成贴边
// 退化小三角(邻块顶点与简化后的弦仅有亚毫米偏差时会形成这种 sliver)。
template <typename EmitFn>
bool triangulateConvexPolygon(std::vector<Vec3> poly, const Vec3& n,
                              const Vec3 (&origEdgeA)[3], const Vec3 (&origEdgeB)[3],
                              double edgeSliverTol, EmitFn&& emit) {
    std::vector<Vec3> clean;
    clean.reserve(poly.size());
    for (const Vec3& p : poly) {
        if (!clean.empty() && (p - clean.back()).lengthSq() <= 1e-12) continue;
        clean.push_back(p);
    }
    if (clean.size() > 1 && (clean.front() - clean.back()).lengthSq() <= 1e-12)
        clean.pop_back();
    if (clean.size() < 3u) return false;

    std::vector<Vec3> work = std::move(clean);
    std::vector<std::array<Vec3, 3>> out;
    const double areaEps = 1e-10;
    int guard = 0;
    while (work.size() > 3u && guard++ < 1024) {
        bool clipped = false;
        const int m = static_cast<int>(work.size());
        for (int k = 0; k < m; ++k) {
            const Vec3& prev = work[static_cast<std::size_t>((k + m - 1) % m)];
            const Vec3& cur = work[static_cast<std::size_t>(k)];
            const Vec3& next = work[static_cast<std::size_t>((k + 1) % m)];
            const double convex = (cur - prev).cross(next - cur).dot(n);
            if (convex <= areaEps) continue;
            bool alongOrigEdge = false;
            for (int e = 0; e < 3; ++e) {
                if (distToLine(prev, origEdgeA[e], origEdgeB[e]) <= edgeSliverTol &&
                    distToLine(cur, origEdgeA[e], origEdgeB[e]) <= edgeSliverTol &&
                    distToLine(next, origEdgeA[e], origEdgeB[e]) <= edgeSliverTol) {
                    alongOrigEdge = true;
                    break;
                }
            }
            if (alongOrigEdge) continue;
            bool contains = false;
            for (int j = 0; j < m; ++j) {
                if (j == k || j == (k + m - 1) % m || j == (k + 1) % m) continue;
                if (pointInTriangleInclusive(work[static_cast<std::size_t>(j)], prev,
                                             cur, next, n)) {
                    contains = true;
                    break;
                }
            }
            if (contains) continue;
            out.push_back({prev, cur, next});
            work.erase(work.begin() + k);
            clipped = true;
            break;
        }
        if (!clipped) break;
    }
    if (work.size() == 3u) {
        if ((work[1] - work[0]).cross(work[2] - work[0]).dot(n) > areaEps)
            out.push_back({work[0], work[1], work[2]});
    }
    if (out.empty()) return false;
    for (const auto& t : out) emit(t[0], t[1], t[2]);
    return true;
}

struct StitchPointRef {
    Vec3 p;
    double t = 0.0;
};

// 将 extra 中落在本块三角形边内部的顶点插入该边并重新三角化。
// 返回 true 表示网格发生修改并写入 out。
bool stitchMeshWithExtraVertices(const ChunkMesh& orig, std::vector<Vec3> extra,
                                 ChunkMesh& out) {
    if (orig.empty() || orig.indices.size() % 3u != 0u || extra.empty()) return false;
    constexpr double kOnEdgeTol = 1e-4; // mm; 仅接受真正共线的共享边界顶点
    constexpr double kDedupeTol = 1e-4;

    // 限制到本块顶点 bbox 附近并去重，减少后续逐边测试开销。
    Vec3 vmin = toVec(orig.vertices.front());
    Vec3 vmax = vmin;
    for (const MeshVertex& v : orig.vertices) {
        const Vec3 p = toVec(v);
        vmin.x = std::min(vmin.x, p.x);
        vmin.y = std::min(vmin.y, p.y);
        vmin.z = std::min(vmin.z, p.z);
        vmax.x = std::max(vmax.x, p.x);
        vmax.y = std::max(vmax.y, p.y);
        vmax.z = std::max(vmax.z, p.z);
    }
    constexpr double kBoxPad = 1e-3;
    std::vector<Vec3> cand;
    cand.reserve(extra.size());
    for (const Vec3& p : extra) {
        if (p.x < vmin.x - kBoxPad || p.x > vmax.x + kBoxPad ||
            p.y < vmin.y - kBoxPad || p.y > vmax.y + kBoxPad ||
            p.z < vmin.z - kBoxPad || p.z > vmax.z + kBoxPad)
            continue;
        cand.push_back(p);
    }
    if (cand.empty()) return false;
    std::sort(cand.begin(), cand.end(), [](const Vec3& a, const Vec3& b) {
        if (a.x != b.x) return a.x < b.x;
        if (a.y != b.y) return a.y < b.y;
        return a.z < b.z;
    });
    extra.clear();
    extra.reserve(cand.size());
    for (const Vec3& p : cand) {
        if (!extra.empty() && (p - extra.back()).lengthSq() <= kDedupeTol * kDedupeTol)
            continue;
        extra.push_back(p);
    }

    // 仅允许拆分本块的网格边界边(单个三角形邻接)：内部边两侧三角形必须同步
    // 拆分，T 型接缝只可能出现在块表面边界上；避免把邻块近共线点误插进内部边
    // 产生非流形/贴边 sliver。
    std::vector<PosKey> vkey(orig.vertices.size());
    for (std::size_t i = 0; i < orig.vertices.size(); ++i)
        vkey[i] = posKeyOf(toVec(orig.vertices[i]));
    std::map<std::pair<PosKey, PosKey>, int> edgeCount;
    for (std::size_t i = 0; i + 2 < orig.indices.size(); i += 3u) {
        for (int e = 0; e < 3; ++e) {
            PosKey a = vkey[orig.indices[i + static_cast<std::size_t>(e)]];
            PosKey b = vkey[orig.indices[i + static_cast<std::size_t>((e + 1) % 3)]];
            if (a == b) continue;
            if (b < a) std::swap(a, b);
            ++edgeCount[{a, b}];
        }
    }
    std::set<std::pair<PosKey, PosKey>> boundaryEdges;
    for (const auto& ec : edgeCount)
        if (ec.second == 1) boundaryEdges.insert(ec.first);

    ChunkMesh result;
    result.bounds = orig.bounds;
    result.sourceTriDexelVersion = orig.sourceTriDexelVersion;
    result.meshVersion = orig.meshVersion + 1;
    result.stockTile = orig.stockTile;
    result.vertices.reserve(orig.vertices.size() + extra.size() * 2u);
    result.indices.reserve(orig.indices.size() * 2u);
    bool changed = false;

    const auto addVertex = [&](const Vec3& p, const MeshVertex& src) {
        const std::uint32_t idx = static_cast<std::uint32_t>(result.vertices.size());
        result.vertices.push_back({static_cast<float>(p.x), static_cast<float>(p.y),
                                   static_cast<float>(p.z), src.nx, src.ny, src.nz});
        return idx;
    };
    const auto emitTri = [&](const Vec3& p0, const Vec3& p1, const Vec3& p2,
                             const MeshVertex& src) {
        if ((p1 - p0).cross(p2 - p0).lengthSq() <= 1e-20) return;
        result.indices.push_back(addVertex(p0, src));
        result.indices.push_back(addVertex(p1, src));
        result.indices.push_back(addVertex(p2, src));
    };

    for (std::size_t i = 0; i + 2 < orig.indices.size(); i += 3u) {
        const MeshVertex& va = orig.vertices[orig.indices[i]];
        const MeshVertex& vb = orig.vertices[orig.indices[i + 1]];
        const MeshVertex& vc = orig.vertices[orig.indices[i + 2]];
        const Vec3 P[3] = {toVec(va), toVec(vb), toVec(vc)};
        Vec3 n = (P[1] - P[0]).cross(P[2] - P[0]);
        const double nl = n.length();
        if (nl <= 1e-12) continue;
        n = n * (1.0 / nl);

        std::vector<StitchPointRef> edgePts[3];
        for (int e = 0; e < 3; ++e) {
            const Vec3& a = P[e];
            const Vec3& b = P[(e + 1) % 3];
            PosKey ka = posKeyOf(a), kb = posKeyOf(b);
            if (ka == kb) continue;
            if (kb < ka) std::swap(ka, kb);
            if (boundaryEdges.find({ka, kb}) == boundaryEdges.end()) continue;
            const Vec3 ab = b - a;
            const double l2 = ab.lengthSq();
            if (l2 <= 1e-18) continue;
            for (const Vec3& p : extra) {
                if (!pointOnOpenSegment(p, a, b, kOnEdgeTol)) continue;
                const double t = (p - a).dot(ab) / l2;
                bool dup = false;
                for (const StitchPointRef& existing : edgePts[e]) {
                    if (std::fabs(existing.t - t) <= 1e-5 ||
                        (existing.p - p).lengthSq() <= kDedupeTol * kDedupeTol) {
                        dup = true;
                        break;
                    }
                }
                if (!dup) edgePts[e].push_back({p, t});
            }
            std::sort(edgePts[e].begin(), edgePts[e].end(),
                      [](const StitchPointRef& x, const StitchPointRef& y) {
                          return x.t < y.t;
                      });
        }
        const bool anySplit =
            !edgePts[0].empty() || !edgePts[1].empty() || !edgePts[2].empty();
        if (!anySplit) {
            emitTri(P[0], P[1], P[2], va);
            continue;
        }
        changed = true;
        std::vector<Vec3> loop;
        loop.reserve(3u + edgePts[0].size() + edgePts[1].size() + edgePts[2].size());
        for (int e = 0; e < 3; ++e) {
            loop.push_back(P[e]);
            for (const StitchPointRef& p : edgePts[e]) loop.push_back(p.p);
        }
        std::vector<std::array<Vec3, 3>> subTris;
        const Vec3 edgeA[3] = {P[0], P[1], P[2]};
        const Vec3 edgeB[3] = {P[1], P[2], P[0]};
        const bool ok = triangulateConvexPolygon(
            loop, n, edgeA, edgeB, 2.0 * kOnEdgeTol,
            [&](const Vec3& a, const Vec3& b, const Vec3& c) {
                subTris.push_back({a, b, c});
            });
        if (!ok) {
            emitTri(P[0], P[1], P[2], va);
            continue;
        }
        for (const auto& t : subTris) emitTri(t[0], t[1], t[2], va);
    }
    if (!changed) return false;
    out = std::move(result);
    return true;
}

const int kDirs[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0},
                         {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};

double axisOf(const Vec3& p, int axis) {
    return axis == 0 ? p.x : (axis == 1 ? p.y : p.z);
}

// 只收集邻块位于与 target 共享 Chunk 面上的顶点，避免把非共享面的边界点
// 误插入本块外侧边(也显著减少候选数量)。
void appendSharedFaceVertices(const ChunkMesh& neighbor, const ChunkCoord& target,
                              const int d[3], const Vec3& origin, double chunkSize,
                              double tol, std::vector<Vec3>& extra) {
    int axis = 0;
    if (d[1] != 0) axis = 1;
    else if (d[2] != 0) axis = 2;
    const int targetIndex = axis == 0 ? target.x : (axis == 1 ? target.y : target.z);
    const int boundaryIndex = std::max(targetIndex, targetIndex + d[axis]);
    const double plane = axisOf(origin, axis) + boundaryIndex * chunkSize;
    for (const MeshVertex& v : neighbor.vertices) {
        const Vec3 p = toVec(v);
        if (std::fabs(axisOf(p, axis) - plane) <= tol) extra.push_back(p);
    }
}

} // namespace

std::size_t stitchStockChunkBoundaries(std::map<ChunkCoord, ChunkMesh>& visible,
                                       const std::vector<ChunkCoord>& rebuilt,
                                       const Vec3& chunkOrigin, double chunkSize) {
    if (rebuilt.empty() || visible.empty() || !(chunkSize > 0.0)) return 0;

    // 收集需要处理的毛坯块：刚重建块的面相邻毛坯块。
    std::set<ChunkCoord> targets;
    for (const ChunkCoord& c : rebuilt) {
        for (const auto& d : kDirs) {
            const ChunkCoord nb{c.x + d[0], c.y + d[1], c.z + d[2]};
            const auto it = visible.find(nb);
            if (it == visible.end() || it->second.empty()) continue;
            if (it->second.stockTile) targets.insert(nb);
        }
    }
    if (targets.empty()) return 0;

    std::size_t modifiedCount = 0;
    for (const ChunkCoord& key : targets) {
        auto targetIt = visible.find(key);
        if (targetIt == visible.end()) continue;
        std::vector<Vec3> extra;
        for (const auto& d : kDirs) {
            const ChunkCoord nb{key.x + d[0], key.y + d[1], key.z + d[2]};
            const auto it = visible.find(nb);
            if (it == visible.end() || it->second.empty()) continue;
            if (it->second.stockTile) continue;
            appendSharedFaceVertices(it->second, key, d, chunkOrigin, chunkSize,
                                     1e-3, extra);
        }
        if (extra.empty()) continue;
        ChunkMesh out;
        if (stitchMeshWithExtraVertices(targetIt->second, std::move(extra), out)) {
            targetIt->second = std::move(out);
            ++modifiedCount;
        }
    }
    return modifiedCount;
}

std::size_t stitchAllChunkBoundaries(std::map<ChunkCoord, ChunkMesh>& chunks,
                                     const Vec3& chunkOrigin, double chunkSize) {
    if (chunks.empty() || !(chunkSize > 0.0)) return 0;
    std::size_t modifiedCount = 0;
    // 两遍：第一遍产生的新边界顶点来自邻块原有顶点，通常一遍收敛；再补一遍确保
    // 两侧公共细化一致。
    for (int pass = 0; pass < 2; ++pass) {
        std::size_t passChanged = 0;
        for (auto& kv : chunks) {
            if (kv.second.empty()) continue;
            std::vector<Vec3> extra;
            for (const auto& d : kDirs) {
                const ChunkCoord nb{kv.first.x + d[0], kv.first.y + d[1],
                                    kv.first.z + d[2]};
                const auto it = chunks.find(nb);
                if (it == chunks.end() || it->second.empty()) continue;
                appendSharedFaceVertices(it->second, kv.first, d, chunkOrigin,
                                         chunkSize, 1e-3, extra);
            }
            if (extra.empty()) continue;
            ChunkMesh out;
            if (stitchMeshWithExtraVertices(kv.second, std::move(extra), out)) {
                kv.second = std::move(out);
                ++modifiedCount;
                ++passChanged;
            }
        }
        modifiedCount += passChanged;
        if (passChanged == 0) break;
    }
    return modifiedCount;
}

} // namespace camx::sim
