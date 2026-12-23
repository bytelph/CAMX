#include "Sim/ZMap/zmap_surface.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

namespace camx::sim {

namespace {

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
        const std::int64_t vals[6] = {k.p[0], k.p[1], k.p[2], k.n[0], k.n[1], k.n[2]};
        for (std::int64_t v : vals) {
            h ^= static_cast<std::uint64_t>(v);
            h *= 1099511628211ull;
        }
        return static_cast<std::size_t>(h);
    }
};

class Emitter {
public:
    Emitter(const Aabb& domain, const Aabb* chunkBounds, ChunkMesh* chunk, TriMesh* tri)
        : chunkBounds_(chunkBounds), chunk_(chunk), tri_(tri) {
        (void)domain;
    }

    static double axisOf(const Vec3& p, int axis) {
        return axis == 0 ? p.x : (axis == 1 ? p.y : p.z);
    }

    void clipHalfPlane(std::vector<Vec3>& poly, int axis, double value,
                       bool keepGreater) const {
        if (poly.empty()) return;
        const double eps = 1e-9;
        const auto inside = [&](const Vec3& p) {
            const double v = axisOf(p, axis);
            return keepGreater ? (v >= value - eps) : (v <= value + eps);
        };
        std::vector<Vec3> out;
        out.reserve(poly.size() + 1);
        for (std::size_t i = 0; i < poly.size(); ++i) {
            const Vec3& a = poly[i];
            const Vec3& b = poly[(i + 1) % poly.size()];
            const bool ain = inside(a);
            const bool bin = inside(b);
            if (ain) out.push_back(a);
            if (ain != bin) {
                const double va = axisOf(a, axis);
                const double vb = axisOf(b, axis);
                const double denom = vb - va;
                if (std::fabs(denom) > 1e-18) {
                    const double t = (value - va) / denom;
                    Vec3 p = a + (b - a) * t;
                    if (axis == 0) p.x = value;
                    else if (axis == 1) p.y = value;
                    else p.z = value;
                    out.push_back(p);
                }
            }
        }
        poly.swap(out);
    }

    void writeTri(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& n) {
        if ((b - a).cross(c - a).lengthSq() <= 1e-24) return;
        if (tri_ != nullptr) {
            const std::uint32_t base = static_cast<std::uint32_t>(tri_->vertices.size());
            tri_->vertices.push_back(a);
            tri_->vertices.push_back(b);
            tri_->vertices.push_back(c);
            tri_->triangles.push_back({base, base + 1, base + 2});
        }
        if (chunk_ != nullptr) {
            const auto addVertex = [&](const Vec3& p) -> std::uint32_t {
                auto q = [](double v) {
                    constexpr double kQuant = 1e-6;
                    return static_cast<std::int64_t>(std::llround(v / kQuant));
                };
                VertexKey key{{q(p.x), q(p.y), q(p.z)}, {q(n.x), q(n.y), q(n.z)}};
                const auto it = cache_.find(key);
                if (it != cache_.end()) return it->second;
                const std::uint32_t idx = static_cast<std::uint32_t>(chunk_->vertices.size());
                chunk_->vertices.push_back({static_cast<float>(p.x), static_cast<float>(p.y),
                                            static_cast<float>(p.z), static_cast<float>(n.x),
                                            static_cast<float>(n.y), static_cast<float>(n.z)});
                cache_.emplace(key, idx);
                return idx;
            };
            chunk_->indices.push_back(addVertex(a));
            chunk_->indices.push_back(addVertex(b));
            chunk_->indices.push_back(addVertex(c));
        }
    }

    void emitTri(const Vec3& a, const Vec3& b, const Vec3& c) {
        const Vec3 nRaw = (b - a).cross(c - a);
        if (nRaw.lengthSq() <= 1e-24) return;
        const Vec3 n = nRaw.normalized();
        if (chunkBounds_ != nullptr) {
            // 严格裁剪到 Chunk 正方形范围：相邻 Chunk 共享同一条直边界，
            // 每块几何互不侵入，避免质心归属产生锯齿边界/平行细条。
            std::vector<Vec3> poly{a, b, c};
            clipHalfPlane(poly, 0, chunkBounds_->min.x, true);
            clipHalfPlane(poly, 0, chunkBounds_->max.x, false);
            clipHalfPlane(poly, 1, chunkBounds_->min.y, true);
            clipHalfPlane(poly, 1, chunkBounds_->max.y, false);
            if (poly.size() < 3) return;
            for (std::size_t t = 1; t + 1 < poly.size(); ++t)
                writeTri(poly[0], poly[t], poly[t + 1], n);
            return;
        }
        writeTri(a, b, c, n);
    }

    void emitQuad(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d,
                  const Vec3& desiredOut) {
        const Vec3 n = (b - a).cross(c - a);
        if (n.dot(desiredOut) < 0.0) {
            emitTri(a, d, c);
            emitTri(a, c, b);
        } else {
            emitTri(a, b, c);
            emitTri(a, c, d);
        }
    }

private:
    const Aabb* chunkBounds_ = nullptr;
    ChunkMesh* chunk_ = nullptr;
    TriMesh* tri_ = nullptr;
    std::unordered_map<VertexKey, std::uint32_t, VertexKeyHash> cache_;
};

void emitZMapSurface(const ZMapModel& m, const Aabb& domain, const Aabb* chunkBounds,
                     ChunkMesh* chunk, TriMesh* tri) {
    if (!m.valid() || m.nx < 1 || m.ny < 1) return;
    Emitter out(domain, chunkBounds, chunk, tri);

    const double x0 = m.xMin;
    const double y0 = m.yMin;
    const double dx = m.dx;
    const double dy = m.dy;
    const double zb = m.zBase;

    auto node = [&](int i, int j) -> Vec3 {
        return Vec3{x0 + static_cast<double>(i) * dx, y0 + static_cast<double>(j) * dy,
                    m.height[static_cast<std::size_t>(j) * m.nx + i]};
    };

    // 顶面 + 底面。普通缓坡单元用两个三角面片；出现显著高度台阶（如立铣刀竖直槽壁）
    // 的单元用类似 marching squares 的台阶重建：高/低两个平台 + 中值等值线处的竖直壁，
    // 避免把 1 格宽的高度跳变画成满圈斜三角锯齿（圆柱壁的条纹凸起）。
    const double cellMin = std::min(dx, dy);
    for (int j = 0; j + 1 < m.ny; ++j) {
        for (int i = 0; i + 1 < m.nx; ++i) {
            const Vec3 p[4] = {node(i, j), node(i + 1, j), node(i + 1, j + 1),
                               node(i, j + 1)}; // CCW: p00,p10,p11,p01
            const double h[4] = {p[0].z, p[1].z, p[2].z, p[3].z};

            if (chunk == nullptr) {
                // 整模型表面保留逐单元底面；Chunk 显示网格在循环后统一生成
                // 每块 2 三角形的毛坯底面（底面不会被 Z-MAP 切削，无需密集网格）。
                const Vec3 b[4] = {{p[0].x, p[0].y, zb},
                                   {p[1].x, p[1].y, zb},
                                   {p[2].x, p[2].y, zb},
                                   {p[3].x, p[3].y, zb}};
                out.emitQuad(b[0], b[1], b[2], b[3], Vec3{0.0, 0.0, -1.0});
            }

            double sorted[4] = {h[0], h[1], h[2], h[3]};
            std::sort(sorted, sorted + 4);
            const double range = sorted[3] - sorted[0];
            int split = 1;
            double maxGap = sorted[1] - sorted[0];
            for (int k = 2; k < 4; ++k) {
                const double gap = sorted[k] - sorted[k - 1];
                if (gap > maxGap) {
                    maxGap = gap;
                    split = k;
                }
            }
            const bool sharpStep = range > 1e-9 && maxGap >= 0.6 * range &&
                                   maxGap >= 0.5 * cellMin;
            if (!sharpStep) {
                out.emitQuad(p[0], p[1], p[2], p[3], Vec3{0.0, 0.0, 1.0});
                continue;
            }

            const double splitVal = 0.5 * (sorted[split - 1] + sorted[split]);
            int sign[4];
            for (int k = 0; k < 4; ++k) sign[k] = h[k] > splitVal ? 1 : 0;

            struct Crossing {
                bool exists = false;
                Vec3 lowP;
                Vec3 highP;
            };
            Crossing cr[4];
            int crossingCount = 0;
            for (int k = 0; k < 4; ++k) {
                const int nk = (k + 1) % 4;
                if (sign[k] == sign[nk]) continue;
                const Vec3& a = p[k];
                const Vec3& c = p[nk];
                const Vec3 mid{(a.x + c.x) * 0.5, (a.y + c.y) * 0.5, 0.0};
                const double zLow = sign[k] == 0 ? h[k] : h[nk];
                const double zHigh = sign[k] == 1 ? h[k] : h[nk];
                cr[k].exists = true;
                cr[k].lowP = Vec3{mid.x, mid.y, zLow};
                cr[k].highP = Vec3{mid.x, mid.y, zHigh};
                ++crossingCount;
            }
            if (crossingCount == 0) {
                out.emitQuad(p[0], p[1], p[2], p[3], Vec3{0.0, 0.0, 1.0});
                continue;
            }

            struct PolyV {
                Vec3 p;
                int edge = -1; // >=0 表示等值线交点（对应 cell 边号）
            };
            bool wallDone[4][4] = {};
            auto rPoint = [&](int edge, int region) {
                return region == 1 ? cr[edge].highP : cr[edge].lowP;
            };
            auto emitPolygon = [&](const std::vector<PolyV>& poly, int region) {
                if (poly.size() < 3) return;
                for (std::size_t t = 1; t + 1 < poly.size(); ++t)
                    out.emitTri(poly[0].p, poly[t].p, poly[t + 1].p);
                for (std::size_t t = 0; t < poly.size(); ++t) {
                    const PolyV& va = poly[t];
                    const PolyV& vb = poly[(t + 1) % poly.size()];
                    if (va.edge < 0 || vb.edge < 0 || va.edge == vb.edge) continue;
                    const int e1 = std::min(va.edge, vb.edge);
                    const int e2 = std::max(va.edge, vb.edge);
                    if (wallDone[e1][e2]) continue;
                    wallDone[e1][e2] = true;
                    const double ex = vb.p.x - va.p.x;
                    const double ey = vb.p.y - va.p.y;
                    // high 区域多边形逆时针边界的右侧指向低侧（空气侧）；
                    // low 区域边界取其左侧，二者都给出实体外法向。
                    const Vec3 desired = region == 1 ? Vec3{ey, -ex, 0.0}
                                                     : Vec3{-ey, ex, 0.0};
                    out.emitQuad(cr[e1].lowP, cr[e2].lowP, cr[e2].highP,
                                 cr[e1].highP, desired);
                }
            };

            const bool checker = crossingCount == 4;
            const bool centerHigh = 0.25 * (h[0] + h[1] + h[2] + h[3]) > splitVal;

            for (int region = 0; region <= 1; ++region) {
                if (checker && region != (centerHigh ? 1 : 0)) {
                    // 对角鞍点：未连通的一侧拆成各自角点三角片。
                    for (int k = 0; k < 4; ++k) {
                        if (sign[k] != region) continue;
                        const int ein = (k + 3) % 4;
                        const int eout = k;
                        if (!cr[ein].exists || !cr[eout].exists) continue;
                        const std::vector<PolyV> triPoly = {
                            {rPoint(ein, region), ein},
                            {p[k], -1},
                            {rPoint(eout, region), eout}};
                        emitPolygon(triPoly, region);
                    }
                    continue;
                }
                std::vector<PolyV> poly;
                for (int k = 0; k < 4; ++k) {
                    if (sign[k] == region) poly.push_back({p[k], -1});
                    if (cr[k].exists) poly.push_back({rPoint(k, region), k});
                }
                emitPolygon(poly, region);
            }
        }
    }

    if (chunk != nullptr && chunkBounds != nullptr) {
        // Chunk 底面：取 Chunk 正方形与毛坯范围的交集，固定为 2 个三角形，
        // 不受顶面切削复杂度/简化回退影响。
        const double bx0 = std::max(chunkBounds->min.x, domain.min.x);
        const double bx1 = std::min(chunkBounds->max.x, domain.max.x);
        const double by0 = std::max(chunkBounds->min.y, domain.min.y);
        const double by1 = std::min(chunkBounds->max.y, domain.max.y);
        if (bx1 > bx0 + 1e-12 && by1 > by0 + 1e-12) {
            out.emitQuad({bx0, by0, zb}, {bx1, by0, zb}, {bx1, by1, zb},
                         {bx0, by1, zb}, Vec3{0.0, 0.0, -1.0});
        }
    }

    // 仅在子网格触及毛坯外边界时生成外边界墙（内部 chunk 的 halo 边界不是毛坯边界）。
    auto closeTo = [](double a, double b) { return std::fabs(a - b) <= 1e-7; };
    const double gx0 = x0;
    const double gx1 = x0 + static_cast<double>(m.nx - 1) * dx;
    const double gy0 = y0;
    const double gy1 = y0 + static_cast<double>(m.ny - 1) * dy;

    if (closeTo(gx0, domain.min.x)) {
        for (int j = 0; j + 1 < m.ny; ++j) {
            const Vec3 t0 = node(0, j);
            const Vec3 t1 = node(0, j + 1);
            const Vec3 b0{t0.x, t0.y, zb};
            const Vec3 b1{t1.x, t1.y, zb};
            out.emitQuad(b0, b1, t1, t0, Vec3{-1.0, 0.0, 0.0});
        }
    }
    if (closeTo(gx1, domain.max.x)) {
        const int i = m.nx - 1;
        for (int j = 0; j + 1 < m.ny; ++j) {
            const Vec3 t0 = node(i, j);
            const Vec3 t1 = node(i, j + 1);
            const Vec3 b0{t0.x, t0.y, zb};
            const Vec3 b1{t1.x, t1.y, zb};
            out.emitQuad(b0, b1, t1, t0, Vec3{1.0, 0.0, 0.0});
        }
    }
    if (closeTo(gy0, domain.min.y)) {
        for (int i = 0; i + 1 < m.nx; ++i) {
            const Vec3 t0 = node(i, 0);
            const Vec3 t1 = node(i + 1, 0);
            const Vec3 b0{t0.x, t0.y, zb};
            const Vec3 b1{t1.x, t1.y, zb};
            out.emitQuad(b0, b1, t1, t0, Vec3{0.0, -1.0, 0.0});
        }
    }
    if (closeTo(gy1, domain.max.y)) {
        const int j = m.ny - 1;
        for (int i = 0; i + 1 < m.nx; ++i) {
            const Vec3 t0 = node(i, j);
            const Vec3 t1 = node(i + 1, j);
            const Vec3 b0{t0.x, t0.y, zb};
            const Vec3 b1{t1.x, t1.y, zb};
            out.emitQuad(b0, b1, t1, t0, Vec3{0.0, 1.0, 0.0});
        }
    }
}

} // namespace

ChunkMesh buildZMapChunkMesh(const ChunkSnapshot& snap) {
    ChunkMesh out;
    out.sourceTriDexelVersion = snap.sourceVersion;
    out.meshVersion = snap.sourceVersion;
    out.bounds = snap.chunkWorldBounds;
    if (snap.kind != ChunkSnapshotKind::ZMap || !snap.zmap.valid()) return out;
    emitZMapSurface(snap.zmap, snap.sourceModelBounds, &snap.chunkWorldBounds, &out,
                    nullptr);
    return out;
}

TriMesh buildZMapSurfaceMesh(const ZMapModel& model) {
    TriMesh out;
    if (!model.valid()) return out;
    emitZMapSurface(model, model.bounds(), nullptr, nullptr, &out);
    return out;
}

} // namespace camx::sim
