#include "Sim/Stock/stock_surface_index.h"

#include <algorithm>
#include <cmath>

namespace camx::sim {

namespace {

Vec3 sub(const Vec3& u, const Vec3& v) { return {u.x - v.x, u.y - v.y, u.z - v.z}; }
double dot(const Vec3& u, const Vec3& v) { return u.x * v.x + u.y * v.y + u.z * v.z; }
Vec3 cross(const Vec3& u, const Vec3& v) {
    return {u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x};
}

} // namespace

std::uint64_t StockSurfaceIndex::bucketKey(int ix, int iy, int iz) {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(ix)) << 42) |
           (static_cast<std::uint64_t>(static_cast<std::uint32_t>(iy)) << 21) |
           static_cast<std::uint64_t>(static_cast<std::uint32_t>(iz));
}

double StockSurfaceIndex::defaultTolerance(const TriMesh& mesh) {
    if (mesh.vertices.empty()) return 0.02;
    const Aabb bb = mesh.boundingBox();
    const Vec3 ext = bb.extent();
    const double diag = std::sqrt(ext.x * ext.x + ext.y * ext.y + ext.z * ext.z);
    return std::clamp(std::max(diag * 1.5e-4, 0.02), 0.02, 0.2);
}

double StockSurfaceIndex::pointTriangleDistSq(const Vec3& p, const Vec3& a,
                                               const Vec3& b, const Vec3& c) {
    const Vec3 d = sub(p, closestPointOnTriangle(p, a, b, c));
    return dot(d, d);
}

Vec3 StockSurfaceIndex::closestPointOnTriangle(const Vec3& p, const Vec3& a,
                                               const Vec3& b, const Vec3& c) {
    // Ericson: ClosestPtPointTriangle
    const Vec3 ab = sub(b, a);
    const Vec3 ac = sub(c, a);
    const Vec3 ap = sub(p, a);
    const double d1 = dot(ab, ap);
    const double d2 = dot(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) return a;

    const Vec3 bp = sub(p, b);
    const double d3 = dot(ab, bp);
    const double d4 = dot(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) return b;

    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        const double v = d1 / (d1 - d3);
        return {a.x + ab.x * v, a.y + ab.y * v, a.z + ab.z * v};
    }

    const Vec3 cp = sub(p, c);
    const double d5 = dot(ab, cp);
    const double d6 = dot(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) return c;

    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        const double w = d2 / (d2 - d6);
        return {a.x + ac.x * w, a.y + ac.y * w, a.z + ac.z * w};
    }

    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return {b.x + (c.x - b.x) * w, b.y + (c.y - b.y) * w, b.z + (c.z - b.z) * w};
    }

    const double denom = va + vb + vc;
    if (std::fabs(denom) <= 1e-18) return a;
    const double v = vb / denom;
    const double w = vc / denom;
    return {a.x + ab.x * v + ac.x * w, a.y + ab.y * v + ac.y * w,
            a.z + ab.z * v + ac.z * w};
}

void StockSurfaceIndex::build(const TriMesh& mesh, double tolerance) {
    tris_.clear();
    buckets_.clear();
    tolerance_ = std::max(1e-6, tolerance);
    bounds_ = mesh.boundingBox();
    const Vec3 ext = bounds_.extent();
    const double diag = std::sqrt(ext.x * ext.x + ext.y * ext.y + ext.z * ext.z);
    // 约 bbox/256 的哈希网格，缩小单次查询桶内三角形数量。
    cell_ = std::max(4.0 * tolerance_, diag / 256.0);
    origin_ = bounds_.min;
    tris_.reserve(mesh.triangles.size());

    for (const auto& t : mesh.triangles) {
        const Vec3& a = mesh.vertices[t[0]];
        const Vec3& b = mesh.vertices[t[1]];
        const Vec3& c = mesh.vertices[t[2]];
        const Vec3 n = cross(sub(b, a), sub(c, a));
        const double len = std::sqrt(dot(n, n));
        if (!(len > 1e-18)) continue;
        const Vec3 nn{n.x / len, n.y / len, n.z / len};
        const std::uint32_t idx = static_cast<std::uint32_t>(tris_.size());
        tris_.push_back({a, b, c, nn});

        const double mnx = std::min({a.x, b.x, c.x}) - tolerance_;
        const double mxx = std::max({a.x, b.x, c.x}) + tolerance_;
        const double mny = std::min({a.y, b.y, c.y}) - tolerance_;
        const double mxy = std::max({a.y, b.y, c.y}) + tolerance_;
        const double mnz = std::min({a.z, b.z, c.z}) - tolerance_;
        const double mxz = std::max({a.z, b.z, c.z}) + tolerance_;
        const int x0 = static_cast<int>(std::floor((mnx - origin_.x) / cell_));
        const int x1 = static_cast<int>(std::floor((mxx - origin_.x) / cell_));
        const int y0 = static_cast<int>(std::floor((mny - origin_.y) / cell_));
        const int y1 = static_cast<int>(std::floor((mxy - origin_.y) / cell_));
        const int z0 = static_cast<int>(std::floor((mnz - origin_.z) / cell_));
        const int z1 = static_cast<int>(std::floor((mxz - origin_.z) / cell_));
        for (int iz = z0; iz <= z1; ++iz)
            for (int iy = y0; iy <= y1; ++iy)
                for (int ix = x0; ix <= x1; ++ix)
                    buckets_[bucketKey(ix, iy, iz)].push_back(idx);
    }
}

bool StockSurfaceIndex::onSurface(const Vec3& p, const Vec3& queryNormal) const {
    return onSurface(p, queryNormal, nullptr);
}

bool StockSurfaceIndex::onSurface(const Vec3& p, const Vec3& queryNormal,
                                  Vec3* surfaceNormal) const {
    if (tris_.empty()) return false;
    const int ix = static_cast<int>(std::floor((p.x - origin_.x) / cell_));
    const int iy = static_cast<int>(std::floor((p.y - origin_.y) / cell_));
    const int iz = static_cast<int>(std::floor((p.z - origin_.z) / cell_));
    const auto it = buckets_.find(bucketKey(ix, iy, iz));
    if (it == buckets_.end()) return false;

    const double tol2 = tolerance_ * tolerance_;
    const double qnLen = std::sqrt(dot(queryNormal, queryNormal));
    for (std::uint32_t ti : it->second) {
        const Tri& t = tris_[ti];
        if (pointTriangleDistSq(p, t.a, t.b, t.c) > tol2) continue;
        if (qnLen > 1e-12 && std::fabs(dot(queryNormal, t.n)) < 0.35 * qnLen) continue;
        if (surfaceNormal) *surfaceNormal = t.n;
        return true;
    }
    return false;
}

// 保持扫掠壁面的 XY，在本格高度范围内查找最近的原始表面。
bool StockSurfaceIndex::verticalHit(const Vec3& p, double lo, double hi, double& z) const {
    const int x = int(std::floor((p.x - origin_.x) / cell_));
    const int y = int(std::floor((p.y - origin_.y) / cell_));
    const int last = int(std::floor((hi - origin_.z) / cell_));
    bool found = false;
    for (int k = int(std::floor((lo - origin_.z) / cell_)); k <= last; ++k) {
        const auto bucket = buckets_.find(bucketKey(x, y, k));
        if (bucket == buckets_.end()) continue;
        for (auto id : bucket->second) {
            const auto& t = tris_[id];
            if (std::abs(t.n.z) < 0.25) continue;
            const double h = t.a.z - ((p.x - t.a.x) * t.n.x + (p.y - t.a.y) * t.n.y) / t.n.z;
            if (h < lo || h > hi || (found && std::abs(h - p.z) >= std::abs(z - p.z))) continue;
            if (pointTriangleDistSq({p.x, p.y, h}, t.a, t.b, t.c) > 1e-16) continue;
            z = h;
            found = true;
        }
    }
    return found;
}

bool StockSurfaceIndex::closestPoint(const Vec3& p, Vec3& out, double maxDist) const {
    if (tris_.empty() || !(maxDist > 0.0)) return false;
    const int ix = static_cast<int>(std::floor((p.x - origin_.x) / cell_));
    const int iy = static_cast<int>(std::floor((p.y - origin_.y) / cell_));
    const int iz = static_cast<int>(std::floor((p.z - origin_.z) / cell_));
    // 三角形按 bbox 扩张 tolerance_ 入桶；查询半径覆盖 maxDist 可能触及的相邻桶。
    const int rad = 1 + static_cast<int>(std::floor(maxDist / std::max(cell_, 1e-9)));
    double best2 = maxDist * maxDist;
    bool found = false;
    Vec3 best = p;
    for (int dz = -rad; dz <= rad; ++dz)
        for (int dy = -rad; dy <= rad; ++dy)
            for (int dx = -rad; dx <= rad; ++dx) {
                const auto it = buckets_.find(bucketKey(ix + dx, iy + dy, iz + dz));
                if (it == buckets_.end()) continue;
                for (std::uint32_t ti : it->second) {
                    const Tri& t = tris_[ti];
                    const Vec3 q = closestPointOnTriangle(p, t.a, t.b, t.c);
                    const Vec3 d = sub(p, q);
                    const double d2 = dot(d, d);
                    if (d2 <= best2) {
                        best2 = d2;
                        best = q;
                        found = true;
                    }
                }
            }
    if (!found) return false;
    out = best;
    return true;
}

} // namespace camx::sim
