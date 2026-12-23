#include "Sim/Surface/prism_overlap_resolver.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <tuple>
#include <utility>

namespace camx::sim {
namespace {

struct P2 {
    double x = 0.0, y = 0.0;
};
using Poly = std::vector<P2>;

double cross2(const P2& a, const P2& b, const P2& c) {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

double polygonArea(const Poly& p) {
    if (p.size() < 3) return 0.0;
    double s = 0.0;
    const std::size_t n = p.size();
    for (std::size_t i = 0; i < n; ++i) {
        const P2& a = p[i];
        const P2& b = p[(i + 1) % n];
        s += a.x * b.y - b.x * a.y;
    }
    return 0.5 * s;
}

P2 lineIntersect(const P2& p, const P2& q, const P2& a, const P2& b) {
    const double d1 = cross2(a, b, p);
    const double d2 = cross2(a, b, q);
    const double den = d1 - d2;
    if (std::fabs(den) < 1e-30) return p;
    const double t = d1 / den;
    return {p.x + t * (q.x - p.x), p.y + t * (q.y - p.y)};
}

// Sutherland–Hodgman:保留直线 a→b 的左侧(keepInside)或右侧。
Poly clipHalfPlane(const Poly& in, const P2& a, const P2& b, bool keepInside) {
    Poly out;
    const std::size_t n = in.size();
    if (n == 0) return out;
    out.reserve(n + 1);
    for (std::size_t i = 0; i < n; ++i) {
        const P2& cur = in[i];
        const P2& prev = in[(i + n - 1) % n];
        const double dc = cross2(a, b, cur);
        const double dp = cross2(a, b, prev);
        const bool curIn = keepInside ? dc >= -1e-15 : dc <= 1e-15;
        const bool prevIn = keepInside ? dp >= -1e-15 : dp <= 1e-15;
        if (curIn) {
            if (!prevIn) out.push_back(lineIntersect(prev, cur, a, b));
            out.push_back(cur);
        } else if (prevIn) {
            out.push_back(lineIntersect(prev, cur, a, b));
        }
    }
    return out;
}

// 凸多边形 P \ 凸多边形 B(返回不重叠的凸片段)。
std::vector<Poly> subtractPolygon(const Poly& p, Poly b, double areaEps) {
    std::vector<Poly> pieces;
    if (b.size() < 3) {
        pieces.push_back(p);
        return pieces;
    }
    if (polygonArea(b) < 0.0) std::reverse(b.begin(), b.end());

    Poly cur = p;
    for (std::size_t i = 0; i < b.size(); ++i) {
        const P2& e0 = b[i];
        const P2& e1 = b[(i + 1) % b.size()];
        Poly outside = clipHalfPlane(cur, e0, e1, /*keepInside=*/false);
        if (std::fabs(polygonArea(outside)) > areaEps) pieces.push_back(std::move(outside));
        cur = clipHalfPlane(cur, e0, e1, /*keepInside=*/true);
        if (std::fabs(polygonArea(cur)) <= areaEps) {
            cur.clear();
            break;
        }
    }
    return pieces;
}

struct Face {
    Vec3 a, b, c;
    Vec3 n; // 单位法线
    Vec3 u, v; // 平面内正交基(u × v = n)
    double area = 0.0;
};

Vec3 axisRef(const Vec3& n) {
    const double ax = std::fabs(n.x), ay = std::fabs(n.y), az = std::fabs(n.z);
    if (ax <= ay && ax <= az) return {1.0, 0.0, 0.0};
    if (ay <= az) return {0.0, 1.0, 0.0};
    return {0.0, 0.0, 1.0};
}

P2 to2D(const Vec3& p, const Face& f) {
    const Vec3 d = p - f.a;
    return {d.dot(f.u), d.dot(f.v)};
}

Vec3 from2D(const P2& p, const Face& f) { return f.a + f.u * p.x + f.v * p.y; }

Poly facePoly(const Face& f) { return {to2D(f.a, f), to2D(f.b, f), to2D(f.c, f)}; }

struct BBox2 {
    double minX = 0.0, minY = 0.0, maxX = 0.0, maxY = 0.0;
};

BBox2 bboxOf(const Poly& p) {
    BBox2 b;
    if (p.empty()) return b;
    b.minX = b.maxX = p.front().x;
    b.minY = b.maxY = p.front().y;
    for (const P2& q : p) {
        b.minX = std::min(b.minX, q.x);
        b.maxX = std::max(b.maxX, q.x);
        b.minY = std::min(b.minY, q.y);
        b.maxY = std::max(b.maxY, q.y);
    }
    return b;
}

// 2D 包围盒是否真正重叠(只接触边/点不算,避免相邻 cap 面片走完整多边形差)。
bool bboxOverlap2D(const BBox2& a, const BBox2& b, double eps) {
    const double dx = std::min(a.maxX, b.maxX) - std::max(a.minX, b.minX);
    const double dy = std::min(a.maxY, b.maxY) - std::max(a.minY, b.minY);
    return dx > eps && dy > eps;
}

} // namespace

OverlapResolveResult resolvePrismOverlaps(const std::vector<PrismTriangle>& in,
                                          double coplanarEps, double areaEps) {
    OverlapResolveResult out;
    if (coplanarEps <= 0.0 || areaEps <= 0.0) {
        out.faces = in; // 非法容差:不处理,原样返回
        return out;
    }

    std::vector<Face> faces;
    faces.reserve(in.size());
    std::size_t degenerate = 0;
    for (const PrismTriangle& t : in) {
        Face f;
        f.a = t.a;
        f.b = t.b;
        f.c = t.c;
        const Vec3 cr = (t.b - t.a).cross(t.c - t.a);
        const double len = cr.length();
        if (!(len > 2.0 * areaEps) || !std::isfinite(len)) {
            ++degenerate; // 退化面:丢弃并记录
            continue;
        }
        f.n = cr / len;
        f.u = f.n.cross(axisRef(f.n)).normalized();
        f.v = f.n.cross(f.u).normalized();
        f.area = 0.5 * len;
        faces.push_back(f);
    }

    // 按(量化法线 + 平面偏移)分组:只有同平面面片才可能共面部分重叠。轴对齐 Dexel cap
    // 的法线/偏移是精确值,量化只用于把同一平面归组;相邻但不重叠的面片随后由 2D AABB
    // 快速拒绝,避免每个 Chunk 对都做多边形差。
    using PlaneKey = std::tuple<long long, long long, long long, long long>;
    std::map<PlaneKey, std::vector<std::size_t>> groups;
    for (std::size_t i = 0; i < faces.size(); ++i) {
        const Face& f = faces[i];
        constexpr long long kNormalScale = 1000000; // 1e-6
        constexpr long long kOffsetScale = 10000;   // 1e-4 mm
        const PlaneKey key{std::llround(f.n.x * kNormalScale),
                           std::llround(f.n.y * kNormalScale),
                           std::llround(f.n.z * kNormalScale),
                           std::llround(f.n.dot(f.a) * kOffsetScale)};
        groups[key].push_back(i);
    }

    for (const auto& group : groups) {
        const std::vector<std::size_t>& members = group.second;
        for (std::size_t k = 0; k < members.size(); ++k) {
            const std::size_t i = members[k];
            const Face& fi = faces[i];
            const double originalArea = fi.area;
            std::vector<Poly> polys{facePoly(fi)};
            const BBox2 polyBBox = bboxOf(polys.front());

            for (std::size_t m = 0; m < k && !polys.empty(); ++m) {
                const Face& fj = faces[members[m]];
                const Poly b{to2D(fj.a, fi), to2D(fj.b, fi), to2D(fj.c, fi)};
                const BBox2 bBBox = bboxOf(b);
                if (!bboxOverlap2D(polyBBox, bBBox, areaEps)) continue;

                std::vector<Poly> next;
                for (const Poly& p : polys) {
                    if (std::fabs(polygonArea(p)) <= areaEps) continue;
                    if (!bboxOverlap2D(bboxOf(p), bBBox, areaEps)) {
                        next.push_back(p); // 当前片段与 B 不相交
                        continue;
                    }
                    std::vector<Poly> pieces = subtractPolygon(p, b, areaEps);
                    for (Poly& q : pieces) next.push_back(std::move(q));
                }
                polys.swap(next);
            }

            double outArea = 0.0;
            for (const Poly& p : polys) outArea += std::fabs(polygonArea(p));

            if (outArea <= areaEps) {
                ++out.fullyRemoved;
                continue;
            }
            if (outArea >= originalArea - areaEps) {
                // 未被实际裁剪(或仅被不相交的共面面接触):保留原面,避免无谓三角化。
                out.faces.push_back({fi.a, fi.b, fi.c});
                continue;
            }

            ++out.fragmented;
            for (Poly& p : polys) {
                if (std::fabs(polygonArea(p)) <= areaEps) continue;
                if (polygonArea(p) < 0.0) std::reverse(p.begin(), p.end());
                for (std::size_t t = 1; t + 1 < p.size(); ++t) {
                    Vec3 p0 = from2D(p[0], fi);
                    Vec3 p1 = from2D(p[t], fi);
                    Vec3 p2 = from2D(p[t + 1], fi);
                    const Vec3 cr = (p1 - p0).cross(p2 - p0);
                    if (cr.length() <= 2.0 * areaEps) continue;
                    if (cr.dot(fi.n) < 0.0) std::swap(p1, p2);
                    out.faces.push_back({p0, p1, p2});
                }
            }
        }
    }

    if (degenerate > 0) {
        out.warnings.push_back(std::to_string(degenerate) +
                               " degenerate prism faces dropped before overlap resolve");
    }
    return out;
}

} // namespace camx::sim
