#include "Sim/Render/flat_stock_trim.h"
#include "Sim/Chunk/chunk_mapping.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <utility>
#include <vector>

namespace camx::sim {
namespace {

using Polygon = std::vector<Vec3>;
using Segment = std::pair<Vec3, Vec3>;
using Lines = std::vector<Segment>;
struct Face {
    Vec3 a, b, c;
    SurfaceSource source;
};
struct Plane {
    Vec3 normal;
    Vec3 point;
    double distance(Vec3 p) const { return normal.dot(p - point); }
};
constexpr double eps = 1e-8;
bool same(Vec3 a, Vec3 b) { return (a - b).lengthSq() <= eps * eps; }

// 只裁出待去除部分。延长切平面产生的辅助点不进入保留面。
Polygon clip(const Polygon& in, const Plane& plane) {
    Polygon out;
    if (in.empty()) return out;
    auto a = in.back();
    double da = plane.distance(a);
    for (auto b : in) {
        const double db = plane.distance(b);
        if ((da < -eps && db > eps) || (da > eps && db < -eps))
            out.push_back(a + (b - a) * (da / (da - db)));
        if (db >= -eps) out.push_back(b);
        a = b;
        da = db;
    }
    return out;
}

// 共享线段必须组成简单闭环。保留共线节点，避免相邻面出现 T 接点。
bool fill(Lines& edges, Vec3 normal, SurfaceSource source, std::vector<Face>& result) {
    while (!edges.empty()) {
        Polygon loop{edges.back().first, edges.back().second};
        edges.pop_back();
        while (!same(loop.front(), loop.back())) {
            auto found = edges.end();
            for (auto it = edges.begin(); it != edges.end(); ++it) {
                if (!same(it->first, loop.back()) && !same(it->second, loop.back())) continue;
                if (found != edges.end()) return false;
                found = it;
            }
            if (found == edges.end() || loop.size() > 1024) return false;
            loop.push_back(same(found->first, loop.back()) ? found->second : found->first);
            *found = edges.back();
            edges.pop_back();
        }
        loop.pop_back();
        if (loop.size() < 3) return false;
        auto area = [&](Vec3 a, Vec3 b, Vec3 c) {
            return (b - a).cross(c - a).dot(normal);
        };
        double sum = 0;
        for (std::size_t i = 2; i < loop.size(); ++i)
            sum += area(loop.front(), loop[i-1], loop[i]);
        if (sum < 0) std::reverse(loop.begin(), loop.end());
        while (loop.size() >= 3) {
            const auto n = loop.size();
            // 小轮廓优先选形状较好的耳，避免从圆弧一端向另一端扇出细长面。
            // 大轮廓使用首个可用耳，限制实时预览的计算量。
            std::size_t best = n;
            double quality = 0;
            for (std::size_t i = 0; i < n; ++i) {
                const Vec3 a = loop[(i+n-1)%n], b = loop[i], c = loop[(i+1)%n];
                const double twiceArea = area(a,b,c);
                if (twiceArea <= 1e-12) continue;
                const double score = twiceArea / ((a-b).lengthSq() + (b-c).lengthSq() +
                                                   (c-a).lengthSq());
                if (score <= quality) continue;
                bool blocked = false;
                for (auto p : loop) {
                    if (p == a || p == b || p == c) continue;
                    if (area(a,b,p) >= -1e-12 && area(b,c,p) >= -1e-12 &&
                        area(c,a,p) >= -1e-12) {
                        blocked = true;
                        break;
                    }
                }
                if (blocked) continue;
                best = i;
                quality = score;
                if (n > 64) break;
            }
            if (best == n) return false;
            result.push_back({loop[(best+n-1)%n], loop[best], loop[(best+1)%n], source});
            loop.erase(loop.begin() + best);
        }
    }
    return true;
}

// 原三角形的三条边减去被覆盖的区间，再接上同一批切口线段。
bool trimFace(const Face& f, const Polygon& removed, const Plane (&planes)[3],
              Lines (&sections)[3], std::vector<Face>& result) {
    Lines kept;
    const Vec3 v[] = {f.a, f.b, f.c};
    for (int i = 0; i < 3; ++i) {
        const Vec3 a = v[i], b = v[(i+1)%3], ab = b-a;
        const double len = ab.length();
        if (len < eps) return false;
        double lo = len, hi = 0;
        Vec3 first = b, last = a;
        for (auto p : removed) {
            if (ab.cross(p-a).length() > eps * len) continue;
            const double d = (p-a).dot(ab) / len;
            if (d < lo) { lo = d; first = p; }
            if (d > hi) { hi = d; last = p; }
        }
        if (hi <= lo + eps) kept.emplace_back(a,b);
        else {
            if (!same(a,first)) kept.emplace_back(a,first);
            if (!same(b,last)) kept.emplace_back(last,b);
        }
    }
    Vec3 a = removed.back();
    for (auto b : removed) {
        for (int i = 0; i < 3; ++i) {
            if (std::abs(planes[i].distance(a)) > eps ||
                std::abs(planes[i].distance(b)) > eps) continue;
            if (same(a,b)) return false;
            kept.emplace_back(a,b);
            sections[i].emplace_back(a,b);
        }
        a = b;
    }
    const auto source = f.source == SurfaceSource::Machined ? f.source : SurfaceSource::Trimmed;
    return fill(kept, (f.b-f.a).cross(f.c-f.a).normalized(), source, result);
}

// 在最终显示精度下比较替换前后的有向边界。外侧必须一一对应，
// 内部边恰有两个反向半边。仅检查受影响的面，未变动的原网格无需扫描。
using PointKey = std::array<float, 3>;
struct EdgeUse {
    int count = 0;
    int balance = 0;
};
using Boundary = std::map<std::pair<PointKey, PointKey>, EdgeUse>;

bool countEdges(Boundary& edges, const Face& f) {
    auto key = [](Vec3 p) { return PointKey{float(p.x), float(p.y), float(p.z)}; };
    auto a = key(f.c);
    for (auto b : {key(f.a), key(f.b), key(f.c)}) {
        if (a == b) return false;
        auto& e = edges[std::minmax(a, b)];
        e.balance += a < b ? 1 : -1;
        if (++e.count > 2 || std::abs(e.balance) > 1) return false;
        a = b;
    }
    return true;
}

bool subtractPass(std::vector<Face>& faces, const FlatPass& pass) {
    if (!(pass.radius > 0) || pass.start.z != pass.end.z ||
        (pass.end - pass.start).length() <= eps) return false;
    Boundary before, after;
    const auto d = (pass.end - pass.start).normalized();
    const auto length = (pass.end - pass.start).length();
    const Vec3 side{-d.y, d.x, 0};
    const Plane planes[] = {{{0,0,1}, pass.start}, {side, pass.start - side*pass.radius},
                            {-side, pass.start + side*pass.radius}};
    Lines sections[3];
    std::vector<Face> added;
    const auto oldSize = faces.size();
    std::size_t kept = 0;
    for (const auto& f : faces) {
        if (std::max({f.a.z, f.b.z, f.c.z}) <= pass.start.z + eps) {
            faces[kept++] = f;
            continue;
        }
        bool outside = false;
        for (const auto& plane : planes)
            if (std::max({plane.distance(f.a), plane.distance(f.b), plane.distance(f.c)}) < -eps)
                outside = true;
        if (outside) { faces[kept++] = f; continue; }
        Polygon removed{f.a,f.b,f.c};
        for (const auto& plane : planes) removed = clip(removed, plane);
        if (removed.size() < 3) { faces[kept++] = f; continue; }
        double lo = length + pass.radius, hi = -pass.radius;
        for (auto p : removed) {
            const double s = d.dot(p - pass.start);
            lo = std::min(lo,s);
            hi = std::max(hi,s);
        }
        if (hi <= -pass.radius || lo >= length + pass.radius) {
            faces[kept++] = f;
            continue;
        }
        // 只在两端圆帽均离开实体时使用三平面精确解。盲槽交回通用内核。
        if (lo < eps || hi > length - eps) return false;
        if (!countEdges(before, f) || !trimFace(f, removed, planes, sections, added)) return false;
    }
    if (kept == oldSize) return false;
    faces.resize(kept);
    // 槽底与侧壁共享的两条棱，按沿刀路的穿入/穿出顺序成对连接。
    for (int i : {1,2}) {
        Polygon hits;
        for (auto& edge : sections[i]) {
            for (auto p : {edge.first, edge.second})
                if (std::abs(p.z - pass.start.z) <= eps) hits.push_back(p);
        }
        std::sort(hits.begin(), hits.end(), [&](Vec3 a, Vec3 b) { return d.dot(a-b) < 0; });
        if (hits.size() % 2) return false;
        for (std::size_t j = 0; j < hits.size(); j += 2) {
            sections[0].emplace_back(hits[j],hits[j+1]);
            sections[i].emplace_back(hits[j],hits[j+1]);
        }
    }
    for (int i = 0; i < 3; ++i) {
        if (sections[i].size() > 1024 ||
            !fill(sections[i], planes[i].normal, SurfaceSource::Machined, added)) return false;
    }
    for (const auto& f : added)
        if (!countEdges(after, f)) return false;
    for (const auto& [edge, use] : before) {
        if (!use.balance) continue;
        const auto it = after.find(edge);
        if (it == after.end() || it->second.balance != use.balance) return false;
        after.erase(it);
    }
    for (const auto& entry : after)
        if (entry.second.balance) return false;
    faces.insert(faces.end(), added.begin(), added.end());
    return true;
}
} // namespace

bool trimFlatStock(const TriMesh& stock, const std::vector<FlatPass>& passes,
                   Vec3 origin, double size, std::uint64_t version,
                   std::map<ChunkCoord, ChunkMesh>& visible) {
    if (passes.empty() || size <= 0) return false;
    std::vector<Face> faces;
    faces.reserve(stock.triangles.size());
    for (auto t : stock.triangles)
        faces.push_back({stock.vertices[t[0]], stock.vertices[t[1]], stock.vertices[t[2]],
                         SurfaceSource::Original});
    for (const auto& pass : passes)
        if (!subtractPass(faces, pass)) return false;

    std::map<ChunkCoord, ChunkMesh> output;
    for (const auto& f : faces) {
        auto& m = output[worldToChunk((f.a+f.b+f.c)/3., origin, size)];
        const Vec3 n = (f.b-f.a).cross(f.c-f.a).normalized();
        for (auto p : {f.a,f.b,f.c}) {
            if (m.vertices.empty()) m.bounds = {p,p};
            for (int i = 0; i < 3; ++i) {
                m.bounds.min[i] = std::min(m.bounds.min[i], p[i]);
                m.bounds.max[i] = std::max(m.bounds.max[i], p[i]);
            }
            m.indices.push_back(static_cast<std::uint32_t>(m.vertices.size()));
            m.vertices.push_back({float(p.x),float(p.y),float(p.z),float(n.x),float(n.y),float(n.z)});
        }
        m.sources.push_back(f.source);
        m.meshVersion = m.sourceTriDexelVersion = version;
    }
    visible.swap(output);
    return true;
}
} // namespace camx::sim
