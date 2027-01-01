#include "Sim/Collision/collision.h"
#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/NC/nc_program.h"
#include "Sim/Sweep/sweep_roi.h"
#include "Sim/ZMap/zmap_model.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <tuple>
#include <unordered_map>

namespace camx::sim {

std::vector<ToolSection> assemblySections(const CollisionOptions& cfg, int id, double diameter,
                                          double length) {
    const auto it = cfg.assemblies.find(id);
    if (it != cfg.assemblies.end()) return it->second;
    const double r = (cfg.shankDiameter > 0 ? cfg.shankDiameter : diameter) * .5;
    const double h = cfg.holderDiameter * .5, z = length + cfg.shankLength;
    std::vector<ToolSection> out;
    if (cfg.shankLength > 0) out.push_back({ToolPart::Shank, length, z, r, r});
    if (cfg.holderLength > 0) out.push_back({ToolPart::Holder, z, z + cfg.holderLength, h, h});
    return out;
}

TriMesh assemblyMesh(const TriMesh& cutter, const std::vector<ToolSection>& sections) {
    TriMesh mesh = cutter;
    mesh.sources.clear();
    constexpr unsigned n = 64;
    for (const auto& s : sections) {
        const auto i = static_cast<unsigned>(mesh.vertices.size());
        for (unsigned k = 0; k < n; ++k) {
            const double a = k * (2 * kPi / n), x = std::cos(a), y = std::sin(a);
            mesh.vertices.push_back({s.r0 * x, s.r0 * y, s.bottom});
            mesh.vertices.push_back({s.r1 * x, s.r1 * y, s.top});
            const unsigned b = i + 2 * k, c = i + 2 * ((k + 1) % n);
            mesh.triangles.push_back({b, c, c + 1});
            mesh.triangles.push_back({b, c + 1, b + 1});
            if (k && k + 1 < n) {
                mesh.triangles.push_back({i, c, b});
                mesh.triangles.push_back({i + 1, b + 1, c + 1});
            }
        }
    }
    return mesh;
}

namespace {
Aabb emptyBox() { return {{1e100, 1e100, 1e100}, {-1e100, -1e100, -1e100}}; }
void include(Aabb& box, Vec3 p) {
    for (int i = 0; i < 3; ++i) {
        box.min[i] = std::min(box.min[i], p[i]);
        box.max[i] = std::max(box.max[i], p[i]);
    }
}
Aabb expand(Aabb box, double d) {
    const Vec3 v{d, d, d};
    return {box.min - v, box.max + v};
}
Aabb bounds(const ToolSection& s, const ToolPose& p, Vec3 delta) {
    Aabb box = emptyBox();
    for (int k = 0; k < 2; ++k) {
        const Vec3 center = p.tipPosition + p.toolAxis * (k ? s.top : s.bottom);
        Vec3 half;
        for (int i = 0; i < 3; ++i)
            half[i] =
                (k ? s.r1 : s.r0) * std::sqrt(std::max(0., 1 - p.toolAxis[i] * p.toolAxis[i]));
        include(box, center - half);
        include(box, center + half);
        include(box, center - half + delta);
        include(box, center + half + delta);
    }
    return box;
}

struct Vertex {
    Vec3 p; // tool frame
    double t;
};
Vertex between(Vertex a, Vertex b, double u) {
    return {a.p + (b.p - a.p) * u, a.t + (b.t - a.t) * u};
}
struct Polygon {
    Vertex v[8];
    int n = 0;

    void clip(double z, double sign) {
        Polygon out;
        for (int i = 0; i < n; ++i) {
            const auto a = v[i], b = v[(i + 1) % n];
            const bool in = (a.p.z - z) * sign >= 0;
            if (in) out.v[out.n++] = a;
            if (in != ((b.p.z - z) * sign >= 0))
                out.v[out.n++] = between(a, b, (z - a.p.z) / (b.p.z - a.p.z));
        }
        *this = out;
    }
};

double radius(const ToolSection& s, double z) {
    if (s.corner > 0 && z < s.bottom + s.corner) {
        const double u = std::clamp(z - s.bottom, 0., s.corner);
        return s.r0 - s.corner + std::sqrt(u * (2 * s.corner - u));
    }
    return s.r0 + (s.r1 - s.r0) * ((z - s.bottom) / (s.top - s.bottom));
}

// In the translating frame a Dexel interval traces a parallelogram. Clip it
// against the two end planes, then minimize radial clearance on each edge.
// An interior minimum on a conical piece also intersects the axis or an edge.
bool intersect(Polygon poly, const ToolSection& s, double eps, Vertex& hit) {
    const double lo = s.bottom + eps, hi = s.top - eps;
    if (lo >= hi) return false;
    poly.clip(lo, 1);
    poly.clip(hi, -1);
    if (!poly.n) return false;
    auto inside = [&](Vertex v) {
        const double r = radius(s, v.p.z) - eps;
        if (r <= 0 || v.p.x * v.p.x + v.p.y * v.p.y >= r * r) return false;
        hit = v;
        return true;
    };
    for (int i = 0; i < poly.n; ++i) {
        const auto a = poly.v[i], b = poly.v[(i + 1) % poly.n];
        if (inside(a)) return true;
        const Vec3 d = b.p - a.p;
        const double r = radius(s, a.p.z) - eps, dr = radius(s, b.p.z) - eps - r;
        const double q = d.x * d.x + d.y * d.y - dr * dr;
        if (q > 1e-20) {
            const double u = (r * dr - a.p.x * d.x - a.p.y * d.y) / q;
            if (u > 0 && u < 1 && inside(between(a, b, u))) return true;
        }
        if (s.corner > 0 && std::min(a.p.z, b.p.z) < s.bottom + s.corner) {
            auto gap = [&](double u) {
                Vec3 p = a.p + d * u;
                return std::hypot(p.x, p.y) - radius(s, p.z);
            };
            double l = 0, h = 1;
            for (int k = 0; k < 32; ++k) {
                double x = (2 * l + h) / 3, y = (l + 2 * h) / 3;
                if (gap(x) < gap(y))
                    h = y;
                else
                    l = x;
            }
            if (inside(between(a, b, (l + h) * .5))) return true;
        }
    }
    for (int i = 2; i < poly.n; ++i) {
        const auto a = poly.v[0], b = poly.v[i - 1], c = poly.v[i];
        const Vec3 u = b.p - a.p, v = c.p - a.p;
        const double det = u.x * v.y - u.y * v.x;
        if (std::abs(det) < 1e-20) continue;
        const double x = (v.x * a.p.y - v.y * a.p.x) / det, y = (u.y * a.p.x - u.x * a.p.y) / det;
        if (x >= 0 && y >= 0 && x + y <= 1 &&
            inside({a.p + u * x + v * y, a.t + (b.t - a.t) * x + (c.t - a.t) * y}))
            return true;
        // Interior tangency of a planar face with the rounded lower corner.
        if (s.corner > 0) {
            Vec3 n = u.cross(v).normalized();
            if (n.z < 0) n = -n;
            const double r = std::hypot(n.x, n.y);
            if (r < 1e-14) continue;
            const double z = s.bottom + s.corner * (1 - n.z);
            if (z < lo || z > hi) continue;
            const double k = (a.p.dot(n) - n.z * z) / (r * r);
            Vec3 p{n.x * k, n.y * k, z};
            const Vec3 w = p - a.p;
            const double f = (w.x * v.y - w.y * v.x) / det, g = (u.x * w.y - u.y * w.x) / det;
            if (f >= 0 && g >= 0 && f + g <= 1 &&
                inside({p, a.t + (b.t - a.t) * f + (c.t - a.t) * g}))
                return true;
        }
    }
    return false;
}

struct Sweep {
    ToolPose start;
    Vec3 delta;
    Mat4 inv;
    Vec3 d;
    Sweep(const ToolPose& a, Vec3 v)
        : start(a), delta(v), inv(a.toolToWorld.inverseRigid()),
          d(inv.transformPoint(a.tipPosition + v)) {}
    Vec3 world(Vertex v) const { return start.toolToWorld.transformPoint(v.p) + delta * v.t; }

    bool ray(Vec3 a, Vec3 b, const ToolSection& s, double eps, Vertex& hit) const {
        Polygon poly{{{a, 0}, {b, 0}, {b - d, 1}, {a - d, 1}}, 4};
        return intersect(poly, s, eps, hit);
    }

    bool triangle(Vec3 a, Vec3 b, Vec3 c, const ToolSection& s, double eps, Vertex& hit) const {
        a = inv.transformPoint(a);
        b = inv.transformPoint(b);
        c = inv.transformPoint(c);
        if (intersect({{{a, 0}, {b, 0}, {c, 0}}, 3}, s, eps, hit)) return true;
        if (d.lengthSq() < 1e-24) return false;
        if (intersect({{{a - d, 1}, {b - d, 1}, {c - d, 1}}, 3}, s, eps, hit) ||
            ray(a, b, s, eps, hit) || ray(b, c, s, eps, hit) || ray(c, a, s, eps, hit))
            return true;
        // Entire tool inside the triangular prism between the two faces.
        Vec3 p{0, 0, (s.bottom + s.top) * .5};
        Vec3 n = (b - a).cross(c - a);
        if (std::abs(n.dot(d)) < 1e-18) return false;
        double t = n.dot(a - p) / n.dot(d);
        if (t < 0 || t > 1) return false;
        Vec3 x = p + d * t;
        if ((b - a).cross(x - a).dot(n) < 0 || (c - b).cross(x - b).dot(n) < 0 ||
            (a - c).cross(x - c).dot(n) < 0)
            return false;
        hit = {p, t};
        return true;
    }
};

struct Fixture {
    struct Node {
        Aabb box;
        int begin, end, left = -1, right = -1;
    };
    const TriMesh& mesh;
    std::vector<int> order;
    std::vector<Node> nodes;
    bool closed = true;
    explicit Fixture(const TriMesh& m) : mesh(m), order(m.triangles.size()) {
        if (order.empty()) throw std::invalid_argument("夹具网格为空");
        std::iota(order.begin(), order.end(), 0);
        std::map<std::pair<int, int>, int> edges;
        std::map<std::tuple<double, double, double>, int> ids;
        for (auto f : m.triangles) {
            int ix[3];
            for (int k = 0; k < 3; ++k) {
                const Vec3 p = m.vertices.at(f[k]);
                if (!std::isfinite(p.x + p.y + p.z)) throw std::invalid_argument("夹具坐标非法");
                ix[k] = ids.emplace(std::make_tuple(p.x, p.y, p.z), int(ids.size())).first->second;
            }
            for (int k = 0; k < 3; ++k)
                ++edges[std::minmax(ix[k], ix[(k + 1) % 3])];
        }
        for (const auto& e : edges)
            if (e.second != 2) closed = false;
        build(0, int(order.size()));
    }
    int build(int l, int r) {
        Aabb b = emptyBox();
        for (int i = l; i < r; ++i)
            for (auto j : mesh.triangles[order[i]])
                include(b, mesh.vertices[j]);
        const int id = int(nodes.size());
        nodes.push_back({b, l, r});
        if (r - l <= 8) return id;
        Vec3 e = b.extent();
        int k = e.x > e.y ? 0 : 1;
        if (e.z > e[k]) k = 2;
        int mid = (l + r) / 2;
        auto key = [&](int i) {
            auto f = mesh.triangles[i];
            return mesh.vertices[f[0]][k] + mesh.vertices[f[1]][k] + mesh.vertices[f[2]][k];
        };
        std::nth_element(order.begin() + l, order.begin() + mid, order.begin() + r,
                         [&](int a, int c) { return key(a) < key(c); });
        nodes[id].left = build(l, mid);
        nodes[id].right = build(mid, r);
        return id;
    }
    template <class F> void visit(const Aabb& b, const F& fn, int id = 0) const {
        const auto& n = nodes[id];
        if (!n.box.intersects(b)) return;
        if (n.left >= 0) {
            visit(b, fn, n.left);
            visit(b, fn, n.right);
        } else
            for (int i = n.begin; i < n.end; ++i) {
                auto f = mesh.triangles[order[i]];
                fn(mesh.vertices[f[0]], mesh.vertices[f[1]], mesh.vertices[f[2]]);
            }
    }
    bool contains(Vec3 p) const {
        if (!closed || !nodes[0].box.contains(p)) return false;
        std::vector<double> hits;
        visit({p, {p.x, p.y, nodes[0].box.max.z}}, [&](Vec3 a, Vec3 b, Vec3 c) {
            Vec3 u = b - a, v = c - a, w = p - a;
            double det = u.x * v.y - u.y * v.x;
            if (std::abs(det) < 1e-18) return;
            double x = (w.x * v.y - w.y * v.x) / det, y = (u.x * w.y - u.y * w.x) / det;
            if (x >= -1e-10 && y >= -1e-10 && x + y <= 1 + 1e-10) {
                double z = a.z + x * u.z + y * v.z;
                if (z > p.z) hits.push_back(z);
            }
        });
        std::sort(hits.begin(), hits.end());
        int n = 0;
        for (std::size_t i = 0; i < hits.size(); ++i)
            if (!i || hits[i] - hits[i - 1] > 1e-8) ++n;
        return n % 2;
    }
};
} // namespace

// Use the swept solid to restrict the red patch on large planar faces.
// Refine only boundary triangles. Avoid changing the export or material mesh.
void appendContactSurface(TriMesh& out, const TriMesh& mesh, const CollisionEvent& event,
                          double resolution) {
    const double limit = std::max(.1, resolution);
    for (const auto& part : event.sweeps) {
        const Sweep sw(part.start, part.delta);
        auto inside = [&](Vec3 p) {
            Vertex hit;
            p = sw.inv.transformPoint(p);
            return sw.ray(p, p, part.section, 0, hit);
        };
        auto paint = [&](auto&& self, Vec3 a, Vec3 b, Vec3 c, int depth) -> void {
            Aabb box = emptyBox();
            include(box, a);
            include(box, b);
            include(box, c);
            if (!part.box.intersects(box)) return;
            Vertex hit;
            if (!sw.triangle(a, b, c, part.section, 0, hit)) return;
            if (depth < 14 && box.extent().lengthSq() > limit * limit &&
                !(inside(a) && inside(b) && inside(c))) {
                Vec3 ab = (a + b) * .5, bc = (b + c) * .5, ca = (a + c) * .5;
                self(self, a, ab, ca, depth + 1);
                self(self, b, bc, ab, depth + 1);
                self(self, c, ca, bc, depth + 1);
                self(self, ab, bc, ca, depth + 1);
                return;
            }
            const Vec3 bias = (b - a).cross(c - a).normalized() * .012;
            const auto i = static_cast<std::uint32_t>(out.vertices.size());
            out.vertices.push_back(a + bias);
            out.vertices.push_back(b + bias);
            out.vertices.push_back(c + bias);
            out.triangles.push_back({i, i + 1, i + 2});
        };
        for (const auto& f : mesh.triangles)
            paint(paint, mesh.vertices[f[0]], mesh.vertices[f[1]], mesh.vertices[f[2]], 0);
    }
}

struct CollisionDetector::Impl {
    CollisionOptions cfg;
    CollisionReport& report;
    const ZMapModel* z;
    const TriDexelModel* tri;
    Aabb stock;
    std::vector<Fixture> fixtures;
    static constexpr int tile = DexelGrid::kTileSize;
    // A coarse occupancy mask can only become more conservative during
    // stock subtraction. Refresh lazily after local cuts, never on a read.
    std::array<std::unordered_map<std::size_t, std::uint64_t>, 3> occupancy;
    std::vector<double> heights;
    std::uint64_t mask(int axis, double lo, double hi) const {
        const double scale = 64. / std::max(1e-12, stock.max[axis] - stock.min[axis]);
        auto bit = [&](double x) {
            return int(std::clamp((x - stock.min[axis]) * scale, 0., 63.));
        };
        return (~std::uint64_t(0) << bit(lo)) & (~std::uint64_t(0) >> (63 - bit(hi)));
    }
    int columns = 0;
    std::vector<Sweep> prefix;
    std::vector<ToolSection> sections;
    int tool = 0, step = 0;
    std::uint32_t line = 0;
    bool cutting = false;
    std::size_t first = 0;
    double startFraction = 0, span = 1;
    double lastD = 0, lastL = 0, lastR = 0;

    Impl(const CollisionOptions& options, CollisionReport& out, const ZMapModel* zm,
         const TriDexelModel* tm)
        : cfg(options), report(out), z(zm), tri(tm) {
        if (!cfg.enabled) return;
        if (!(cfg.angularError > 0 && cfg.tolerance >= 0) || !cfg.maxPoints)
            throw std::invalid_argument("碰撞公差或采样参数非法");
        stock = z ? z->bounds() : triDexelModelAabb(*tri);
        if (z) {
            columns = (z->nx + tile - 1) / tile;
            heights.assign(columns * ((z->ny + tile - 1) / tile), INFINITY);
        }
        for (const auto& f : cfg.fixtures) {
            if (!f) throw std::invalid_argument("缺少夹具网格");
            fixtures.emplace_back(*f);
            if (!fixtures.back().closed) {
                report.incomplete = true;
                report.warning = "开放夹具仅检测表面相交";
            }
        }
    }

    void begin(int id, std::uint32_t ln, int index, bool cuts, double diameter, double length,
               double corner) {
        if (id != tool || diameter != lastD || length != lastL || corner != lastR) {
            sections = assemblySections(cfg, id, diameter, length);
            for (const auto& s : sections)
                if (!(s.top > s.bottom && s.bottom >= length - 1e-8 && s.r0 > 0 && s.r1 > 0) ||
                    s.part == ToolPart::Cutter)
                    throw std::invalid_argument("刀杆或刀柄参数非法");
            sections.insert(sections.begin(),
                            {ToolPart::Cutter, 0, length, diameter * .5, diameter * .5, corner});
            lastD = diameter;
            lastL = length;
            lastR = corner;
        }
        tool = id;
        step = index;
        line = ln;
        cutting = cuts;
        first = report.events.size();
        prefix.clear();
        ++report.segments;
    }

    void record(const ToolSection& s, int fixture, const Sweep& sweep, Vertex h, Vec3 surface) {
        const auto kind = fixture >= 0                 ? CollisionKind::Fixture
                          : s.part == ToolPart::Cutter ? CollisionKind::StockRapid
                                                       : CollisionKind::StockAssembly;
        auto it = report.events.begin() + first;
        for (; it != report.events.end(); ++it)
            if (it->part == s.part && it->fixture == fixture) break;
        double t = startFraction + span * h.t;
        if (it == report.events.end()) {
            CollisionEvent ev{};
            ev.kind = kind;
            ev.part = s.part;
            ev.fixture = fixture;
            ev.line = line;
            ev.step = step;
            ev.tool = tool;
            ev.fraction = 2;
            ev.stockVersion = z ? z->version : tri->version;
            report.events.push_back(std::move(ev));
            it = report.events.end() - 1;
        }
        if (t < it->fraction && h.t > 0 && sweep.delta.lengthSq() > 1e-16) {
            // Refine entry at the witness, not merely the time of deepest overlap.
            const Vec3 p = h.p + sweep.d * h.t;
            double l = 0, r = h.t;
            for (int j = 0; j < 24; ++j) {
                const double u = (l + r) * .5;
                const Vec3 q = p - sweep.d * u;
                if (q.z >= s.bottom + cfg.tolerance && q.z <= s.top - cfg.tolerance &&
                    std::hypot(q.x, q.y) < radius(s, q.z) - cfg.tolerance)
                    r = u;
                else
                    l = u;
            }
            h = {p - sweep.d * r, r};
            t = startFraction + span * r;
        }
        if (t < it->fraction) {
            it->fraction = t;
            it->pose =
                makeToolPose(sweep.start.tipPosition + sweep.delta * h.t, sweep.start.toolAxis);
        }
        if (it->sweeps.empty() || it->sweeps.back().start.tipPosition != sweep.start.tipPosition ||
            it->sweeps.back().start.toolAxis != sweep.start.toolAxis ||
            it->sweeps.back().section.bottom != s.bottom ||
            it->sweeps.back().delta != sweep.delta) {
            it->sweeps.push_back(
                {sweep.start, sweep.delta, s, bounds(s, sweep.start, sweep.delta)});
        }
        // Deterministic reservoir, so the local tool overlay covers the entire
        // contact instead of the first rows of a large tile.
        ++it->contacts;
        std::size_t slot = it->points.size();
        if (slot >= cfg.maxPoints) {
            std::uint64_t hash = it->contacts * 0x9e3779b97f4a7c15ULL;
            hash = (hash ^ (hash >> 30)) * 0xbf58476d1ce4e5b9ULL;
            slot = (hash ^ (hash >> 27)) % it->contacts;
            if (slot >= cfg.maxPoints) return;
        }
        Vec3 local = h.p;
        const double r = radius(s, local.z), d = std::hypot(local.x, local.y);
        if (local.z - s.bottom < r - d && local.z < (s.bottom + s.top) * .5 && !s.corner)
            local.z = s.bottom;
        else if (s.top - local.z < r - d)
            local.z = s.top;
        else if (d > 1e-12) {
            local.x *= r / d;
            local.y *= r / d;
        } else
            local.z = s.bottom;
        if (slot < it->points.size()) {
            it->points[slot] = surface;
            it->localPoints[slot] = local;
        } else {
            it->points.push_back(surface);
            it->localPoints.push_back(local);
        }
    }

    // Remove an earlier convex cutter sweep only on an ambiguous material ray.
    // The intersection is a single interval. Locate its two ends by bisection.
    bool remaining(Vec3 a, Vec3 b, const Sweep& sw, const ToolSection& s, Vertex& h) {
        const auto& cutter = sections.front();
        if (!sw.ray(a, b, s, cfg.tolerance, h)) return false;
        if (!cutting || (prefix.empty() && sw.d.z >= 0)) return true;
        std::vector<std::pair<Vec3, Vec3>> pieces{{a, b}};
        auto subtract = [&](const Sweep& old) {
            std::vector<std::pair<Vec3, Vec3>> next;
            for (auto ab : pieces) {
                const Vec3 p = ab.first, q = ab.second;
                const Vec3 x = old.inv.transformPoint(sw.start.toolToWorld.transformPoint(p));
                const Vec3 y = old.inv.transformPoint(sw.start.toolToWorld.transformPoint(q));
                Vertex v;
                if (!old.ray(x, y, cutter, 0, v)) {
                    next.push_back(ab);
                    continue;
                }
                const Vec3 u = y - x;
                if (u.lengthSq() < 1e-24) continue;
                const double mid =
                    std::clamp((v.p + old.d * v.t - x).dot(u) / u.lengthSq(), 0., 1.);
                for (double t : {0., 1.}) {
                    Vec3 end = x + u * t;
                    if (old.ray(end, end, cutter, 0, v)) continue;
                    double l = t, r = mid;
                    for (int i = 0; i < 32; ++i) {
                        double f = (l + r) * .5;
                        Vec3 m = x + u * f;
                        if (old.ray(m, m, cutter, 0, v))
                            r = f;
                        else
                            l = f;
                    }
                    if (t == 0)
                        next.emplace_back(p, p + (q - p) * l);
                    else
                        next.emplace_back(p + (q - p) * l, q);
                }
            }
            pieces.swap(next);
        };
        // For negative axial travel every shared material point was reached by
        // the lower cutting part first. For positive travel the order reverses.
        if (sw.d.z < 0) subtract(sw);
        if (!prefix.empty() && !pieces.empty()) {
            const auto p = sw.start.toolToWorld.transformPoint(a),
                       q = sw.start.toolToWorld.transformPoint(b);
            Aabb rayBox = emptyBox();
            include(rayBox, p);
            include(rayBox, q);
            for (auto it = prefix.rbegin(); it != prefix.rend() && !pieces.empty(); ++it)
                if (bounds(cutter, it->start, it->delta).intersects(rayBox)) subtract(*it);
        }
        for (auto ab : pieces)
            if (sw.ray(ab.first, ab.second, s, cfg.tolerance, h)) return true;
        return false;
    }

    void material(const Sweep& sw, const ToolSection& s, Aabb box) {
        const double eps = cfg.tolerance;
        box = stock.intersection(box);
        if (box.empty()) {
            ++report.rejectedBoxes;
            return;
        }
        for (auto axis : kAllAxes) {
            if (z && axis != DexelAxis::Z) continue;
            const auto pr = axisProjection(axis);
            const auto g = tri ? &tri->grid(axis) : nullptr;
            const double x = g ? g->uMin : z->xMin, y = g ? g->vMin : z->yMin;
            const double dx = g ? g->du : z->dx, dy = g ? g->dv : z->dy;
            const int nx = g ? g->uCount : z->nx, ny = g ? g->vCount : z->ny;
            const int u0 = std::max(0, int(std::ceil((box.min[pr.uAxis] - x) / dx - 1e-8)));
            const int u1 = std::min(nx - 1, int(std::floor((box.max[pr.uAxis] - x) / dx + 1e-8)));
            const int v0 = std::max(0, int(std::ceil((box.min[pr.vAxis] - y) / dy - 1e-8)));
            const int v1 = std::min(ny - 1, int(std::floor((box.max[pr.vAxis] - y) / dy + 1e-8)));
            const int k = pr.depthAxis;
            for (int j = v0 / tile; j <= v1 / tile; ++j)
                for (int i = u0 / tile; i <= u1 / tile; ++i) {
                    if (g) {
                        const auto& block = g->tiles[j * g->tilesU + i];
                        if (block.state == DexelGrid::TileState::Empty) continue;
                        if (block.state == DexelGrid::TileState::Mixed) {
                            auto& cache = occupancy[k];
                            auto pos = cache.try_emplace(j * g->tilesU + i, 0);
                            if (pos.second) {
                                for (const auto& ray : block.rays)
                                    for (auto iv : ray)
                                        pos.first->second |= mask(k, iv.begin, iv.end);
                            }
                            if (!(pos.first->second & mask(k, box.min[k], box.max[k]))) continue;
                        }
                        if (block.state == DexelGrid::TileState::Solid &&
                            (block.solid.back().end < box.min[k] ||
                             block.solid.front().begin > box.max[k]))
                            continue;
                    } else {
                        auto& maxZ = heights[j * columns + i];
                        if (std::isinf(maxZ)) {
                            maxZ = z->zBase;
                            for (int v = j * tile; v < std::min(ny, (j + 1) * tile); ++v)
                                for (int u = i * tile; u < std::min(nx, (i + 1) * tile); ++u)
                                    maxZ = std::max(maxZ, z->heightAt(u, v));
                        }
                        if (maxZ < box.min.z) continue;
                    }
                    for (int v = std::max(v0, j * tile); v <= std::min(v1, (j + 1) * tile - 1); ++v)
                        for (int u = std::max(u0, i * tile); u <= std::min(u1, (i + 1) * tile - 1);
                             ++u) {
                            auto test = [&](double lo, double hi) {
                                if (hi <= lo || hi <= box.min[k] || lo >= box.max[k]) return;
                                ++report.testedRays;
                                Vec3 p;
                                p[pr.uAxis] = x + dx * u;
                                p[pr.vAxis] = y + dy * v;
                                p[k] = std::max(lo, box.min[k]);
                                Vec3 q = p;
                                q[k] = std::min(hi, box.max[k]);
                                Vertex h;
                                if (!remaining(sw.inv.transformPoint(p), sw.inv.transformPoint(q),
                                               sw, s, h))
                                    return;
                                Vec3 point = sw.world(h);
                                // Prefer an actual material boundary when it belongs to the sweep.
                                if (std::abs(hi - point[k]) <= std::abs(point[k] - lo) &&
                                    hi <= box.max[k] + eps)
                                    point[k] = hi;
                                else if (lo >= box.min[k] - eps)
                                    point[k] = lo;
                                record(s, -1, sw, h, point);
                            };
                            if (g) {
                                for (auto iv : g->ray(u, v))
                                    test(iv.begin, iv.end);
                            } else
                                test(z->zBase, z->heightAt(u, v));
                        }
                }
        }
    }

    void segment(const ToolPose& a, const ToolPose& b, double f, double w) {
        // The whole assembly is above the workpiece. No interpolation or
        // sampling is needed unless a tall fixture intersects the motion.
        if (a.toolAxis.z == 1 && b.toolAxis.z == 1 && fixtures.empty() &&
            std::min(a.tipPosition.z, b.tipPosition.z) >= stock.max.z) {
            ++report.rejectedBoxes;
            return;
        }
        if (a.toolAxis.z == 1 && b.toolAxis.z == 1 && fixtures.empty() && cutting && w == 1 &&
            std::min(a.tipPosition.z, b.tipPosition.z) + lastL >= stock.max.z) {
            ++report.rejectedBoxes;
            return;
        }
        const auto qa = Quat::fromTwoVectors({0, 0, 1}, a.toolAxis);
        const auto qb = Quat::fromTwoVectors({0, 0, 1}, b.toolAxis);
        subSegment(a.tipPosition, b.tipPosition, qa, qb, f, w, 0);
    }

    void subSegment(Vec3 a, Vec3 b, Quat qa, Quat qb, double f, double w, int depth) {
        const double angle = 2 * std::acos(std::min(1., std::abs(qa.dot(qb))));
        const Vec3 delta = b - a;
        const auto qm = Quat::slerp(qa, qb, .5);
        const auto mid = makeToolPose(a, qm.rotate({0, 0, 1}));
        double error = 0;
        for (const auto& s : sections) {
            double e = 2 * std::hypot(s.top, std::max(s.r0, s.r1)) * std::sin(angle * .25);
            if (e <= cfg.angularError) continue;
            auto box = expand(bounds(s, mid, delta), e);
            if ((!cutting || s.part != ToolPart::Cutter) && stock.intersects(box))
                error = std::max(e, error);
            for (auto& fixture : fixtures)
                if (fixture.nodes[0].box.intersects(box)) error = std::max(e, error);
        }
        if (error > cfg.angularError && depth < 16) {
            const auto center = a + delta * .5;
            subSegment(a, center, qa, qm, f, w * .5, depth + 1);
            subSegment(center, b, qm, qb, f + w * .5, w * .5, depth + 1);
            return;
        }
        if (error > cfg.angularError) report.incomplete = true;
        startFraction = f;
        span = w;
        Sweep sw(mid, delta);
        for (const auto& s : sections) {
            const auto box = bounds(s, mid, delta);
            if (!cutting || s.part != ToolPart::Cutter) material(sw, s, box);
            for (int i = 0; i < int(fixtures.size()); ++i) {
                const auto& fixture = fixtures[i];
                if (!fixture.nodes[0].box.intersects(box)) {
                    ++report.rejectedBoxes;
                    continue;
                }
                bool hit = false;
                fixture.visit(box, [&](Vec3 x, Vec3 y, Vec3 z0) {
                    ++report.testedTriangles;
                    Vertex h;
                    if (sw.triangle(x, y, z0, s, cfg.tolerance, h)) {
                        hit = true;
                        record(s, i, sw, h, sw.world(h));
                    }
                });
                Vertex center{{0, 0, (s.bottom + s.top) * .5}, 0};
                if (!hit && fixture.contains(sw.world(center)))
                    record(s, i, sw, center, sw.world(center));
            }
        }
        if (cutting && bounds(sections.front(), mid, delta).intersects(stock)) prefix.push_back(sw);
    }

    void finish() {
        auto from = report.events.begin() + first;
        std::stable_sort(from, report.events.end(),
                         [](const auto& a, const auto& b) { return a.fraction < b.fraction; });
        if (cfg.firstOnly && from != report.events.end())
            report.events.erase(from + 1, report.events.end());
    }
};

CollisionDetector::CollisionDetector(const CollisionOptions& cfg, CollisionReport& out,
                                     const ZMapModel& m)
    : impl_(std::make_unique<Impl>(cfg, out, &m, nullptr)) {}
CollisionDetector::CollisionDetector(const CollisionOptions& cfg, CollisionReport& out,
                                     const TriDexelModel& m)
    : impl_(std::make_unique<Impl>(cfg, out, nullptr, &m)) {}
CollisionDetector::~CollisionDetector() = default;

void CollisionDetector::check(const ToolPose& a, const ToolPose& b, double diameter, double length,
                              double corner, int tool, std::uint32_t line, int step, bool cutting) {
    auto& d = *impl_;
    if (!d.cfg.enabled || (d.cfg.firstOnly && !d.report.events.empty())) return;
    d.begin(tool, line, step, cutting, diameter, length, corner);
    d.segment(a, b, 0, 1);
    d.finish();
}

void CollisionDetector::checkMove(const NcMove& m, double diameter, double length, double corner,
                                  int step) {
    auto& d = *impl_;
    if (!d.cfg.enabled || (d.cfg.firstOnly && !d.report.events.empty())) return;
    const bool cutting = m.kind != NcMoveKind::Rapid && !m.spindleStopped;
    if (m.kind != NcMoveKind::Arc) {
        check(makeToolPose(m.start, {0, 0, 1}), makeToolPose(m.end, {0, 0, 1}), diameter, length,
              corner, m.tool, m.line, step, cutting);
        return;
    }
    d.begin(m.tool, m.line, step, cutting, diameter, length, corner);
    ArcFlattenOptions opts;
    opts.sagittaTolerance = std::max(1e-5, d.cfg.tolerance * .5);
    if (requiredArcSegments(m, opts) > opts.maxSegments) d.report.incomplete = true;
    const auto points = flattenArc(m, opts);
    const double w = 1. / (points.size() - 1);
    for (std::size_t i = 1; i < points.size(); ++i)
        d.segment(makeToolPose(points[i - 1], {0, 0, 1}), makeToolPose(points[i], {0, 0, 1}),
                  (i - 1) * w, w);
    d.finish();
}

void CollisionDetector::invalidate(const Aabb& box) {
    auto& d = *impl_;
    if (!d.cfg.enabled || box.empty()) return;
    if (d.tri) {
        for (auto axis : kAllAxes) {
            const auto& grid = d.tri->grid(axis);
            auto& cache = d.occupancy[axisProjection(axis).depthAxis];
            if (cache.empty()) continue;
            const auto roi = computeSweepRoi(axis, grid, box, 1e-6);
            for (int j = roi.v0 / Impl::tile; j * Impl::tile < roi.v0 + roi.height; ++j)
                for (int i = roi.u0 / Impl::tile; i * Impl::tile < roi.u0 + roi.width; ++i)
                    cache.erase(j * grid.tilesU + i);
        }
        return;
    }
    auto& z = *d.z;
    const auto b = box.intersection(d.stock);
    if (b.empty()) return;
    for (int j = std::max(0, int((b.min.y - z.yMin) / z.dy) / Impl::tile);
         j <= std::min((z.ny - 1) / Impl::tile, int((b.max.y - z.yMin) / z.dy) / Impl::tile); ++j)
        for (int i = std::max(0, int((b.min.x - z.xMin) / z.dx) / Impl::tile);
             i <= std::min(d.columns - 1, int((b.max.x - z.xMin) / z.dx) / Impl::tile); ++i)
            d.heights[j * d.columns + i] = INFINITY;
}

} // namespace camx::sim
