#include "Sim/Render/local_stock_trim.h"
#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Common/task_pool.h"
#include <algorithm>
#include <cmath>

namespace camx::sim {
StockChunks originalStockChunks(const TriMesh& mesh, Vec3 origin, double size,
                                std::uint64_t version) {
    StockChunks output;
    for (std::size_t i = 0; i < mesh.triangles.size(); ++i) {
        const auto f = mesh.triangles[i];
        if (f[0] == f[1] || f[1] == f[2] || f[2] == f[0]) continue;
        const Vec3 a = mesh.vertices[f[0]], b = mesh.vertices[f[1]], c = mesh.vertices[f[2]];
        auto& m = output[worldToChunk((a + b + c) / 3., origin, size)];
        const Vec3 n = (b - a).cross(c - a).normalized();
        for (auto p : {a, b, c}) {
            if (m.vertices.empty()) m.bounds = {p, p};
            for (int j = 0; j < 3; ++j) {
                m.bounds.min[j] = std::min(m.bounds.min[j], p[j]);
                m.bounds.max[j] = std::max(m.bounds.max[j], p[j]);
            }
            m.indices.push_back(std::uint32_t(m.vertices.size()));
            m.vertices.push_back(
                {float(p.x), float(p.y), float(p.z), float(n.x), float(n.y), float(n.z)});
        }
        m.sources.push_back(mesh.sources.size() == mesh.triangles.size() ? mesh.sources[i]
                                                                         : SurfaceSource::Original);
        m.meshVersion = m.sourceTriDexelVersion = version;
    }
    return output;
}

void LocalStockTrim::add(const ToolPose& a, const ToolPose& b, double diameter, double corner,
                         double length) {
    if (disabled_) return;
    Stroke s{a.tipPosition, b.tipPosition - a.tipPosition,
             a.toolAxis,    b.toolAxis - a.toolAxis,
             diameter * .5, corner,
             length};
    if (a.toolAxis.dot(b.toolAxis) < .95 ||
        !(diameter > 0 && length > 0 && corner >= 0 && corner <= s.radius + 1e-9)) {
        disabled_ = true;
        return;
    }
    // Conservative bounds include interpolation of normalized axes and a
    // guard band for the envelope. Only invalidate overlapping sweeps.
    Patch next;
    next.bounds = {s.p, s.p};
    for (int i = 0; i < 3; ++i) {
        double pad = 1.5 * s.radius + s.length * s.delta.lengthSq();
        double u = s.p[i] + s.axis[i] * length, v = b.tipPosition[i] + b.toolAxis[i] * length;
        next.bounds.min[i] = std::min({s.p[i], b.tipPosition[i], u, v}) - pad;
        next.bounds.max[i] = std::max({s.p[i], b.tipPosition[i], u, v}) + pad;
    }
    for (std::size_t i = 0; i < patches_.size();) {
        auto& p = patches_[i];
        if (!next.bounds.intersects(p.bounds)) {
            ++i;
            continue;
        }
        for (int j = 0; j < 3; ++j) {
            next.bounds.min[j] = std::min(next.bounds.min[j], p.bounds.min[j]);
            next.bounds.max[j] = std::max(next.bounds.max[j], p.bounds.max[j]);
        }
        if (next.strokes.empty())
            next.strokes.swap(p.strokes);
        else
            next.strokes.insert(next.strokes.end(), p.strokes.begin(), p.strokes.end());
        patches_.erase(patches_.begin() + i);
        i = 0;
    }
    auto& strokes = next.strokes;
    if (!strokes.empty()) {
        auto& prev = strokes.back();
        if ((prev.p + prev.d - s.p).lengthSq() < 1e-18 && prev.radius == s.radius &&
            prev.corner == s.corner && prev.length == s.length && prev.axis == s.axis &&
            prev.delta == Vec3{} && s.delta == Vec3{} && prev.d.dot(s.d) > 0 &&
            prev.d.normalized().cross(s.d).length() < 1e-8) {
            prev.d = b.tipPosition - prev.p;
            patches_.push_back(std::move(next));
            return;
        }
    }
    if (++count_ > 4096 || patches_.size() >= 128)
        disabled_ = true;
    else {
        strokes.push_back(s);
        patches_.push_back(std::move(next));
    }
}

#ifdef CAMX_HAS_CGAL
TriMesh profilePrism(const std::vector<LocalStockTrim::Stroke>&, double, double);
TriMesh terraceSweep(const std::vector<LocalStockTrim::Stroke>&, double);
TriMesh finishSweep(const std::vector<LocalStockTrim::Stroke>&, double);
bool subtractLocalSweep(const TriMesh&, const TriMesh&, TriMesh&);
namespace {
using Stroke = LocalStockTrim::Stroke;
using Id = std::uint32_t;

// Exact profile rings on straight transverse passes, including both blind ends.
TriMesh capsule(const Stroke& s) {
    TriMesh m;
    const Vec3 x = s.d.normalized(), y = s.axis.cross(x);
    const int count = std::clamp(int(std::ceil(16 * std::sqrt(s.radius))), 20, 96);
    const int rows = s.corner > 0 ? (count + 1) / 2 : 0;
    constexpr double pi = 3.141592653589793;
    std::vector<Id> last;
    for (int k = 0; k <= rows + 1; ++k) {
        const double angle = rows ? pi * .5 * std::min(k, rows) / rows : 0;
        const double r = s.radius - s.corner + s.corner * std::sin(angle);
        const double z = k > rows ? s.length : s.corner * (1 - std::cos(angle));
        std::vector<Id> ring;
        for (int end = 0; end < 2; ++end)
            for (int i = 0; i <= count; ++i) {
                const double phi = pi * (double(i) / count + end - .5);
                if (i && r <= 1e-10)
                    ring.push_back(ring.back());
                else {
                    ring.push_back(Id(m.vertices.size()));
                    m.vertices.push_back(s.p + s.d * (1 - end) + s.axis * z +
                                         (x * std::cos(phi) + y * std::sin(phi)) * r);
                }
            }
        if (k == rows + 1 || (!k && r > 1e-10)) {
            Id center = Id(m.vertices.size());
            m.vertices.push_back(s.p + s.d * .5 + s.axis * z);
            for (Id i = 0; i < ring.size(); ++i) {
                Id j = (i + 1) % ring.size();
                m.triangles.push_back({center, ring[k ? i : j], ring[k ? j : i]});
            }
        }
        if (k)
            for (Id i = 0; i < ring.size(); ++i) {
                Id j = (i + 1) % ring.size();
                if (last[i] != last[j]) m.triangles.push_back({last[i], last[j], ring[j]});
                m.triangles.push_back({last[i], ring[j], ring[i]});
            }
        last.swap(ring);
    }
    return m;
}

double distanceToStroke(const Stroke& s, Vec3 p) {
    const Vec3 v = p - s.p;
    auto at = [&](double t) {
        const Vec3 axis = (s.axis + s.delta * t).normalized(), q = v - s.d * t;
        const double z = q.dot(axis);
        const double a = (q - axis * z).length() - s.radius + s.corner, b = s.corner - z;
        const double outside = a > 0 && b > 0 ? std::sqrt(a * a + b * b) : std::max(a, b);
        return std::max(z - s.length, outside - s.corner);
    };
    if (s.delta == Vec3{} && std::abs(s.d.dot(s.axis)) < 1e-10)
        return at(std::clamp(v.dot(s.d) / std::max(1e-20, s.d.lengthSq()), 0., 1.));
    double l = 0, h = 1;
    constexpr double ratio = .618033988749895;
    double a = 1 - ratio, b = ratio, da = at(a), db = at(b);
    for (int k = 0; k < 12; ++k) {
        if (da < db) {
            h = b;
            b = a;
            db = da;
            a = h - ratio * (h - l);
            da = at(a);
        } else {
            l = a;
            a = b;
            da = db;
            b = l + ratio * (h - l);
            db = at(b);
        }
    }
    return std::min({at(0), at(1), at((l + h) * .5)});
}

// Between two consecutive flute endpoints the XY section of a vertical
// flat cutter is constant. One slice per interval also covers partial layers
// during playback, without a grid proportional to flute length / step.
bool sampleLevels(const std::vector<Stroke>& strokes, const Aabb& stock, double h, Vec3 base,
                  int* n, int pitch, std::vector<double>& field, std::vector<double>& levels) {
    struct Span {
        double lo, hi;
    };
    std::vector<Span> spans;
    for (auto& s : strokes) {
        const double lo = std::max(stock.min.z - 2 * h, s.p.z + std::min(0., s.d.z));
        const double hi = std::min(stock.max.z + 2 * h, s.p.z + std::max(0., s.d.z) + s.length);
        if (!(hi > lo)) return false;
        spans.push_back({lo, hi});
        levels.push_back(lo);
        levels.push_back(hi);
    }
    std::sort(levels.begin(), levels.end());
    levels.erase(
        std::unique(levels.begin(), levels.end(), [](double a, double b) { return b - a < 1e-9; }),
        levels.end());
    n[2] = int(levels.size()) + 1;
    if (n[2] < 3 || n[2] > 600000 / pitch) return false;
    field.assign(pitch * n[2], 3 * h);
    int budget = 9000000;
    for (std::size_t i = 0; i < spans.size(); ++i) {
        auto& s = strokes[i];
        int lo[2], hi[2];
        for (int a : {0, 1}) {
            double q = s.p[a] - base[a], pad = s.radius + 2 * h;
            lo[a] = std::max(1, int((q + std::min(0., s.d[a]) - pad) / h));
            hi[a] = std::min(n[a] - 2, 1 + int((q + std::max(0., s.d[a]) + pad) / h));
        }
        const int first = int(std::lower_bound(levels.begin(), levels.end(), spans[i].lo - 1e-9) -
                              levels.begin()) +
                          1;
        const int last = int(std::lower_bound(levels.begin(), levels.end(), spans[i].hi - 1e-9) -
                             levels.begin());
        if (first > last || last >= n[2] - 1) return false;
        budget -= (hi[0] - lo[0] + 1) * (hi[1] - lo[1] + 1) * (last - first + 1);
        if (budget < 0) return false;
        Vec3 d{s.d.x, s.d.y, 0};
        double inv = 1. / std::max(1e-20, d.lengthSq());
        for (int y = lo[1]; y <= hi[1]; ++y)
            for (int x = lo[0]; x <= hi[0]; ++x) {
                Vec3 q{base.x + x * h - s.p.x, base.y + y * h - s.p.y, 0};
                double dist = (q - d * std::clamp(q.dot(d) * inv, 0., 1.)).length() - s.radius;
                for (int z = first; z <= last; ++z) {
                    auto& v = field[x + y * n[0] + z * pitch];
                    v = std::min(v, dist);
                }
            }
    }
    return true;
}

// Sample the union only within each stroke's bounds. The outer guard layer
// closes the sweep outside the stock, even when the tool protrudes far above it.
TriMesh envelope(const std::vector<Stroke>& strokes, const Aabb& stock, double step,
                 TaskPool* pool) {
    const bool layered = std::all_of(strokes.begin(), strokes.end(), [](const Stroke& s) {
        return s.axis == Vec3{0, 0, 1} && s.delta == Vec3{} && s.corner == 0 &&
               (s.d.z == 0 || (s.d.x == 0 && s.d.y == 0));
    });
    double h = std::min(layered ? .125 : .32, step * .55);
    for (auto& s : strokes)
        h = std::min(h, s.radius * .2);
    if (h < 1e-4) return {};
    std::vector<Aabb> boxes;
    Aabb region{stock.max, stock.min};
    for (auto& s : strokes) {
        Aabb box{s.p, s.p};
        const double pad = s.radius + 3 * h + s.length * s.delta.lengthSq();
        for (int a = 0; a < 3; ++a) {
            double b = s.p[a] + s.d[a], u = s.p[a] + s.axis[a] * s.length,
                   v = b + (s.axis[a] + s.delta[a]) * s.length;
            box.min[a] = std::max(stock.min[a] - 3 * h, std::min({s.p[a], b, u, v}) - pad);
            box.max[a] = std::min(stock.max[a] + 3 * h, std::max({s.p[a], b, u, v}) + pad);
            region.min[a] = std::min(region.min[a], box.min[a]);
            region.max[a] = std::max(region.max[a], box.max[a]);
        }
        if (box.empty()) return {};
        boxes.push_back(box);
    }
    Vec3 base = region.min - Vec3{.371, .523, .719} * h;
    int n[3], stride[3], total = 1;
    for (int a = 0; a < 3; ++a) {
        if (layered && a == 2) {
            stride[a] = total;
            break;
        }
        const double count = (region.max[a] - base[a]) / h + 3;
        if (!(count >= 3 && count <= 600000 / total)) return {};
        n[a] = int(count);
        stride[a] = total;
        total *= n[a];
    }
    std::vector<double> field, levels;
    if (layered) {
        if (!sampleLevels(strokes, stock, h, base, n, total, field, levels)) return {};
        total *= n[2];
    } else {
        field.assign(total, 3 * h);
        struct Range {
            int lo[3], hi[3];
        };
        std::vector<Range> ranges(boxes.size());
        int budget = 9000000;
        for (std::size_t k = 0; k < boxes.size(); ++k) {
            auto& [lo, hi] = ranges[k];
            for (int a = 0; a < 3; ++a) {
                lo[a] = std::max(1, int((boxes[k].min[a] - base[a]) / h));
                hi[a] = std::min(n[a] - 2, 1 + int((boxes[k].max[a] - base[a]) / h));
            }
            const auto& s = strokes[k];
            const int cost = s.delta == Vec3{} && std::abs(s.d.dot(s.axis)) < 1e-10 ? 1 : 10;
            budget -= cost * (hi[0] - lo[0] + 1) * (hi[1] - lo[1] + 1) * (hi[2] - lo[2] + 1);
            if (budget < 0) return {};
        }
        auto sample = [&](int first, int end) {
            for (std::size_t k = 0; k < boxes.size(); ++k) {
                auto& [lo, hi] = ranges[k];
                const auto& s = strokes[k];
                for (int z = std::max(first, lo[2]); z <= std::min(end - 1, hi[2]); ++z)
                    for (int y = lo[1]; y <= hi[1]; ++y)
                        for (int x = lo[0]; x <= hi[0]; ++x) {
                            auto& d = field[x + y * stride[1] + z * stride[2]];
                            d = std::min(d,
                                         distanceToStroke(
                                             s, base + Vec3{double(x), double(y), double(z)} * h));
                        }
            }
        };
        if (pool)
            pool->parallelFor(0, n[2], sample);
        else
            sample(0, n[2]);
    }
    TriMesh mesh;
    std::vector<Id> cell(total);
    for (int z = 0; z < n[2] - 1; ++z)
        for (int y = 0; y < n[1] - 1; ++y)
            for (int x = 0; x < n[0] - 1; ++x) {
                int i = x + y * stride[1] + z * stride[2];
                Vec3 sum;
                int hits = 0;
                for (int a = 0; a < 3; ++a) {
                    if (layered && a == 2 && hits) {
                        break;
                    }
                    int b = (a + 1) % 3, c = (a + 2) % 3;
                    for (int u : {0, 1})
                        for (int v : {0, 1}) {
                            int j = i + u * stride[b] + v * stride[c];
                            double f = field[j], g = field[j + stride[a]];
                            if ((f < 0) == (g < 0)) continue;
                            sum[b] += u;
                            sum[c] += v;
                            sum[a] += f / (f - g);
                            ++hits;
                        }
                }
                if (!hits) continue;
                cell[i] = Id(mesh.vertices.size());
                Vec3 vertex = base + (Vec3{double(x), double(y), double(z)} + sum / hits) * h;
                if (layered) vertex.z = levels[z];
                mesh.vertices.push_back(vertex);
                for (int a = 0; a < 3; ++a) {
                    if ((field[i] < 0) == (field[i + stride[a]] < 0)) continue;
                    int b = stride[(a + 1) % 3], c = stride[(a + 2) % 3];
                    if (field[i] >= 0) std::swap(b, c);
                    mesh.triangles.push_back({cell[i], cell[i - b], cell[i - b - c]});
                    mesh.triangles.push_back({cell[i], cell[i - b - c], cell[i - c]});
                }
            }
    return mesh;
}

// The global high point of a tilted stock can be far above the tool.
// Test just the stock over the footprint, clipping long STL faces to its XY bounds.
bool clearsStock(const TriMesh& stock, const Aabb& area) {
    for (auto f : stock.triangles) {
        Vec3 a = stock.vertices[f[0]], b = stock.vertices[f[1]], c = stock.vertices[f[2]];
        if (std::max({a.z, b.z, c.z}) < area.max.z) continue;
        if (std::min({a.x, b.x, c.x}) > area.max.x || std::max({a.x, b.x, c.x}) < area.min.x ||
            std::min({a.y, b.y, c.y}) > area.max.y || std::max({a.y, b.y, c.y}) < area.min.y)
            continue;
        std::vector<Vec3> points{a, b, c}, next;
        for (int axis : {0, 1})
            for (int sign : {1, -1}) {
                if (points.empty()) break;
                double limit = sign > 0 ? area.min[axis] : area.max[axis];
                auto prev = points.back();
                next.clear();
                for (auto p : points) {
                    double d = sign * (p[axis] - limit), t = sign * (prev[axis] - limit);
                    if ((d < 0) != (t < 0)) next.push_back(prev + (p - prev) * (t / (t - d)));
                    if (d >= 0) next.push_back(p);
                    prev = p;
                }
                points.swap(next);
            }
        for (auto p : points)
            if (p.z >= area.max.z) return false;
    }
    return true;
}

// Remove earlier passes only when the complete XY segment is covered at
// equal or lower depth. A short flute must not lose upper stock contacts.
TriMesh terraceProfile(const std::vector<Stroke>& strokes, const TriMesh& stock) {
    if (strokes.size() > 256) return {};
    Aabb area{strokes.front().p, strokes.front().p};
    area.max.z += strokes.front().length;
    std::vector<Stroke> paths;
    for (auto s : strokes) {
        if (s.corner != 0 || s.axis != Vec3{0, 0, 1} || s.delta != Vec3{} ||
            s.radius != strokes.front().radius || s.radius < .01 || s.radius > 100)
            return {};
        if (s.d.z < 0) {
            s.p += s.d;
            s.d = -s.d;
        }
        if (s.d.x == 0 && s.d.y == 0) s.d.z = 0;
        area.max.z = std::min(area.max.z, s.p.z + s.length);
        for (int i : {0, 1}) {
            area.min[i] = std::min(area.min[i], s.p[i] + std::min(0., s.d[i]) - s.radius);
            area.max[i] = std::max(area.max[i], s.p[i] + std::max(0., s.d[i]) + s.radius);
            if (area.max[i] - area.min[i] > 500) return {};
        }
        auto covers = [](const Stroke& a, const Stroke& b) {
            auto above = [](Vec3 p, Vec3 q) {
                return std::abs(p.x - q.x) < 1e-9 && std::abs(p.y - q.y) < 1e-9 &&
                       p.z >= q.z - 1e-9;
            };
            auto u = a.p + a.d, v = b.p + b.d;
            return (above(b.p, a.p) && above(v, u)) || (above(b.p, u) && above(v, a.p)) ||
                   (b.d == Vec3{} && (above(b.p, a.p) || above(b.p, u)));
        };
        if (std::any_of(paths.begin(), paths.end(), [&](auto& old) { return covers(old, s); }))
            continue;
        paths.erase(
            std::remove_if(paths.begin(), paths.end(), [&](auto& old) { return covers(s, old); }),
            paths.end());
        paths.push_back(s);
    }
    if (paths.size() > 96 || !clearsStock(stock, area)) return {};
    for (auto& s : paths)
        if (s.p.z + s.d.z >= area.max.z) return {};
    try {
        return terraceSweep(paths, area.max.z);
    } catch (const std::exception&) {
        return {};
    }
}

TriMesh levelProfile(const std::vector<Stroke>& strokes, const TriMesh& stock) {
    if (strokes.size() > 512) return {};
    double floor = strokes.front().p.z;
    for (auto& s : strokes) {
        if (s.corner != 0 || s.axis != Vec3{0, 0, 1} || s.delta != Vec3{} ||
            (s.d.z != 0 && (s.d.x != 0 || s.d.y != 0)))
            return {};
        floor = std::min({floor, s.p.z, s.p.z + s.d.z});
    }
    std::vector<Stroke> paths;
    Aabb area{strokes.front().p, strokes.front().p};
    area.max.z = floor + strokes.front().length;
    for (auto& s : strokes) {
        if (std::abs(s.p.z - floor) > 1e-9 || s.d.z != 0 || s.d.lengthSq() < 1e-16) continue;
        paths.push_back(s);
        area.max.z = std::min(area.max.z, floor + s.length);
        for (int i : {0, 1}) {
            area.min[i] = std::min(area.min[i], s.p[i] + std::min(0., s.d[i]) - s.radius);
            area.max[i] = std::max(area.max[i], s.p[i] + std::max(0., s.d[i]) + s.radius);
        }
    }
    if (paths.empty() || paths.size() > 96) return {};
    // Both end discs must fit in the SAME convex bottom sweep. Otherwise
    // merging layers could erase a terrace or bridge an uncut island.
    for (auto& s : strokes) {
        auto covers = [&](const Stroke& path) {
            auto contains = [&](Vec3 p) {
                auto q = p - path.p;
                q.z = 0;
                double t = std::clamp(q.dot(path.d) / path.d.lengthSq(), 0., 1.);
                return (q - path.d * t).length() + s.radius <= path.radius + 1e-9;
            };
            return contains(s.p) && contains(s.p + s.d);
        };
        if (!std::any_of(paths.begin(), paths.end(), covers)) return {};
    }
    if (!clearsStock(stock, area)) return {};
    return profilePrism(paths, floor, area.max.z);
}

// A plunge/retract at an endpoint is contained in the transverse sweep when
// the flute already clears the stock at full depth.
bool straightPass(const std::vector<Stroke>& strokes, const Aabb& bounds, Stroke& pass) {
    auto horizontal = [](const Stroke& s) {
        return s.delta == Vec3{} && s.d.length() > 1e-7 && std::abs(s.d.dot(s.axis)) < 1e-10;
    };
    auto it = std::find_if(strokes.begin(), strokes.end(), horizontal);
    if (it == strokes.end()) return false;
    pass = *it;
    if (strokes.size() == 1) return true;
    if (pass.axis != Vec3{0, 0, 1} || pass.p.z + pass.length < bounds.max.z) return false;
    for (const auto& s : strokes) {
        if (&s == &*it) continue;
        if (s.axis != pass.axis || s.delta != Vec3{} || s.radius != pass.radius ||
            s.corner != pass.corner || s.d.x != 0 || s.d.y != 0 ||
            std::min(s.p.z, s.p.z + s.d.z) < pass.p.z - 1e-9)
            return false;
        Vec3 q = s.p - pass.p;
        q.z = 0;
        if (q.lengthSq() > 1e-18 && (q - pass.d).lengthSq() > 1e-18) return false;
    }
    return true;
}
} // namespace
#endif

bool LocalStockTrim::build(const TriMesh& stock, const Aabb& bounds, double step, double size,
                           std::uint64_t version, StockChunks& result, TaskPool* pool) {
    if (!disabled_ && patches_.empty()) {
        result = originalStockChunks(stock, bounds.min, size, version);
        return true;
    }
#ifdef CAMX_HAS_CGAL
    if (disabled_) return false;
    TriMesh tool;
    for (auto& patch : patches_) {
        auto& sweep = patch.sweep;
        if (sweep.triangles.empty()) {
            Stroke pass;
            if (straightPass(patch.strokes, bounds, pass))
                sweep = capsule(pass);
            else
                sweep = levelProfile(patch.strokes, stock);
            if (sweep.triangles.empty()) sweep = terraceProfile(patch.strokes, stock);
            if (sweep.triangles.empty()) sweep = envelope(patch.strokes, bounds, step, pool);
        }
        if (sweep.triangles.empty() || sweep.triangles.size() + tool.triangles.size() > 100000) {
            return false;
        }
        Id offset = Id(tool.vertices.size());
        tool.vertices.insert(tool.vertices.end(), sweep.vertices.begin(), sweep.vertices.end());
        for (auto t : sweep.triangles)
            tool.triangles.push_back({t[0] + offset, t[1] + offset, t[2] + offset});
    }
    if (!tool.triangles.empty()) {
        TriMesh mesh;
        if (subtractLocalSweep(stock, tool, mesh)) {
            result = originalStockChunks(mesh, bounds.min, size, version);
            return true;
        }
    }
    // A ring lying exactly on a stock edge cannot give a unique transverse
    // intersection. Retry once using the offset sampling lattice.
    if (patches_.size() == 1) {
        Stroke pass;
        if (straightPass(patches_[0].strokes, bounds, pass)) {
            auto retry = envelope(patches_[0].strokes, bounds, step, pool);
            TriMesh mesh;
            if (!retry.triangles.empty() && subtractLocalSweep(stock, retry, mesh)) {
                result = originalStockChunks(mesh, bounds.min, size, version);
                return true;
            }
        }
    }
#endif
    return false;
}

void FlatSweepHistory::add(Vec3 a, Vec3 b, double radius, double length, const Aabb& stock) {
    if (disabled_) return;
    if (std::min(a.z, b.z) >= stock.max.z || std::max(a.z, b.z) + length <= stock.min.z ||
        std::max(a.x, b.x) + radius < stock.min.x || std::min(a.x, b.x) - radius > stock.max.x ||
        std::max(a.y, b.y) + radius < stock.min.y || std::min(a.y, b.y) - radius > stock.max.y)
        return;
    if (std::min(a.z, b.z) + length <= stock.max.z || radius < .01 || radius > 100 ||
        std::max({std::abs(a.x - stock.min.x), std::abs(a.y - stock.min.y),
                  std::abs(b.x - stock.min.x), std::abs(b.y - stock.min.y)}) > 500) {
        disable();
        return;
    }
    if (a.x == b.x && a.y == b.y) a.z = b.z = std::min(a.z, b.z);
    if (std::tie(a.x, a.y) > std::tie(b.x, b.y)) std::swap(a, b);
    std::array<double, 5> key{a.x, a.y, b.x, b.y, radius};
    auto [it, fresh] =
        paths_.try_emplace(key, LocalStockTrim::Stroke{a, b - a, {0, 0, 1}, {}, radius, 0, length});
    if (!fresh) {
        auto& old = it->second;
        const double last = old.p.z + old.d.z;
        if (a.z >= old.p.z - 1e-9 && b.z >= last - 1e-9) return;
        if (a.z > old.p.z + 1e-9 || b.z > last + 1e-9) {
            if (crossing_.size() >= 256)
                disable();
            else
                crossing_.push_back({a, b - a, {0, 0, 1}, {}, radius, 0, length});
            return;
        }
        old = {a, b - a, {0, 0, 1}, {}, radius, 0, length};
    }
    if (paths_.size() > 2048) disable();
}

bool FlatSweepHistory::build(const TriMesh& stock, Vec3 origin, double size, std::uint64_t version,
                             StockChunks& result) const {
#ifdef CAMX_HAS_CGAL
    if (disabled_ || paths_.empty()) return false;
    std::vector<LocalStockTrim::Stroke> paths;
    const auto bounds = stock.boundingBox();
    if (bounds.extent().length() > 500) return false;
    for (auto& [key, stroke] : paths_) {
        auto s = stroke;
        if (s.d.z < 0) {
            s.p += s.d;
            s.d = -s.d;
        }

        paths.push_back(s);
    }
    for (auto s : crossing_) {
        if (s.d.z < 0) {
            s.p += s.d;
            s.d = -s.d;
        }
        paths.push_back(s);
    }
    if (paths.empty()) return false;
    TriMesh sweep;
    try {
        sweep = finishSweep(paths, bounds.max.z + 1);
    } catch (const std::exception&) {
        return false;
    }
    TriMesh mesh;
    if (sweep.triangles.empty() || !subtractLocalSweep(stock, sweep, mesh)) return false;
    result = originalStockChunks(mesh, origin, size, version);
    return true;
#else
    return false;
#endif
}
} // namespace camx::sim
