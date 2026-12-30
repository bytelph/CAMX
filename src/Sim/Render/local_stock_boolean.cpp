#include "Sim/Render/local_stock_trim.h"
#ifdef CAMX_HAS_CGAL
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Constrained_Delaunay_triangulation_2.h>
#include <CGAL/Triangulation_vertex_base_with_info_2.h>
#include <CGAL/convex_hull_2.h>
#include <CGAL/Polygon_2_algorithms.h>
#include <boost/polygon/polygon.hpp>
#include <numeric>
#include <unordered_map>

namespace camx::sim {
namespace {
using Id = std::uint32_t;
using Face = std::array<Id, 3>;
using Edge = std::uint64_t;
Edge key(Id a, Id b) { return (Edge(std::min(a, b)) << 32) | std::max(a, b); }
using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using V = CGAL::Triangulation_vertex_base_with_info_2<Id, K>;
using F = CGAL::Constrained_triangulation_face_base_2<K>;
using CDT =
    CGAL::Constrained_Delaunay_triangulation_2<K, CGAL::Triangulation_data_structure_2<V, F>,
                                               CGAL::No_constraint_intersection_tag>;

struct Split {
    std::vector<std::pair<Id, Id>> seams;
    std::array<std::vector<Id>, 3> sides;
};
struct Intersection {
    std::vector<Vec3>& p;
    std::unordered_map<Edge, std::vector<std::pair<Id, Id>>> hits;
    std::unordered_map<Edge, std::array<Vec3, 2>> normals;
    std::unordered_map<Id, Split> splits;

    Vec3 normal(Face t) const { return (p[t[1]] - p[t[0]]).cross(p[t[2]] - p[t[0]]); }
    // Cache each edge/face hit so both incident faces share a single seam vertex.
    bool intersect(Id a, Face s, Id b, Face t) {
        Id ends[2]{};
        int count = 0;
        auto cross = [&](Id i, Face x, Id j, Face y) {
            const Vec3 n = normal(y);
            for (int k = 0; k < 3; ++k) {
                Id u = x[k], v = x[(k + 1) % 3];
                double du = n.dot(p[u] - p[y[0]]), dv = n.dot(p[v] - p[y[0]]);
                if ((du < 0) == (dv < 0)) continue;
                Vec3 q = p[u] + (p[v] - p[u]) * (du / (du - dv));
                bool inside = true;
                for (int m = 0; m < 3; ++m)
                    if ((p[y[(m + 1) % 3]] - p[y[m]]).cross(q - p[y[m]]).dot(n) < 0) inside = false;
                if (!inside) continue;
                if (count == 2 || du == 0 || dv == 0) return false;
                auto& list = hits[key(u, v)];
                auto hit =
                    std::find_if(list.begin(), list.end(), [j](auto h) { return h.first == j; });
                if (hit == list.end()) {
                    list.emplace_back(j, Id(p.size()));
                    p.push_back(q);
                    hit = list.end() - 1;
                }
                ends[count++] = hit->second;
                splits[i].sides[k].push_back(hit->second);
            }
            return true;
        };
        if (!cross(a, s, b, t) || !cross(b, t, a, s)) return false;
        if (!count) return true;
        if (count != 2 || normals.size() > 24000) return false;
        splits[a].seams.emplace_back(ends[0], ends[1]);
        splits[b].seams.emplace_back(ends[0], ends[1]);
        normals[key(ends[0], ends[1])] = {normal(t), normal(s)};
        return true;
    }

    bool triangulate(Face t, Split& cut, std::vector<Face>& out) {
        Vec3 n = normal(t);
        int a = 0;
        for (int i = 1; i < 3; ++i)
            if (std::abs(n[i]) > std::abs(n[a])) a = i;
        CDT c;
        std::unordered_map<Id, CDT::Vertex_handle> vertices;
        auto insert = [&](Id i) {
            auto h = c.insert({p[i][(a + 1) % 3], p[i][(a + 2) % 3]});
            h->info() = i;
            vertices.emplace(i, h);
        };
        for (Id i : t)
            insert(i);
        for (auto e : cut.seams) {
            insert(e.first);
            insert(e.second);
        }
        if (c.number_of_vertices() != vertices.size()) return false;
        std::unordered_map<Id, int> sides;
        for (int k = 0; k < 3; ++k) {
            Id u = t[k], v = t[(k + 1) % 3];
            auto& path = cut.sides[k];
            std::sort(path.begin(), path.end(), [&](Id x, Id y) {
                return (p[x] - p[u]).lengthSq() < (p[y] - p[u]).lengthSq();
            });
            path.push_back(v);
            sides[u] |= 1 << k;
            for (Id i : path) {
                sides[i] |= 1 << k;
                c.insert_constraint(vertices.at(u), vertices.at(i));
                u = i;
            }
        }
        for (auto e : cut.seams)
            c.insert_constraint(vertices.at(e.first), vertices.at(e.second));
        for (auto f = c.finite_faces_begin(); f != c.finite_faces_end(); ++f) {
            Face q{f->vertex(0)->info(), f->vertex(1)->info(), f->vertex(2)->info()};
            if (sides[q[0]] & sides[q[1]] & sides[q[2]]) continue;
            if (n[a] < 0) std::swap(q[1], q[2]);
            out.push_back(q);
        }
        return true;
    }

    // Flood each connected patch without crossing a seam. On the stock keep
    // the outside of the cutter. On the cutter keep the inside, reversing it.
    bool classify(const std::vector<Face>& faces, Id offset, bool tool, TriMesh& result) {
        std::vector<Face> pieces;
        Id unchanged = 0;
        for (Id i = 0; i < faces.size(); ++i)
            if (!splits.count(offset + i)) pieces.push_back(faces[i]);
        unchanged = Id(pieces.size());
        for (Id i = 0; i < faces.size(); ++i) {
            auto it = splits.find(offset + i);
            if (it != splits.end() && !triangulate(faces[i], it->second, pieces)) return false;
        }
        std::vector<Id> parent(pieces.size());
        std::iota(parent.begin(), parent.end(), 0);
        auto root = [&](Id i) {
            while (i != parent[i])
                i = parent[i] = parent[parent[i]];
            return i;
        };
        std::unordered_map<Edge, Id> open;
        std::vector<std::pair<Id, int>> seeds;
        for (Id i = 0; i < pieces.size(); ++i) {
            auto t = pieces[i];
            for (int k = 0; k < 3; ++k) {
                Id u = t[k], v = t[(k + 1) % 3];
                auto e = key(u, v);
                auto it = normals.find(e);
                if (it != normals.end()) {
                    double d = it->second[tool].dot(p[t[(k + 2) % 3]] - p[u]);
                    seeds.emplace_back(i, (d > 0) != tool ? 1 : -1);
                } else {
                    auto [pos, fresh] = open.emplace(e, i);
                    if (!fresh) {
                        parent[root(i)] = root(pos->second);
                        open.erase(pos);
                    }
                }
            }
        }
        if (tool && !open.empty()) return false;
        // A stock patch may have an open perimeter, which must be retained verbatim.
        for (auto& edge : open)
            seeds.emplace_back(edge.second, 1);
        std::vector<int> state(pieces.size());
        for (auto [i, value] : seeds) {
            int& s = state[root(i)];
            if (s && s != value) return false;
            s = value;
        }
        for (Id i = 0; i < pieces.size(); ++i) {
            int s = state[root(i)];
            if (!s && tool) return false;
            if (s < 0) continue;
            auto t = pieces[i];
            if (tool) std::swap(t[1], t[2]);
            result.triangles.push_back(t);
            result.sources.push_back(tool            ? SurfaceSource::Machined
                                     : i < unchanged ? SurfaceSource::Original
                                                     : SurfaceSource::Trimmed);
        }
        return true;
    }
};

Aabb boxOf(const std::vector<Vec3>& p, Face f) {
    Aabb b{p[f[0]], p[f[0]]};
    for (Id i : f)
        for (int j = 0; j < 3; ++j) {
            b.min[j] = std::min(b.min[j], p[i][j]);
            b.max[j] = std::max(b.max[j], p[i][j]);
        }
    return b;
}

bool subtract(const TriMesh& stock, const TriMesh& tool, TriMesh& out) {
    auto& p = out.vertices;
    std::map<std::array<double, 3>, Id> ids;
    const auto roi = tool.boundingBox();
    std::vector<Face> s, t = tool.triangles;
    std::vector<Face> outside;
    for (auto f : stock.triangles) {
        if (boxOf(stock.vertices, f).intersects(roi))
            s.push_back(f);
        else
            outside.push_back(f);
    }
    if (s.size() > 120000) return false;
    for (auto& f : s)
        for (Id& i : f) {
            auto v = stock.vertices[i];
            auto [it, added] = ids.emplace(std::array<double, 3>{v.x, v.y, v.z}, Id(p.size()));
            if (added) p.push_back(v);
            i = it->second;
        }
    for (auto& f : t)
        for (Id& i : f)
            i += Id(p.size());
    p.insert(p.end(), tool.vertices.begin(), tool.vertices.end());
    Intersection cut{p};
    std::vector<std::pair<Aabb, Id>> candidates;
    for (Id i = 0; i < s.size(); ++i) {
        auto b = boxOf(p, s[i]);
        if (b.intersects(roi)) candidates.emplace_back(b, i);
    }
    // Sweep along the widest dimension, discarding non-overlapping face pairs.
    int a = 0;
    for (int i = 1; i < 3; ++i)
        if (roi.extent()[i] > roi.extent()[a]) a = i;
    std::sort(candidates.begin(), candidates.end(),
              [a](auto& x, auto& y) { return x.first.min[a] < y.first.min[a]; });
    if (candidates.size() * t.size() > 40000000) return false;
    for (Id j = 0; j < t.size(); ++j) {
        auto b = boxOf(p, t[j]);
        for (auto& [box, i] : candidates) {
            if (box.min[a] > b.max[a]) break;
            if (box.intersects(b) && !cut.intersect(i, s[i], Id(s.size()) + j, t[j])) return false;
        }
    }
    if (cut.normals.empty() || !cut.classify(s, 0, false, out) ||
        !cut.classify(t, Id(s.size()), true, out))
        return false;
    // Validate oriented edges after conversion to the actual display precision.
    std::vector<Id> weld(p.size());
    ids.clear();
    for (Id i = 0; i < p.size(); ++i) {
        auto v = p[i];
        weld[i] =
            ids.emplace(std::array<double, 3>{float(v.x), float(v.y), float(v.z)}, i).first->second;
    }
    std::unordered_map<Edge, unsigned> uses;
    auto mark = [&](Face f) {
        for (int k = 0; k < 3; ++k) {
            Id u = f[k], v = f[(k + 1) % 3];
            auto& bits = uses[key(u, v)];
            unsigned bit = u < v ? 1 : 2;
            if (bits & bit) return false;
            bits |= bit;
        }
        return true;
    };
    // Reversing just the old perimeter closes the validation patch. No
    // untouched stock triangle needs welding, classification or refinement.
    for (auto f : s) {
        for (auto& i : f)
            i = weld[i];
        std::swap(f[0], f[1]);
        if (!mark(f)) return false;
    }
    for (auto it = uses.begin(); it != uses.end();) {
        if (it->second == 3)
            it = uses.erase(it);
        else
            ++it;
    }
    for (auto& f : out.triangles) {
        for (auto& i : f)
            i = weld[i];
        if (f[0] == f[1] || f[1] == f[2] || f[0] == f[2]) continue;
        if (!mark(f)) return false;
    }
    if (!std::all_of(uses.begin(), uses.end(), [](auto& e) { return e.second == 3; })) return false;
    Id offset = Id(p.size());
    p.insert(p.end(), stock.vertices.begin(), stock.vertices.end());
    for (auto f : outside) {
        out.triangles.push_back({f[0] + offset, f[1] + offset, f[2] + offset});
        out.sources.push_back(SurfaceSource::Original);
    }
    return true;
}
} // namespace
// A repeated level contour has one footprint. Extrude the union once and let
// the stock triangles determine the varying height of the rim.
TriMesh profilePrism(const std::vector<LocalStockTrim::Stroke>& paths, double floor, double top) {
    namespace bp = boost::polygon;
    using Point = bp::point_data<int>;
    constexpr double scale = 100000;
    constexpr double pi = 3.141592653589793;
    const auto origin = paths.front().p;
    bp::polygon_set_data<int> footprint;
    try {
        for (const auto& s : paths) {
            const Vec3 x = s.d.normalized(), y{-x.y, x.x, 0};
            const int count = std::clamp(int(std::ceil(32 * std::sqrt(s.radius))), 32, 96);
            std::vector<Point> points;
            for (int end : {0, 1})
                for (int i = 0; i <= count; ++i) {
                    const double angle = pi * (double(i) / count + end - .5);
                    const Vec3 v = s.p - origin + s.d * (1 - end) +
                                   (x * std::cos(angle) + y * std::sin(angle)) * s.radius;
                    if (std::max(std::abs(v.x), std::abs(v.y)) > 1000) return {};
                    points.emplace_back(int(std::round(v.x * scale)), int(std::round(v.y * scale)));
                }
            bp::polygon_data<int> polygon;
            bp::set_points(polygon, points.begin(), points.end());
            footprint.insert(polygon);
        }
        std::vector<bp::polygon_with_holes_data<int>> polygons;
        footprint.get(polygons);
        TriMesh result;
        for (auto& polygon : polygons) {
            CDT c;
            auto ring = [&](const auto& loop) {
                std::vector<CDT::Vertex_handle> vertices;
                for (auto it = bp::begin_points(loop); it != bp::end_points(loop); ++it) {
                    const double x = origin.x + bp::x(*it) / scale,
                                 y = origin.y + bp::y(*it) / scale;
                    auto n = c.number_of_vertices();
                    auto h = c.insert({x, y});
                    if (n == c.number_of_vertices()) {
                        if (!vertices.empty() && h == vertices.front() &&
                            std::next(it) == bp::end_points(loop))
                            break;
                        return false;
                    }
                    vertices.push_back(h);
                    h->info() = Id(result.vertices.size());
                    result.vertices.push_back({x, y, floor});
                    result.vertices.push_back({x, y, top});
                }
                if (vertices.size() < 3 || vertices.size() > 4096) return false;
                for (std::size_t i = 0; i < vertices.size(); ++i)
                    c.insert_constraint(vertices[i], vertices[(i + 1) % vertices.size()]);
                return true;
            };
            if (!ring(polygon)) return {};
            for (auto it = bp::begin_holes(polygon); it != bp::end_holes(polygon); ++it)
                if (!ring(*it)) return {};
            // Crossing any contour toggles material. The same constrained
            // edges define both caps and walls, including island boundaries.
            std::map<CDT::Face_handle, bool> inside;
            std::vector<CDT::Face_handle> queue{c.infinite_face()};
            inside.emplace(queue.front(), false);
            for (std::size_t i = 0; i < queue.size(); ++i) {
                auto f = queue[i];
                const bool solid = inside.at(f);
                for (int k = 0; k < 3; ++k) {
                    auto g = f->neighbor(k);
                    bool boundary = f->is_constrained(k);
                    if (inside.emplace(g, solid != boundary).second) queue.push_back(g);
                    if (solid && boundary) {
                        auto u = f->vertex((k + 1) % 3)->info(), v = f->vertex((k + 2) % 3)->info();
                        result.triangles.push_back({u, v, v + 1});
                        result.triangles.push_back({u, v + 1, u + 1});
                    }
                }
                if (solid) {
                    if (c.is_infinite(f)) return {};
                    auto a = f->vertex(0)->info(), b = f->vertex(1)->info(),
                         d = f->vertex(2)->info();
                    result.triangles.push_back({a, d, b});
                    result.triangles.push_back({a + 1, b + 1, d + 1});
                }
            }
        }
        return result;
    } catch (const std::exception&) {
        return {};
    }
}
// A vertical flat tool sweeps a column at each XY point. The lower envelope
// consists of horizontal terraces and the leading semicircle of a rising move.
// Partition XY at their boundaries before lifting the faces to their depths.
TriMesh terraceSweep(const std::vector<LocalStockTrim::Stroke>& paths, double top) {
    namespace bp = boost::polygon;
    using Point = bp::point_data<int>;
    using Plane =
        CGAL::Constrained_Delaunay_triangulation_2<K, CGAL::Triangulation_data_structure_2<V, F>,
                                                   CGAL::Exact_predicates_tag>;
    using XY = K::Point_2;
    using Loop = std::vector<XY>;
    using Stroke = LocalStockTrim::Stroke;
    constexpr double scale = 1000000.;
    constexpr int half = 48;
    constexpr double pi = 3.141592653589793;
    const Stroke* ramp = nullptr;
    for (auto& s : paths)
        if (s.d.z != 0 && (!ramp || s.p.z < ramp->p.z)) ramp = &s;
    const Vec3 origin = ramp ? ramp->p : paths.front().p;
    const Vec3 x = ramp ? Vec3{ramp->d.x, ramp->d.y, 0}.normalized() : Vec3{1, 0, 0};
    const Vec3 y{-x.y, x.x, 0};
    auto project = [&](Vec3 p) {
        p -= origin;
        return Point(int(std::round(p.dot(x) * scale)), int(std::round(p.dot(y) * scale)));
    };
    const double radius = ramp ? ramp->radius : paths.front().radius;
    std::vector<Point> circle;
    for (int i = 0; i < 2 * half; ++i) {
        double phi = pi * (double(i) / half - .5);
        circle.emplace_back(int(std::round(radius * scale * std::cos(phi))),
                            int(std::round(radius * scale * std::sin(phi))));
    }
    auto shift = [](Point p, Point q) { return Point(p.x() + q.x(), p.y() + q.y()); };
    std::map<double, bp::polygon_set_data<int>> layers;
    auto polygonFor = [&](Vec3 p, Vec3 q, double r) {
        // Convex hull of two translated regular polygons. Using one angular
        // phase keeps shared arcs coincident at consecutive moves.
        std::vector<XY> samples, hull;
        for (auto center : {project(p), project(q)})
            for (auto v : circle) {
                if (r != radius)
                    v = Point(int(std::round(v.x() * r / radius)),
                              int(std::round(v.y() * r / radius)));
                auto a = shift(center, v);
                samples.emplace_back(a.x(), a.y());
            }
        CGAL::convex_hull_2(samples.begin(), samples.end(), std::back_inserter(hull));
        std::vector<Point> points;
        for (auto v : hull)
            points.emplace_back(int(v.x()), int(v.y()));
        bp::polygon_data<int> poly;
        bp::set_points(poly, points.begin(), points.end());
        return poly;
    };
    for (auto& s : paths)
        if (s.d.z == 0) layers[s.p.z].insert(polygonFor(s.p, s.p + s.d, s.radius));
    if (layers.size() > 24) return {};
    if (ramp) {
        if (ramp->p.z + ramp->d.z >= top) return {};
        using namespace boost::polygon::operators;
        layers[ramp->p.z].insert(polygonFor(ramp->p, ramp->p, ramp->radius));
        Vec3 end = ramp->p + ramp->d;
        layers[end.z].insert(polygonFor(end, end, ramp->radius));
        // Normalize each union once. Testing every ramp against unmerged
        // input contours repeats the entire polygon overlay for each pass.
        for (auto& [z, set] : layers)
            set.clean();

        for (auto& s : paths)
            if (s.d.z != 0 && &s != ramp) {
                bp::polygon_set_data<int> rest;
                rest.insert(polygonFor(s.p, s.p + s.d, s.radius));
                for (auto& [level, set] : layers) {
                    if (level > s.p.z + 1e-8) break;
                    rest -= set;
                    if (rest.empty()) break;
                }
                if (!rest.empty()) return {};
            }
    }
    if (layers.size() > 24) return {};
    Plane c;
    std::map<double, std::vector<Loop>> rings;
    auto segment = [&](XY a, XY b) {
        if (a != b) c.insert_constraint(a, b);
    };
    for (auto& [z, set] : layers) {
        std::vector<bp::polygon_with_holes_data<int>> polygons;
        set.get(polygons);
        auto ring = [&](auto& polygon) {
            auto& loop = rings[z].emplace_back();
            for (auto it = bp::begin_points(polygon); it != bp::end_points(polygon); ++it)
                loop.emplace_back(it->x(), it->y());
            if (loop.size() > 1 && loop.front() == loop.back()) loop.pop_back();
            for (std::size_t i = 0; i < loop.size(); ++i)
                segment(loop[i], loop[(i + 1) % loop.size()]);
        };
        for (auto& poly : polygons) {
            ring(poly);
            for (auto it = bp::begin_holes(poly); it != bp::end_holes(poly); ++it)
                ring(*it);
        }
        if (c.number_of_vertices() > 6000) return {};
    }
    double run = 0;
    if (ramp) {
        run = project(ramp->p + ramp->d).x();
        if (run < 1) return {};
        // Split also at intermediate Z levels so the active floor cannot
        // change in the interior of a projected triangle.
        for (int i = 0; i <= half; ++i) {
            XY a(circle[i].x(), circle[i].y());
            segment(a, XY(a.x() + run, a.y()));
            if (!i) continue;
            for (auto& layer : layers) {
                double t = (layer.first - origin.z) / ramp->d.z;
                if (t < 0 || t > 1) continue;
                segment(XY(circle[i - 1].x() + t * run, circle[i - 1].y()),
                        XY(a.x() + t * run, a.y()));
            }
        }
    }
    if (c.number_of_vertices() > 8000) return {};
    std::vector<XY> points;
    for (auto v = c.finite_vertices_begin(); v != c.finite_vertices_end(); ++v) {
        v->info() = Id(points.size());
        points.push_back(v->point());
    }
    TriMesh mesh;
    std::vector<std::map<double, Id>> columns(points.size());
    auto vertex = [&](Id id, double z) {
        auto& column = columns[id];
        auto it = column.lower_bound(z - 1e-7);
        if (it != column.end() && it->first <= z + 1e-7) return it->second;
        auto p = points[id];
        auto v = origin + x * (p.x() / scale) + y * (p.y() / scale);
        v.z = z;
        Id index = Id(mesh.vertices.size());
        mesh.vertices.push_back(v);
        column.emplace(z, index);
        return index;
    };
    struct Side {
        Id a, b, u, v;
    };
    std::map<Edge, Side> sides;
    for (auto f = c.finite_faces_begin(); f != c.finite_faces_end(); ++f) {
        Face ids, roof, base;
        for (int i = 0; i < 3; ++i)
            ids[i] = f->vertex(i)->info();
        auto q = CGAL::centroid(points[ids[0]], points[ids[1]], points[ids[2]]);
        double floor = top;
        for (auto& [z, loops] : rings) {
            bool inside = false;
            for (auto& loop : loops)
                if (CGAL::bounded_side_2(loop.begin(), loop.end(), q, K()) == CGAL::ON_BOUNDED_SIDE)
                    inside = !inside;
            if (inside) {
                floor = z;
                break;
            }
        }
        int strip = 0;
        if (ramp && q.y() > circle[0].y() && q.y() < circle[half].y()) {
            strip = 1;
            while (strip < half && circle[strip].y() < q.y())
                ++strip;
        }
        auto height = [&](XY p) {
            auto a = circle[strip - 1], b = circle[strip];
            double left = a.x() + (b.x() - a.x()) * ((p.y() - a.y()) / (b.y() - a.y()));
            return origin.z + ramp->d.z * ((p.x() - left) / run);
        };
        // The integer polygon union rounds line intersections to its grid.
        // At the ramp endpoints that can leave a sub-grid sliver between
        // the disk and the first/last strip. Clamp it to the endpoint depth.
        const double slack = strip ? 2 * ramp->d.z / run : 0;
        bool incline = strip && height(q) >= origin.z - slack &&
                       height(q) <= origin.z + ramp->d.z + slack && height(q) < floor;
        if (!incline && floor >= top) continue;
        for (int i = 0; i < 3; ++i) {
            roof[i] = vertex(ids[i], top);
            double z = incline ? std::clamp(height(points[ids[i]]), origin.z, origin.z + ramp->d.z)
                               : floor;
            base[i] = vertex(ids[i], z);
        }
        mesh.triangles.push_back(roof);
        mesh.triangles.push_back({base[0], base[2], base[1]});
        for (int i = 0; i < 3; ++i) {
            int j = (i + 1) % 3;
            sides.emplace((Edge(ids[i]) << 32) | ids[j], Side{ids[i], ids[j], base[i], base[j]});
        }
    }
    // Only bridge unequal floors. Split wall ends at every incident height
    // so a ledge terminating at the outer wall leaves no T-junction.
    for (auto& [id, s] : sides) {
        auto other = sides.find((Edge(s.b) << 32) | s.a);
        Id upperA = other == sides.end() ? columns[s.a].rbegin()->second : other->second.v;
        Id upperB = other == sides.end() ? columns[s.b].rbegin()->second : other->second.u;
        auto z = [&](Id i) { return mesh.vertices[i].z; };
        if (z(upperA) < z(s.u) || z(upperB) < z(s.v)) continue;
        Id prev = s.v;
        for (auto [h, i] : columns[s.b])
            if (h > z(s.v) && h <= z(upperB)) {
                mesh.triangles.push_back({s.u, prev, i});
                prev = i;
            }
        prev = s.u;
        for (auto [h, i] : columns[s.a])
            if (h > z(s.u) && h <= z(upperA)) {
                mesh.triangles.push_back({prev, upperB, i});
                prev = i;
            }
    }
    return mesh;
}
TriMesh finishSweep(const std::vector<LocalStockTrim::Stroke>& input, double top) {
    using Stroke = LocalStockTrim::Stroke;
    std::vector<Stroke> paths;
    // The entire chord footprint is inside a deeper disk iff both end
    // disks fit. This retires the earlier turns of a finished helical bore.
    std::vector<const Stroke*> disks;
    for (auto& s : input)
        if (s.d == Vec3{}) disks.push_back(&s);
    for (auto& s : input) {
        bool hidden = false;
        for (auto disk : disks) {
            const auto& hole = *disk;
            if (hole.radius <= s.radius || hole.p.z > s.p.z) continue;
            auto inside = [&](Vec3 q) {
                return std::hypot(q.x - hole.p.x, q.y - hole.p.y) + s.radius <= hole.radius + 1e-6;
            };
            if (inside(s.p) && inside(s.p + s.d)) {
                hidden = true;
                break;
            }
        }
        if (!hidden) paths.push_back(s);
    }
    int ramps = 0;
    for (auto& s : paths)
        if (s.d.z != 0) ++ramps;

    if (paths.empty() || paths.size() > 512 || ramps > 80) return {};
    return terraceSweep(paths, top);
}
bool subtractLocalSweep(const TriMesh& stock, const TriMesh& tool, TriMesh& out) {
    try {
        return subtract(stock, tool, out);
    } catch (const std::exception&) {
        return false;
    }
}
} // namespace camx::sim
#endif
