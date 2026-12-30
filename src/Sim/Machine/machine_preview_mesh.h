#pragma once

#include "Sim/Chunk/chunk.h"
#include "Sim/Machine/machine_cutting.h"
#include "Sim/Stock/stock_surface_index.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <unordered_map>
#include <vector>

namespace camx::sim::machine_detail {

// 仅登记实际参与切削的球刀段。按球心轨迹和瞬时刀轴求球头/圆柱刃
// 的局部切平面，不假设刀轴平行 Z。写入与并行分块重建分阶段执行。
class BallContacts {
    struct Sweep {
        Vec3 center, feed, axis, turn;
        double radius, height;
    };
    std::vector<Sweep> sweeps_;
    std::unordered_map<ChunkCoord, std::vector<std::size_t>, ChunkCoordHash> bins_;
    StockSurfaceIndex stock_;
    double step_;
    static constexpr double pitch = 8.0;
    static ChunkCoord bin(Vec3 p) {
        return {int(std::floor(p.x / pitch)), int(std::floor(p.y / pitch)),
                int(std::floor(p.z / pitch))};
    }

  public:
    struct Contact {
        Vec3 normal{};
        bool cut = false;
    };
    BallContacts(const TriMesh& mesh, double step) : step_(step) {
        stock_.build(mesh, std::min(0.01, 0.02 * step));
    }
    void add(const MachineCutSegment& segment) {
        double r = segment.tool.cornerRadius;
        if (r <= 0 || std::abs(segment.tool.diameter - 2 * r) > 1e-6) return;
        const auto& a = segment.start;
        const auto& b = segment.end;
        Vec3 ca = a.tipPosition + a.toolAxis * r, cb = b.tipPosition + b.toolAxis * r;
        double h = segment.tool.length - r;
        if (h <= 0) return;
        Vec3 low = ca, high = ca;
        for (Vec3 p : {cb, ca + a.toolAxis * h, cb + b.toolAxis * h})
            for (int k = 0; k < 3; ++k) {
                low[k] = std::min(low[k], p[k]);
                high[k] = std::max(high[k], p[k]);
            }
        double margin = r + step_;
        for (int k = 0; k < 3; ++k) {
            low[k] = std::max(low[k] - margin, stock_.bounds().min[k] - step_);
            high[k] = std::min(high[k] + margin, stock_.bounds().max[k] + step_);
            if (low[k] > high[k]) return;
        }
        auto lo = bin(low), hi = bin(high);
        // 超长快移及异常刀具不用于显示修棱。
        if ((double(hi.x) - lo.x + 1) * (double(hi.y) - lo.y + 1) * (double(hi.z) - lo.z + 1) >
            4096)
            return;
        auto id = sweeps_.size();
        sweeps_.push_back({ca, cb - ca, a.toolAxis, b.toolAxis - a.toolAxis, r, h});
        for (int x = lo.x; x <= hi.x; ++x)
            for (int y = lo.y; y <= hi.y; ++y)
                for (int z = lo.z; z <= hi.z; ++z)
                    bins_[{x, y, z}].push_back(id);
    }
    bool empty() const { return sweeps_.empty(); }
    Contact at(Vec3 p) const {
        auto it = bins_.find(bin(p));
        if (it == bins_.end()) return {};
        Vec3 normal;
        if (stock_.onSurface(p, {}, &normal)) return {normal, false};
        double best = std::min(0.04, 0.08 * step_);
        Contact result;
        for (auto id : it->second) {
            const auto& s = sweeps_[id];
            Vec3 offset = p - s.center;
            double z = std::clamp(offset.dot(s.axis), 0., s.height);
            Vec3 v = s.feed + s.turn * z;
            double t =
                std::clamp((offset - s.axis * z).dot(v) / std::max(1e-18, v.lengthSq()), 0., 1.);
            Vec3 axis = (s.axis + s.turn * t).normalized();
            Vec3 d = offset - s.feed * t;
            double u = d.dot(axis);
            if (u >= s.height) continue;
            d = d - axis * std::max(0., u);
            const double dist = d.length();
            const double err = std::abs(dist - s.radius);
            if (err < best && dist > 1e-9) {
                result = {d / dist, true};
                best = err;
            }
        }
        return result;
    }
};

// 在裁剪后的实际三角形上处理短边。毛坯按全局位置共享顶点，切削块
// 单独处理时只允许内部点折叠，块边界上的折线留给接缝处理。
class PreviewMesh {
    using Id = std::uint32_t;
    struct Face {
        std::array<Id, 3> v;
        ChunkMesh* owner;
        Vec3 normal;
    };
    struct Vertex {
        Vec3 p;
        std::vector<Id> faces;
        int planes = 0;
        double error = 0;
        bool crease = false;
    };
    std::map<std::array<float, 3>, Id> index_;
    std::vector<Vertex> vertices_;
    std::vector<Face> faces_;
    std::vector<ChunkMesh*> owners_;
    Vec3 origin_{};
    double size_ = 0;

    static double quality(Vec3 a, Vec3 b, Vec3 c) {
        const Vec3 u = b - a, v = c - a;
        const double scale = std::max({u.lengthSq(), v.lengthSq(), (v - u).lengthSq()});
        return scale > 0 ? u.cross(v).length() / scale : 0;
    }

    // 检查一环闭合性、公共邻点和新三角形方向。误差按原点到新面的
    // 垂距累计，而不是按切向移动距离估算。
    bool collapse(Id from, Id to, double tol, double maxEdge) {
        auto& a = vertices_[from];
        auto& b = vertices_[to];
        if (a.crease || a.faces.size() < 3 || a.faces.size() > 24 || b.faces.size() > 24)
            return false;
        for (int k = 0; k < 3; ++k)
            if ((a.planes & (1 << k)) && std::abs(a.p[k] - b.p[k]) > 1e-5) return false;
        std::array<Id, 48> neighbors{};
        int count = 0, removed = 0;
        std::array<Id, 2> opposite{};
        double error = 0;
        double oldWorst = 1, newWorst = 1;
        for (Id f : a.faces) {
            const auto& t = faces_[f].v;
            int k = t[0] == from ? 0 : t[1] == from ? 1 : 2;
            Id i = t[(k + 1) % 3], j = t[(k + 2) % 3];
            neighbors[count++] = i;
            neighbors[count++] = j;
            const Vec3 p = vertices_[i].p, q = vertices_[j].p;
            oldWorst = std::min(oldWorst, quality(a.p, p, q));
            if (i == to || j == to) {
                if (removed == 2) return false;
                opposite[removed++] = i == to ? j : i;
                continue;
            }
            Vec3 n = (p - b.p).cross(q - b.p);
            double len = n.length();
            if (len < 1e-12 || n.dot(faces_[f].normal) < 0.96 * len) return false;
            error = std::max(error, std::abs(n.dot(a.p - b.p)) / len);
            if (error + a.error > tol) return false;
            if ((p - b.p).lengthSq() > maxEdge || (q - b.p).lengthSq() > maxEdge) return false;
            newWorst = std::min(newWorst, quality(b.p, p, q));
        }
        if (removed != 2 || opposite[0] == opposite[1] || newWorst < 0.0001 ||
            newWorst < std::min(0.23, oldWorst * 0.95))
            return false;
        std::sort(neighbors.begin(), neighbors.begin() + count);
        for (int k = 0; k < count; k += 2)
            if (neighbors[k] != neighbors[k + 1] || (k && neighbors[k] == neighbors[k - 1]))
                return false;
        for (Id f : b.faces) {
            int shared = 0;
            for (Id j : faces_[f].v) {
                if (j == to || j == from) continue;
                if (j == opposite[0] || j == opposite[1])
                    ++shared;
                else if (std::binary_search(neighbors.begin(), neighbors.begin() + count, j))
                    return false;
            }
            if (shared == 2 && a.faces.size() == 3) return false;
        }
        for (Id f : a.faces) {
            auto& face = faces_[f];
            if (std::find(face.v.begin(), face.v.end(), to) != face.v.end()) {
                for (Id i : face.v)
                    if (i != from) {
                        auto& ids = vertices_[i].faces;
                        ids.erase(std::find(ids.begin(), ids.end(), f));
                    }
                face.owner = nullptr;
            } else {
                for (Id& i : face.v)
                    if (i == from) i = to;
                b.faces.push_back(f);
            }
        }
        b.error = std::max(b.error, a.error + error);
        a.faces.clear();
        return true;
    }

  public:
    void add(ChunkMesh& m, const Vec3& origin, double size) {
        origin_ = origin;
        size_ = size;
        owners_.push_back(&m);
        for (std::size_t f = 0; f + 2 < m.indices.size(); f += 3) {
            std::array<Id, 3> t{};
            for (int j = 0; j < 3; ++j) {
                const auto& v = m.vertices[m.indices[f + j]];
                auto [it, fresh] =
                    index_.try_emplace({v.px, v.py, v.pz}, static_cast<Id>(vertices_.size()));
                if (fresh) {
                    Vertex vertex{{v.px, v.py, v.pz}};
                    for (int k = 0; k < 3; ++k)
                        if (std::abs(std::remainder(vertex.p[k] - origin[k], size)) < 2e-5)
                            vertex.planes |= 1 << k;
                    vertices_.push_back(vertex);
                }
                t[j] = it->second;
            }
            Vec3 a = vertices_[t[0]].p;
            Vec3 n = (vertices_[t[1]].p - a).cross(vertices_[t[2]].p - a);
            if (n.lengthSq() < 1e-24) continue;
            for (Id i : t)
                vertices_[i].faces.push_back(static_cast<Id>(faces_.size()));
            faces_.push_back({t, &m, n.normalized()});
        }
    }

    // 两个同块近共面三角形的公共对角线只翻转一次。新剖分必须提高
    // 较差一面的最小高度/最长边，且不得跨棱、改变边界或产生已有边。
    bool improveDiagonals(double tol) {
        std::vector<char> done(faces_.size());
        bool changed = false;
        for (Id f = 0; f < faces_.size(); ++f) {
            auto& left = faces_[f];
            if (!left.owner || done[f]) continue;
            for (int k = 0; k < 3; ++k) {
                Id a = left.v[k], b = left.v[(k + 1) % 3], c = left.v[(k + 2) % 3];
                if (vertices_[a].crease && vertices_[b].crease) continue;
                Id other = 0, d = 0;
                int count = 0;
                for (Id g : vertices_[a].faces) {
                    if (g == f) continue;
                    const auto& t = faces_[g].v;
                    for (int j = 0; j < 3; ++j)
                        if (t[j] == b && t[(j + 1) % 3] == a) {
                            ++count;
                            other = g;
                            d = t[(j + 2) % 3];
                        }
                }
                if (count != 1 || other <= f || done[other] || d == c) continue;
                auto& right = faces_[other];
                if (left.owner != right.owner) continue;
                Vec3 p = vertices_[a].p, q = vertices_[b].p, r = vertices_[c].p, s = vertices_[d].p;
                Vec3 n = (q - p).cross(r - p).normalized();
                if (std::abs((s - p).dot(n)) > tol) continue;
                Vec3 m = (p - q).cross(s - q).normalized();
                if (n.dot(m) < 0.995 || std::abs((r - q).dot(m)) > tol) continue;
                if ((p - r).cross(s - r).dot(n) <= 1e-12 || (s - r).cross(q - r).dot(n) <= 1e-12)
                    continue;
                double before = std::min(quality(p, q, r), quality(q, p, s));
                double after = std::min(quality(r, p, s), quality(r, s, q));
                if (after < 1.10 * before) continue;
                bool exists = false;
                for (Id g : vertices_[c].faces) {
                    const auto& t = faces_[g].v;
                    if (std::find(t.begin(), t.end(), d) != t.end()) exists = true;
                }
                if (exists) continue;
                auto remove = [&](Id i, Id face) {
                    auto& ids = vertices_[i].faces;
                    ids.erase(std::find(ids.begin(), ids.end(), face));
                };
                remove(b, f);
                remove(a, other);
                vertices_[d].faces.push_back(f);
                vertices_[c].faces.push_back(other);
                left.v = {c, a, d};
                right.v = {c, d, b};
                done[f] = done[other] = true;
                changed = true;
                break;
            }
        }
        return changed;
    }

    // 仅在折角附近查询刀具扫掠面。将跨过两片曲面的网格边中较近的
    // 一个端点移到两切平面的交线，保留拓扑，禁止翻面及移动块界点。
    std::size_t sharpen(const BallContacts& field, double step) {
        if (field.empty()) return 0;
        std::vector<char> query(vertices_.size());
        for (const auto& v : vertices_) {
            if (v.faces.empty()) continue;
            Vec3 n = faces_[v.faces.front()].normal;
            for (Id f : v.faces)
                if (std::abs(faces_[f].normal.dot(n)) < 0.975) {
                    for (Id j : v.faces)
                        for (Id i : faces_[j].v)
                            query[i] = true;
                    break;
                }
        }
        std::vector<BallContacts::Contact> samples(vertices_.size());
        for (Id i = 0; i < vertices_.size(); ++i)
            if (query[i]) samples[i] = field.at(vertices_[i].p);
        struct Move {
            Vec3 delta{};
            double cost = 1e30;
        };
        std::vector<Move> moves(vertices_.size());
        for (const auto& face : faces_)
            for (int k = 0; k < 3; ++k) {
                Id i = face.v[k], j = face.v[(k + 1) % 3];
                const auto& a = samples[i];
                const auto& b = samples[j];
                if (!a.cut && !b.cut) continue;
                Vec3 u = a.normal, v = b.normal;
                if (u.lengthSq() < 0.9 || v.lengthSq() < 0.9) continue;
                double c = u.dot(v);
                if (std::abs(c) > 0.94) continue;
                Vec3 edge = vertices_[j].p - vertices_[i].p;
                // 排除光滑球面上采样跨度造成的法向变化。
                if (a.cut && b.cut && (edge.dot(u) < 0 || edge.dot(v) > 0)) continue;
                Vec3 di = (v - u * c) * (edge.dot(v) / (1 - c * c));
                Vec3 dj = (u - v * c) * (-edge.dot(u) / (1 - c * c));
                Id target = di.lengthSq() < dj.lengthSq() ? i : j;
                Vec3 delta = target == i ? di : dj;
                double d = delta.lengthSq();
                if (vertices_[target].planes || d > 0.25 * step * step ||
                    d > 0.55 * edge.lengthSq())
                    continue;
                if (d < moves[target].cost) moves[target] = {delta, d};
            }
        std::size_t count = 0;
        for (Id i = 0; i < moves.size(); ++i) {
            if (moves[i].cost == 1e30) continue;
            auto& vertex = vertices_[i];
            Vec3 p = vertex.p + moves[i].delta;
            bool crossesPlane = false;
            for (int k = 0; k < 3; ++k)
                if (std::floor((p[k] - origin_[k]) / size_) !=
                    std::floor((vertex.p[k] - origin_[k]) / size_))
                    crossesPlane = true;
            if (crossesPlane) continue;
            bool valid = true;
            for (Id f : vertex.faces) {
                auto t = faces_[f].v;
                int k = t[0] == i ? 0 : t[1] == i ? 1 : 2;
                Vec3 a = vertices_[t[(k + 1) % 3]].p, b = vertices_[t[(k + 2) % 3]].p;
                Vec3 n = (a - p).cross(b - p);
                if (n.dot(faces_[f].normal) < 0.65 * n.length() ||
                    quality(p, a, b) < std::min(0.06, quality(vertex.p, a, b))) {
                    valid = false;
                    break;
                }
            }
            if (!valid) continue;
            vertex.p = p;
            vertex.crease = true;
            ++count;
        }
        return count;
    }
    void optimize(double tolerance, double spacing, bool stock, const BallContacts* field = nullptr,
                  double step = 0) {
        struct Candidate {
            double d;
            Id a, b;
        };
        std::vector<Candidate> edges;
        bool changed = field && sharpen(*field, step) > 0;
        edges.reserve(faces_.size() * 2);
        const double limit = spacing * spacing;
        for (const auto& face : faces_)
            for (int k = 0; k < 3; ++k) {
                Id a = face.v[k], b = face.v[(k + 1) % 3];
                if (a > b) std::swap(a, b);
                double d = (vertices_[a].p - vertices_[b].p).lengthSq();
                if (d <= limit) edges.push_back({d, a, b});
            }
        std::sort(edges.begin(), edges.end(), [](const auto& a, const auto& b) {
            if (a.d != b.d) return a.d < b.d;
            return a.a == b.a ? a.b < b.b : a.a < b.a;
        });
        Id lastA = ~0u, lastB = ~0u;
        for (auto [d, a, b] : edges) {
            if (lastA == a && lastB == b) continue;
            lastA = a;
            lastB = b;
            if (vertices_[a].faces.empty() || vertices_[b].faces.empty()) continue;
            const double maxEdge = stock ? 1e30 : 4 * limit;
            if ((!vertices_[a].planes || stock) && collapse(a, b, tolerance, maxEdge))
                changed = true;
            else if ((!vertices_[b].planes || stock) && collapse(b, a, tolerance, maxEdge))
                changed = true;
        }
        if (improveDiagonals(tolerance * 0.5)) changed = true;
        if (!changed) return;
        for (auto* m : owners_) {
            m->vertices.clear();
            m->indices.clear();
        }
        for (const auto& face : faces_)
            if (face.owner) {
                auto& m = *face.owner;
                const auto& t = face.v;
                Vec3 a = vertices_[t[0]].p;
                Vec3 n = (vertices_[t[1]].p - a).cross(vertices_[t[2]].p - a).normalized();
                for (Id i : t) {
                    Vec3 p = vertices_[i].p;
                    m.indices.push_back(static_cast<Id>(m.vertices.size()));
                    m.vertices.push_back(
                        {float(p.x), float(p.y), float(p.z), float(n.x), float(n.y), float(n.z)});
                }
            }
    }
};
} // namespace camx::sim::machine_detail
