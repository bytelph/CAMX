#include "Sim/Export/chunk_simplify.h"

#include "Sim/Export/chunk_simplify_internal.h"
#include "Sim/Export/export_mesh_capture.h"
#include "Sim/Render/chunk_edge_stitch.h"
#include "Sim/Export/mesh_simplify.h"
#include "Sim/Common/geometry_tolerance.h"

#include <CGAL/AABB_traits_3.h>
#include <CGAL/AABB_tree.h>
#include <CGAL/AABB_triangle_primitive_3.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/Surface_mesh_simplification/Policies/Edge_collapse/Bounded_normal_change_filter.h>
#include <CGAL/Surface_mesh_simplification/Policies/Edge_collapse/Constrained_placement.h>
#include <CGAL/Surface_mesh_simplification/Policies/Edge_collapse/GarlandHeckbert_plane_policies.h>
#include <CGAL/Surface_mesh_simplification/Policies/Edge_collapse/Polyhedral_envelope_filter.h>
#include <CGAL/Surface_mesh_simplification/edge_collapse.h>
#include <CGAL/Vector_3.h>
#include <CGAL/boost/graph/Euler_operations.h>
#include <CGAL/boost/graph/helpers.h>
#include <CGAL/boost/graph/properties.h>
#include <CGAL/number_utils.h>
#include <CGAL/Polygon_mesh_processing/manifoldness.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/repair_polygon_soup.h>
#include <CGAL/Polygon_mesh_processing/self_intersections.h>

#include <boost/graph/graph_traits.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

namespace camx::sim {
namespace {

namespace PMP = CGAL::Polygon_mesh_processing;
namespace SMS = CGAL::Surface_mesh_simplification;
using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
using Point3 = Kernel::Point_3;
using SurfaceMesh = CGAL::Surface_mesh<Point3>;
using FaceDesc = boost::graph_traits<SurfaceMesh>::face_descriptor;
using EdgeDesc = boost::graph_traits<SurfaceMesh>::edge_descriptor;
using VertexDesc = boost::graph_traits<SurfaceMesh>::vertex_descriptor;
using HalfedgeDesc = boost::graph_traits<SurfaceMesh>::halfedge_descriptor;
using Clock = std::chrono::steady_clock;
constexpr double kPi = 3.14159265358979323846;

double msSince(Clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

double maxAbsOf(const std::vector<Vec3>& verts) {
    double m = 0.0;
    for (const Vec3& p : verts) {
        m = std::max({m, std::fabs(p.x), std::fabs(p.y), std::fabs(p.z)});
    }
    return m;
}

Kernel::Vector_3 faceNormal(const SurfaceMesh& sm, FaceDesc f) {
    const auto h = sm.halfedge(f);
    const Point3& p0 = sm.point(sm.target(h));
    const Point3& p1 = sm.point(sm.target(sm.next(h)));
    const Point3& p2 = sm.point(sm.target(sm.next(sm.next(h))));
    Kernel::Vector_3 n = CGAL::cross_product(p1 - p0, p2 - p0);
    const double len2 = CGAL::to_double(n.squared_length());
    if (!(len2 > 1e-24)) return Kernel::Vector_3(0, 0, 0);
    return n * (1.0 / std::sqrt(len2));
}

bool validateOpenChunk(const SurfaceMesh& sm, std::string* why) {
    if (sm.number_of_faces() == 0) {
        if (why) *why = "块网格为空";
        return false;
    }
    if (!CGAL::is_triangle_mesh(sm)) {
        if (why) *why = "块网格不是三角网格";
        return false;
    }
    if (!CGAL::is_valid_polygon_mesh(sm)) {
        if (why) *why = "块网格无效";
        return false;
    }
    for (auto f : sm.faces()) {
        const auto h = sm.halfedge(f);
        const Point3& p0 = sm.point(sm.target(h));
        const Point3& p1 = sm.point(sm.target(sm.next(h)));
        const Point3& p2 = sm.point(sm.target(sm.next(sm.next(h))));
        const Kernel::Vector_3 cr = CGAL::cross_product(p1 - p0, p2 - p0);
        if (!(CGAL::to_double(cr.squared_length()) > 4e-24)) {
            if (why) *why = "块网格包含退化三角形";
            return false;
        }
    }
    std::vector<HalfedgeDesc> nmv;
    PMP::non_manifold_vertices(sm, std::back_inserter(nmv));
    if (!nmv.empty()) {
        if (why) *why = "块网格存在非流形顶点";
        return false;
    }
    return true;
}

using Key3 = std::array<long long, 3>;
Key3 pointKey(const Point3& p) {
    return {std::llround(p.x() * 1e9), std::llround(p.y() * 1e9),
            std::llround(p.z() * 1e9)};
}

// 跨 Chunk 的全局特征棱提示（用于区分直线阶梯槽壁与圆弧轮廓）。
using HintKey = std::array<long long, 3>;
HintKey hintKeyOf(const Vec3& p) {
    // 1e-4 mm 量化兼容 float 坐标跨 Chunk 拼接，远小于 Dexel 采样步长。
    return {std::llround(p.x * 1e4), std::llround(p.y * 1e4),
            std::llround(p.z * 1e4)};
}
HintKey hintKeyOf(const Point3& p) {
    return hintKeyOf(Vec3{p.x(), p.y(), p.z()});
}
using HintEdgeKey = std::pair<HintKey, HintKey>;
HintEdgeKey hintEdgeKey(HintKey a, HintKey b) {
    if (b < a) std::swap(a, b);
    return {a, b};
}
struct GlobalFeatureHints {
    // true = 整条特征折线近似直线（可压平）；false = 圆弧/弯曲轮廓（保留）。
    std::map<HintEdgeKey, bool> edgeStraight;
};

struct BoundarySig {
    std::vector<Key3> vertices;
    std::vector<std::pair<Key3, Key3>> edges;
    bool operator==(const BoundarySig& o) const {
        return vertices == o.vertices && edges == o.edges;
    }
};

BoundarySig boundarySignature(const SurfaceMesh& sm) {
    BoundarySig sig;
    for (auto e : sm.edges()) {
        const auto h = sm.halfedge(e);
        if (sm.face(h) != SurfaceMesh::null_face() &&
            sm.face(sm.opposite(h)) != SurfaceMesh::null_face()) {
            continue;
        }
        Key3 a = pointKey(sm.point(sm.source(h)));
        Key3 b = pointKey(sm.point(sm.target(h)));
        sig.vertices.push_back(a);
        sig.vertices.push_back(b);
        if (b < a) std::swap(a, b);
        sig.edges.emplace_back(a, b);
    }
    std::sort(sig.vertices.begin(), sig.vertices.end());
    sig.vertices.erase(std::unique(sig.vertices.begin(), sig.vertices.end()),
                       sig.vertices.end());
    std::sort(sig.edges.begin(), sig.edges.end());
    sig.edges.erase(std::unique(sig.edges.begin(), sig.edges.end()), sig.edges.end());
    return sig;
}

Vec3 toVec3(const Point3& p) { return Vec3{p.x(), p.y(), p.z()}; }

// b 是否位于线段 a-c 的直线上（a-b-c 共线且 b 在中间）。
// 容差需兼容 Dexel 重建交点的微小抖动（近似共线的槽边折线），同时远小于真实
// 曲率边界相邻段的转角。
constexpr double kStraightCrossTol = 5e-3;
constexpr double kStraightCosTol = -0.9999;
// 边界顶点折叠使用更严格的共线判定：避免圆弧/折线边界上的近似共线点被相邻块
// 以不同顺序折叠而破坏共享边界一致性。
constexpr double kBoundaryCollinearCrossTol = 1e-5;
constexpr double kBoundaryCollinearCosTol = -0.9999999;
bool isStrictlyCollinearThrough(const Point3& a, const Point3& b, const Point3& c) {
    const Vec3 e1 = toVec3(a) - toVec3(b);
    const Vec3 e2 = toVec3(c) - toVec3(b);
    const double l1 = e1.length();
    const double l2 = e2.length();
    if (!(l1 > 1e-12) || !(l2 > 1e-12)) return false;
    const double cosA = e1.dot(e2) / (l1 * l2);
    const double crossN = e1.cross(e2).length() / (l1 * l2);
    return crossN <= kBoundaryCollinearCrossTol && cosA <= kBoundaryCollinearCosTol;
}
bool isStraightThroughVec(const Vec3& a, const Vec3& b, const Vec3& c) {
    const Vec3 e1 = a - b;
    const Vec3 e2 = c - b;
    const double l1 = e1.length();
    const double l2 = e2.length();
    if (!(l1 > 1e-12) || !(l2 > 1e-12)) return false;
    const double cosA = e1.dot(e2) / (l1 * l2);
    const double crossN = e1.cross(e2).length() / (l1 * l2);
    return crossN <= kStraightCrossTol && cosA <= kStraightCosTol;
}

bool isStraightThrough(const Point3& a, const Point3& b, const Point3& c) {
    return isStraightThroughVec(toVec3(a), toVec3(b), toVec3(c));
}

// 对密集显示简化后的共面三角片做 Delaunay 边翻转：顶点集合与边界完全不变
// （圆弧轮廓保持原样），但把 QEM 折叠顺序产生的大扇形（同一角点连向大量密集
// 边界点、近重合边）翻成角度更均衡的三角化。
template <typename EdgeMap, typename FaceMap>
void flipPlanarDelaunay(SurfaceMesh& sm, const EdgeMap& ecm,
                        const FaceMap& denseMap) {
    for (int pass = 0; pass < 64; ++pass) {
        bool flippedAny = false;
        std::vector<EdgeDesc> edges;
        edges.reserve(sm.number_of_edges());
        for (auto e : sm.edges()) edges.push_back(e);
        for (EdgeDesc e : edges) {
            if (get(ecm, e)) continue;
            const auto h = sm.halfedge(e);
            const auto oh = sm.opposite(h);
            const FaceDesc f1 = sm.face(h);
            const FaceDesc f2 = sm.face(oh);
            if (f1 == SurfaceMesh::null_face() ||
                f2 == SurfaceMesh::null_face())
                continue;
            if (!denseMap[f1] || !denseMap[f2]) continue;
            const VertexDesc a = sm.source(h);
            const VertexDesc b = sm.target(h);
            const VertexDesc c = sm.target(sm.next(h));
            const VertexDesc d = sm.target(sm.next(oh));
            if (c == d || c == a || c == b || d == a || d == b) continue;
            const Vec3 pa = toVec3(sm.point(a));
            const Vec3 pb = toVec3(sm.point(b));
            const Vec3 pc = toVec3(sm.point(c));
            const Vec3 pd = toVec3(sm.point(d));
            const Vec3 n1 = (pb - pa).cross(pc - pa);
            const Vec3 n2 = (pa - pb).cross(pd - pb);
            const double l1 = n1.length();
            const double l2 = n2.length();
            if (!(l1 > 1e-12) || !(l2 > 1e-12)) continue;
            const Vec3 N = n1 * (1.0 / l1);
            if (n2.dot(N) < (1.0 - 1e-7) * l2) continue; // 仅处理同向共面邻面
            const auto orient = [&](const Vec3& p, const Vec3& q,
                                    const Vec3& r) {
                return (q - p).cross(r - p).dot(N);
            };
            const double epsArea = 1e-9;
            // 四边形边界顺序 [a,d,b,c] 严格凸才可翻转（新对角线 c-d 在内部）。
            if (!(orient(pa, pd, pb) > epsArea &&
                  orient(pd, pb, pc) > epsArea &&
                  orient(pb, pc, pa) > epsArea &&
                  orient(pc, pa, pd) > epsArea))
                continue;
            const Vec3 ref =
                std::fabs(N.x) < 0.9 ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 1.0, 0.0};
            Vec3 U = N.cross(ref);
            U = U.normalized();
            const Vec3 V = N.cross(U);
            auto proj = [&](const Vec3& p) {
                return std::pair<double, double>{p.dot(U), p.dot(V)};
            };
            const auto A = proj(pa);
            const auto B = proj(pb);
            const auto C = proj(pc);
            const auto D = proj(pd);
            const double ax = A.first - D.first;
            const double ay = A.second - D.second;
            const double bx = B.first - D.first;
            const double by = B.second - D.second;
            const double cx = C.first - D.first;
            const double cy = C.second - D.second;
            const double a2 = ax * ax + ay * ay;
            const double b2 = bx * bx + by * by;
            const double c2 = cx * cx + cy * cy;
            const double incircle = a2 * (bx * cy - by * cx) -
                                    b2 * (ax * cy - ay * cx) +
                                    c2 * (ax * by - ay * bx);
            const double scale = std::max(
                {1.0, (pb - pa).length(), (pc - pb).length(),
                 (pc - pa).length(), (pd - pa).length(), (pd - pb).length()});
            if (incircle <= 1e-9 * scale * scale * scale * scale) continue;
            CGAL::Euler::flip_edge(h, sm);
            flippedAny = true;
        }
        if (!flippedAny) break;
    }
}

bool pointOnClosedSegment(const Vec3& p, const Vec3& a, const Vec3& b) {
    const Vec3 da = p - a;
    const Vec3 db = p - b;
    if (da.lengthSq() <= 1e-24 || db.lengthSq() <= 1e-24) return true;
    return isStraightThroughVec(a, p, b);
}

using Key3Pair = std::pair<Key3, Key3>;
Key3Pair canonicalEdgeKey(Key3 a, Key3 b) {
    if (b < a) std::swap(a, b);
    return {a, b};
}

struct BoundaryGeometry {
    std::map<Key3, Vec3> points;
    std::set<Key3Pair> edges;
    std::map<Key3, std::vector<Key3>> adjacency;
};

BoundaryGeometry collectBoundaryGeometry(const SurfaceMesh& sm) {
    BoundaryGeometry g;
    for (auto e : sm.edges()) {
        const auto h = sm.halfedge(e);
        if (sm.face(h) != SurfaceMesh::null_face() &&
            sm.face(sm.opposite(h)) != SurfaceMesh::null_face()) {
            continue;
        }
        const Point3& pa = sm.point(sm.source(h));
        const Point3& pb = sm.point(sm.target(h));
        const Key3 ka = pointKey(pa);
        const Key3 kb = pointKey(pb);
        if (g.points.find(ka) == g.points.end())
            g.points.emplace(ka, Vec3{pa.x(), pa.y(), pa.z()});
        if (g.points.find(kb) == g.points.end())
            g.points.emplace(kb, Vec3{pb.x(), pb.y(), pb.z()});
        g.edges.insert(canonicalEdgeKey(ka, kb));
        g.adjacency[ka].push_back(kb);
        g.adjacency[kb].push_back(ka);
    }
    for (auto& kv : g.adjacency) {
        std::vector<Key3>& nbrs = kv.second;
        std::sort(nbrs.begin(), nbrs.end());
        nbrs.erase(std::unique(nbrs.begin(), nbrs.end()), nbrs.end());
    }
    return g;
}

// 验证简化后的边界与原始边界几何完全一致：允许移除共线直边上的中间点，
// 但所有拐角/特征点保留，且输出边界每条边都精确落在原始边界折线上。
bool boundaryGeometryPreserved(const BoundaryGeometry& base,
                               const BoundaryGeometry& out,
                               const std::vector<Key3>& protectedKeys) {
    if (base.edges.empty() && out.edges.empty()) return true;
    for (const auto& kv : out.points) {
        if (base.points.find(kv.first) == base.points.end()) return false;
    }
    for (const Key3& k : protectedKeys) {
        if (out.points.find(k) == out.points.end()) return false;
    }
    for (const Key3Pair& oe : out.edges) {
        const Key3& a = oe.first;
        const Key3& b = oe.second;
        if (base.edges.find(oe) != base.edges.end()) continue;
        const auto paIt = base.points.find(a);
        const auto pbIt = base.points.find(b);
        if (paIt == base.points.end() || pbIt == base.points.end()) return false;
        const auto adjA = base.adjacency.find(a);
        if (adjA == base.adjacency.end()) return false;
        bool foundPath = false;
        for (const Key3& first : adjA->second) {
            Key3 prev = a;
            Key3 cur = first;
            const std::size_t limit = base.points.size() + 2;
            for (std::size_t step = 0; step < limit; ++step) {
                if (cur == b) {
                    foundPath = true;
                    break;
                }
                const auto curIt = base.points.find(cur);
                if (curIt == base.points.end()) break;
                if (!pointOnClosedSegment(curIt->second, paIt->second, pbIt->second))
                    break;
                const auto adj = base.adjacency.find(cur);
                if (adj == base.adjacency.end() || adj->second.size() != 2u) break;
                const Key3 next =
                    (adj->second[0] == prev) ? adj->second[1] : adj->second[0];
                if (next == prev) break;
                prev = cur;
                cur = next;
            }
            if (foundPath) break;
        }
        if (!foundPath) return false;
    }
    for (const Key3Pair& be : base.edges) {
        const auto puIt = base.points.find(be.first);
        const auto pvIt = base.points.find(be.second);
        if (puIt == base.points.end() || pvIt == base.points.end()) return false;
        bool covered = false;
        for (const Key3Pair& oe : out.edges) {
            const auto paIt = base.points.find(oe.first);
            const auto pbIt = base.points.find(oe.second);
            if (paIt == base.points.end() || pbIt == base.points.end()) continue;
            if (pointOnClosedSegment(puIt->second, paIt->second, pbIt->second) &&
                pointOnClosedSegment(pvIt->second, paIt->second, pbIt->second)) {
                covered = true;
                break;
            }
        }
        if (!covered) return false;
    }
    return true;
}

template <typename EdgeMap>
bool vertexIncidentConstrainedEdge(VertexDesc v, const SurfaceMesh& sm,
                                   const EdgeMap& ecm) {
    for (auto h : halfedges_around_target(v, sm)) {
        if (get(ecm, edge(h, sm))) return true;
    }
    return false;
}

// 边界/特征棱共线点可被合并，但受保护点位置始终固定在原始坐标：
// protectedKeys 为初始判定不可移除的边界点与特征棱折点坐标（量化）。坐标一旦属于
// 保护集合，即使折叠后顶点身份/邻居变化也始终受保护，避免动态几何判定漂移。
// - 边界-边界边/特征棱边：两端均受保护则拒绝折叠；否则落在一端原始坐标（保护端优先）；
// - 边界-内部边：若内部端点是受约束顶点则拒绝折叠，否则落在边界端点原坐标。
// 预简化只对边界边与可折叠特征棱调用此 placement；其它路径沿用 Constrained_placement。
template <typename BasePlacement, typename EdgeMap>
class BoundaryFixedPlacement {
public:
    BoundaryFixedPlacement(EdgeMap ecm, const BasePlacement& base,
                           const std::set<Key3>& protectedKeys,
                           EdgeMap prepassEdges)
        : ecm_(ecm), base_(base), protected_(protectedKeys),
          prepassEdges_(prepassEdges) {}

    template <typename Profile>
    std::optional<typename Profile::Point> operator()(const Profile& profile) const {
        const SurfaceMesh& sm = profile.surface_mesh();
        const VertexDesc v0 = profile.v0();
        const VertexDesc v1 = profile.v1();
        const bool b0 = CGAL::is_border(v0, sm).has_value();
        const bool b1 = CGAL::is_border(v1, sm).has_value();
        const auto isProtected = [this](const auto& p) {
            return protected_.find(pointKey(p)) != protected_.end();
        };
        if (!b0 && !b1) {
            if (!get(prepassEdges_, edge(profile.v0_v1(), sm)))
                return base_(profile);
            // 内部特征棱：保持折线几何不变，合并后落在受保护端或任一端原坐标。
            const bool p0 = isProtected(profile.p0());
            const bool p1 = isProtected(profile.p1());
            if (p0 && p1) return std::nullopt;
            if (p0) return profile.p0();
            if (p1) return profile.p1();
            return profile.p0();
        }
        if (b0 && b1) {
            const bool p0 = isProtected(profile.p0());
            const bool p1 = isProtected(profile.p1());
            if (p0 && p1) return std::nullopt;
            if (p0) return profile.p0();
            if (p1) return profile.p1();
            return profile.p0();
        }
        const VertexDesc vi = b0 ? v1 : v0;
        if (vertexIncidentConstrainedEdge(vi, sm, ecm_)) return std::nullopt;
        return b0 ? profile.p0() : profile.p1();
    }

private:
    EdgeMap ecm_;
    BasePlacement base_;
    std::set<Key3> protected_;
    EdgeMap prepassEdges_;
};

// 第一遍：只对 prepassEdges 标记的边（块边界边 + 可折叠的直特征棱）计算 cost，
// 其余边 cost 为空 (不被折叠)；此时内部密集网格仍完整，边界/特征折线可先收缩。
template <typename BaseCost, typename EdgeMap>
class BoundaryOnlyCost {
public:
    using Update_tag = CGAL::Tag_true;

    BoundaryOnlyCost(const BaseCost& base, EdgeMap prepassEdges)
        : base_(base), prepassEdges_(prepassEdges) {}

    template <typename Profile>
    std::optional<typename Profile::FT> operator()(
        const Profile& profile,
        const std::optional<typename Profile::Point>& placement) const {
        const SurfaceMesh& sm = profile.surface_mesh();
        const EdgeDesc e = edge(profile.v0_v1(), sm);
        if (!get(prepassEdges_, e)) return std::nullopt;
        return base_(profile, placement);
    }

    template <typename Mesh, typename VPM, typename GT>
    void initialize(const Mesh& mesh, const VPM& vpm, const GT& gt) const {
        base_.initialize(mesh, vpm, gt);
    }

    template <typename Profile, typename VertexDescT>
    void update_after_collapse(const Profile& profile,
                               const VertexDescT& vKept) const {
        base_.update_after_collapse(profile, vKept);
    }

private:
    BaseCost base_;
    EdgeMap prepassEdges_;
};

bool buildOpenSurfaceMesh(const chunk_detail::PartitionedChunk& base,
                          SurfaceMesh& sm, std::string* why) {
    std::vector<Point3> points;
    points.reserve(base.positions.size());
    for (const Vec3& p : base.positions) points.emplace_back(p.x, p.y, p.z);
    std::vector<std::vector<std::size_t>> polygons;
    polygons.reserve(base.triangles.size());
    for (const auto& t : base.triangles) {
        polygons.push_back(
            {static_cast<std::size_t>(t[0]), static_cast<std::size_t>(t[1]),
             static_cast<std::size_t>(t[2])});
    }
    try {
        // 注意：不要调用 repair_polygon_soup —— 它会按位置合并重复点，把切分阶段为
        // 拆开捏合非流形顶点而故意复制的顶点重新焊回去。
        if (!PMP::is_polygon_soup_a_polygon_mesh(polygons)) {
            if (why) *why = "块网格非流形";
            return false;
        }
        PMP::polygon_soup_to_polygon_mesh(points, polygons, sm);
    } catch (const std::exception& e) {
        if (why) *why = e.what();
        return false;
    } catch (...) {
        if (why) *why = "未知异常";
        return false;
    }
    return validateOpenChunk(sm, why);
}

using Tri3 = Kernel::Triangle_3;
using TriPrim =
    CGAL::AABB_triangle_primitive_3<Kernel, std::vector<Tri3>::const_iterator>;
using TriTree = CGAL::AABB_tree<CGAL::AABB_traits_3<Kernel, TriPrim>>;

std::vector<Tri3> baseTriangles(const chunk_detail::PartitionedChunk& base) {
    std::vector<Tri3> out;
    out.reserve(base.triangles.size());
    for (const auto& t : base.triangles) {
        const Vec3& a = base.positions[t[0]];
        const Vec3& b = base.positions[t[1]];
        const Vec3& c = base.positions[t[2]];
        out.emplace_back(Point3{a.x, a.y, a.z}, Point3{b.x, b.y, b.z},
                         Point3{c.x, c.y, c.z});
    }
    return out;
}

void surfaceToGeometry(const SurfaceMesh& smIn, std::vector<Vec3>& positions,
                       std::vector<std::array<std::uint32_t, 3>>& triangles) {
    SurfaceMesh sm = smIn;
    sm.collect_garbage();
    positions.resize(sm.number_of_vertices());
    for (auto v : sm.vertices()) {
        const Point3& p = sm.point(v);
        positions[static_cast<std::size_t>(v)] = Vec3{p.x(), p.y(), p.z()};
    }
    triangles.clear();
    triangles.reserve(sm.number_of_faces());
    for (auto f : sm.faces()) {
        const auto h = sm.halfedge(f);
        triangles.push_back(
            {static_cast<std::uint32_t>(sm.target(h)),
             static_cast<std::uint32_t>(sm.target(sm.next(h))),
             static_cast<std::uint32_t>(sm.target(sm.next(sm.next(h))))});
    }
}

std::vector<Tri3> surfaceTriangles(const SurfaceMesh& smIn) {
    std::vector<Vec3> pos;
    std::vector<std::array<std::uint32_t, 3>> tris;
    surfaceToGeometry(smIn, pos, tris);
    std::vector<Tri3> out;
    out.reserve(tris.size());
    for (const auto& t : tris) {
        const Vec3& a = pos[t[0]];
        const Vec3& b = pos[t[1]];
        const Vec3& c = pos[t[2]];
        out.emplace_back(Point3{a.x, a.y, a.z}, Point3{b.x, b.y, b.z},
                         Point3{c.x, c.y, c.z});
    }
    return out;
}

void addSamples(const Tri3& t, std::vector<Point3>& out) {
    const Point3& a = t.vertex(0);
    const Point3& b = t.vertex(1);
    const Point3& c = t.vertex(2);
    out.push_back(a);
    out.push_back(b);
    out.push_back(c);
    out.emplace_back((a.x() + b.x() + c.x()) / 3.0, (a.y() + b.y() + c.y()) / 3.0,
                     (a.z() + b.z() + c.z()) / 3.0);
    out.emplace_back((a.x() + b.x()) * 0.5, (a.y() + b.y()) * 0.5,
                     (a.z() + b.z()) * 0.5);
    out.emplace_back((b.x() + c.x()) * 0.5, (b.y() + c.y()) * 0.5,
                     (b.z() + c.z()) * 0.5);
    out.emplace_back((c.x() + a.x()) * 0.5, (c.y() + a.y()) * 0.5,
                     (c.z() + a.z()) * 0.5);
}

std::vector<Point3> samplesOf(const std::vector<Tri3>& tris) {
    std::vector<Point3> out;
    out.reserve(tris.size() * 7u);
    for (const Tri3& t : tris) addSamples(t, out);
    return out;
}

double distToTree(const TriTree& tree, const Point3& p) {
    const double sq = CGAL::to_double(tree.squared_distance(p));
    return sq > 0.0 ? std::sqrt(sq) : 0.0;
}

// 曲面两侧分块各自折叠时，若把内点压到共享面上，会生成一对反向重叠
// 的薄片。只拦截新压到边界平面的面片，原本共面的毛坯仍可正常减面。
struct BoundaryFoldFilter {
    bool enabled = false;

    template <typename Profile>
    std::optional<typename Profile::Point> operator()(
        const Profile& profile, std::optional<typename Profile::Point> op) const {
        if (!enabled || !op) return op;
        const auto& tris = profile.triangles();
        const auto& points = profile.vertex_point_map();
        const auto& sm = profile.surface_mesh();
        // CGAL 将随边删除的邻面排在最前面，其余面的 v1 是被替换的点。
        const std::size_t skip = int(profile.left_face_exists()) + int(profile.right_face_exists());
        for (std::size_t i = skip; i < tris.size(); ++i) {
            const auto& t = tris[i];
            const auto& a = get(points, t.v0);
            const auto& b = get(points, t.v1);
            const auto& c = get(points, t.v2);
            for (int k = 0; k < 3; ++k) {
                if (a[k] == c[k] && a[k] == (*op)[k] && b[k] != a[k] &&
                    CGAL::is_border(t.v0, sm) && CGAL::is_border(t.v2, sm))
                    return std::nullopt;
            }
        }
        return op;
    }
};

// 快速局部偏差过滤（用于超差重试）：与最终双程偏差门同一度量——新放置点及折叠后
// link 扇形新三角形的重心/边中点到原始块网格的距离均不超过 eps。复杂度 O(log N)
// 远低于精确 PolyhedralEnvelope；eps 随重试减半逐步收紧。
template <typename BaseFilter>
class DeviationFilter {
public:
    DeviationFilter(const TriTree* tree, double eps, const BaseFilter& base)
        : tree_(tree), eps_(eps), base_(base) {}

    template <typename Profile>
    std::optional<typename Profile::Point> operator()(
        const Profile& profile,
        std::optional<typename Profile::Point> op) const {
        using Point = typename Profile::Point;
        op = base_(profile, op);
        if (!op) return op;
        const Point& p = *op;
        if (!std::isfinite(CGAL::to_double(p.x())) ||
            !std::isfinite(CGAL::to_double(p.y())) ||
            !std::isfinite(CGAL::to_double(p.z())))
            return std::nullopt;
        if (distToTree(*tree_, p) > eps_) return std::nullopt;
        const auto& link = profile.link();
        if (link.empty()) return op;
        Point pv = get(profile.vertex_point_map(), link.back());
        for (std::size_t i = 0; i < link.size(); ++i) {
            Point pw = get(profile.vertex_point_map(), link[i]);
            if (!triangleWithin(p, pv, pw)) return std::nullopt;
            pv = pw;
        }
        return op;
    }

private:
    bool triangleWithin(const Point3& a, const Point3& b, const Point3& c) const {
        const Point3 cen{(a.x() + b.x() + c.x()) / 3.0,
                         (a.y() + b.y() + c.y()) / 3.0,
                         (a.z() + b.z() + c.z()) / 3.0};
        if (distToTree(*tree_, cen) > eps_) return false;
        const Point3 ab{(a.x() + b.x()) * 0.5, (a.y() + b.y()) * 0.5,
                        (a.z() + b.z()) * 0.5};
        const Point3 bc{(b.x() + c.x()) * 0.5, (b.y() + c.y()) * 0.5,
                        (b.z() + c.z()) * 0.5};
        const Point3 ca{(c.x() + a.x()) * 0.5, (c.y() + a.y()) * 0.5,
                        (c.z() + a.z()) * 0.5};
        return distToTree(*tree_, ab) <= eps_ &&
               distToTree(*tree_, bc) <= eps_ &&
               distToTree(*tree_, ca) <= eps_;
    }

    const TriTree* tree_;
    double eps_;
    BaseFilter base_;
};

struct ChunkDeviation {
    double outToIn = 0.0;
    double inToOut = 0.0;
};

// 主简化 cost 包装：跳过指定边（竖直连接棱）不做折叠，其余沿用原 QEM cost。
template <typename BaseCost, typename EdgeMap>
class SkipEdgesCost {
public:
    using Update_tag = CGAL::Tag_true;
    SkipEdgesCost(const BaseCost& base, EdgeMap skip) : base_(base), skip_(skip) {}
    template <typename Profile>
    std::optional<typename Profile::FT> operator()(
        const Profile& profile,
        const std::optional<typename Profile::Point>& placement) const {
        const SurfaceMesh& sm = profile.surface_mesh();
        if (get(skip_, edge(profile.v0_v1(), sm))) return std::nullopt;
        return base_(profile, placement);
    }
    template <typename Mesh, typename VPM, typename GT>
    void initialize(const Mesh& mesh, const VPM& vpm, const GT& gt) const {
        base_.initialize(mesh, vpm, gt);
    }
    template <typename Profile, typename VertexDescT>
    void update_after_collapse(const Profile& profile,
                               const VertexDescT& vKept) const {
        base_.update_after_collapse(profile, vKept);
    }

private:
    BaseCost base_;
    EdgeMap skip_;
};

using TriKey = std::array<Key3, 3>;
TriKey triangleKey(const Point3& a, const Point3& b, const Point3& c) {
    TriKey k{pointKey(a), pointKey(b), pointKey(c)};
    std::sort(k.begin(), k.end());
    return k;
}

// 密集判定使用最短边：深槽竖直壁按步长细分的条带三角形可能有一条长边（槽深），
// 但短边仍是采样步长；大块稀疏三角形（如毛坯直显方块）三条边都大于阈值。
double minEdgeLength(const Point3& a, const Point3& b, const Point3& c) {
    const double ab2 = CGAL::to_double((b - a).squared_length());
    const double bc2 = CGAL::to_double((c - b).squared_length());
    const double ca2 = CGAL::to_double((a - c).squared_length());
    const double m2 = std::min({ab2, bc2, ca2});
    return m2 > 0.0 ? std::sqrt(m2) : 0.0;
}

bool sparseTrianglesPreserved(const SurfaceMesh& sm,
                              const std::vector<TriKey>& sparseKeys) {
    if (sparseKeys.empty()) return true;
    std::map<TriKey, int> outCounts;
    for (auto f : sm.faces()) {
        const auto h = sm.halfedge(f);
        const Point3& a = sm.point(sm.target(h));
        const Point3& b = sm.point(sm.target(sm.next(h)));
        const Point3& c = sm.point(sm.target(sm.next(sm.next(h))));
        ++outCounts[triangleKey(a, b, c)];
    }
    for (const TriKey& k : sparseKeys) {
        const auto it = outCounts.find(k);
        if (it == outCounts.end() || it->second <= 0) return false;
        --it->second;
    }
    return true;
}

// 汇总所有显示 Chunk 的密集特征棱（忽略竖直连接棱），跨 Chunk 拼成全局特征折线并
// 判断是否为直线阶梯槽壁（true=可压平）或圆弧/封闭轮廓（false=保持轮廓）。
GlobalFeatureHints buildGlobalFeatureHints(
    const std::map<ChunkCoord, ChunkMesh>& chunks, double weldEps,
    double denseThreshold, double featureAngleDeg, double samplingStepMm) {
    GlobalFeatureHints hints;
    if (!(samplingStepMm > 0.0) || !(denseThreshold > 0.0)) return hints;
    std::map<HintKey, Vec3> pos;
    std::set<HintEdgeKey> edges;
    const auto addEdge = [&](const Vec3& pa, const Vec3& pb) {
        const HintKey ka = hintKeyOf(pa);
        const HintKey kb = hintKeyOf(pb);
        if (ka == kb) return;
        const HintEdgeKey ek = hintEdgeKey(ka, kb);
        if (!edges.insert(ek).second) return;
        pos.emplace(ka, pa);
        pos.emplace(kb, pb);
    };
    for (const auto& kv : chunks) {
        const ChunkMesh& mesh = kv.second;
        const std::size_t vc = mesh.vertices.size();
        bool maybeDense = false;
        for (std::size_t k = 0; k + 2 < mesh.indices.size(); k += 3) {
            if (mesh.indices[k] >= vc || mesh.indices[k + 1] >= vc ||
                mesh.indices[k + 2] >= vc)
                continue;
            const MeshVertex& a = mesh.vertices[mesh.indices[k]];
            const MeshVertex& b = mesh.vertices[mesh.indices[k + 1]];
            const MeshVertex& c = mesh.vertices[mesh.indices[k + 2]];
            const double len = minEdgeLength(
                Point3{a.px, a.py, a.pz}, Point3{b.px, b.py, b.pz},
                Point3{c.px, c.py, c.pz});
            if (len > 1e-12 && len < denseThreshold) {
                maybeDense = true;
                break;
            }
        }
        if (!maybeDense) continue;
        const chunk_detail::PartitionedChunk base =
            chunk_detail::weldChunkMesh(mesh, weldEps);
        if (base.triangles.empty()) continue;
        const std::size_t nf = base.triangles.size();
        std::vector<Vec3> normals(nf);
        std::vector<char> dense(nf, 0);
        for (std::size_t fi = 0; fi < nf; ++fi) {
            const auto& t = base.triangles[fi];
            const Vec3& a = base.positions[t[0]];
            const Vec3& b = base.positions[t[1]];
            const Vec3& c = base.positions[t[2]];
            const Vec3 n = (b - a).cross(c - a);
            const double len2 = n.lengthSq();
            normals[fi] = len2 > 1e-24 ? n * (1.0 / std::sqrt(len2)) : Vec3{0, 0, 0};
            const double minLen = minEdgeLength(Point3{a.x, a.y, a.z},
                                                Point3{b.x, b.y, b.z},
                                                Point3{c.x, c.y, c.z});
            dense[fi] = (len2 > 1e-24 && minLen > 1e-12 &&
                         minLen < denseThreshold)
                            ? 1
                            : 0;
        }
        struct EdgeFaces {
            int f[2] = {-1, -1};
            int count = 0;
        };
        std::map<std::pair<std::uint32_t, std::uint32_t>, EdgeFaces> ef;
        for (std::size_t fi = 0; fi < nf; ++fi) {
            const auto& t = base.triangles[fi];
            for (int e = 0; e < 3; ++e) {
                std::uint32_t u = t[e];
                std::uint32_t v = t[(e + 1) % 3];
                if (v < u) std::swap(u, v);
                EdgeFaces& rec = ef[{u, v}];
                if (rec.count < 2) rec.f[rec.count] = static_cast<int>(fi);
                ++rec.count;
            }
        }
        for (const auto& kvE : ef) {
            const EdgeFaces& rec = kvE.second;
            if (rec.count != 2) continue;
            const int f1 = rec.f[0];
            const int f2 = rec.f[1];
            if (!dense[f1] || !dense[f2]) continue;
            const double cosA =
                std::clamp(normals[f1].dot(normals[f2]), -1.0, 1.0);
            const double angleDeg = std::acos(cosA) * 180.0 / kPi;
            if (!(angleDeg > featureAngleDeg)) continue;
            const Vec3& pa = base.positions[kvE.first.first];
            const Vec3& pb = base.positions[kvE.first.second];
            const double dx = pb.x - pa.x;
            const double dy = pb.y - pa.y;
            const double dz = std::fabs(pb.z - pa.z);
            const double dh = std::sqrt(dx * dx + dy * dy);
            if (dz > 1e-9 && dh <= 1e-6 * std::max(1.0, dz))
                continue; // 竖直连接棱
            addEdge(pa, pb);
        }
    }
    std::map<HintKey, std::vector<HintKey>> adj;
    for (const HintEdgeKey& ek : edges) {
        adj[ek.first].push_back(ek.second);
        adj[ek.second].push_back(ek.first);
    }
    std::set<HintEdgeKey> visited;
    const auto classifyChain = [&](const std::vector<HintKey>& chain) {
        if (chain.size() < 2u) return;
        bool straight = false;
        const bool closed = chain.front() == chain.back();
        if (!closed) {
            bool sameZ = true;
            const double z0 = pos.at(chain.front()).z;
            for (const HintKey& k : chain) {
                if (std::fabs(pos.at(k).z - z0) >
                    1e-6 * std::max(1.0, samplingStepMm))
                    sameZ = false;
            }
            if (sameZ) {
                if (chain.size() == 2u) {
                    straight = true;
                } else {
                    double mx = 0.0, my = 0.0;
                    for (const HintKey& k : chain) {
                        mx += pos.at(k).x;
                        my += pos.at(k).y;
                    }
                    const double inv = 1.0 / static_cast<double>(chain.size());
                    mx *= inv;
                    my *= inv;
                    double sxx = 0.0, sxy = 0.0, syy = 0.0;
                    for (const HintKey& k : chain) {
                        const double dx = pos.at(k).x - mx;
                        const double dy = pos.at(k).y - my;
                        sxx += dx * dx;
                        sxy += dx * dy;
                        syy += dy * dy;
                    }
                    if (sxx > 1e-18 || syy > 1e-18) {
                        const double theta = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
                        const double nx = -std::sin(theta);
                        const double ny = std::cos(theta);
                        double maxRes = 0.0;
                        for (const HintKey& k : chain) {
                            const double dx = pos.at(k).x - mx;
                            const double dy = pos.at(k).y - my;
                            maxRes = std::max(maxRes, std::fabs(dx * nx + dy * ny));
                        }
                        straight = maxRes <= 0.5 * samplingStepMm;
                    }
                }
            }
        }
        for (std::size_t i = 0; i + 1u < chain.size(); ++i)
            hints.edgeStraight[hintEdgeKey(chain[i], chain[i + 1u])] = straight;
    };
    // 开放链：从非度2锚点出发。
    for (const auto& kv : adj) {
        if (kv.second.size() == 2u) continue;
        for (const HintKey& nb : kv.second) {
            if (!visited.insert(hintEdgeKey(kv.first, nb)).second) continue;
            std::vector<HintKey> chain{kv.first, nb};
            HintKey prev = kv.first;
            HintKey cur = nb;
            const std::size_t guard = pos.size() + 4u;
            for (std::size_t step = 0; step < guard; ++step) {
                const auto ait = adj.find(cur);
                if (ait == adj.end() || ait->second.size() != 2u) break;
                const HintKey nxt = (ait->second[0] == prev) ? ait->second[1]
                                                              : ait->second[0];
                if (!visited.insert(hintEdgeKey(cur, nxt)).second) break;
                chain.push_back(nxt);
                prev = cur;
                cur = nxt;
            }
            classifyChain(chain);
        }
    }
    // 剩余封闭环（圆弧/圆槽轮廓）统一标记为非直线。
    for (const auto& kv : adj) {
        for (const HintKey& nb : kv.second) {
            if (visited.count(hintEdgeKey(kv.first, nb))) continue;
            visited.insert(hintEdgeKey(kv.first, nb));
            std::vector<HintKey> chain{kv.first};
            HintKey prev = kv.first;
            HintKey cur = nb;
            const std::size_t guard = pos.size() + 4u;
            for (std::size_t step = 0; step < guard; ++step) {
                chain.push_back(cur);
                if (cur == kv.first) break;
                const auto ait = adj.find(cur);
                if (ait == adj.end() || ait->second.size() != 2u) break;
                const HintKey nxt = (ait->second[0] == prev) ? ait->second[1]
                                                              : ait->second[0];
                if (!visited.insert(hintEdgeKey(cur, nxt)).second) break;
                prev = cur;
                cur = nxt;
            }
            classifyChain(chain);
        }
    }
    return hints;
}

ChunkDeviation measureChunkDeviation(const std::vector<Tri3>& baseTris,
                                     const std::vector<Tri3>& outTris) {
    ChunkDeviation d;
    if (baseTris.empty() || outTris.empty()) return d;
    TriTree baseTree(baseTris.begin(), baseTris.end());
    baseTree.build();
    TriTree outTree(outTris.begin(), outTris.end());
    outTree.build();
    for (const Point3& p : samplesOf(outTris)) {
        d.outToIn = std::max(d.outToIn, distToTree(baseTree, p));
    }
    for (const Point3& p : samplesOf(baseTris)) {
        d.inToOut = std::max(d.inToOut, distToTree(outTree, p));
    }
    return d;
}

struct ChunkStopPredicate {
    const std::atomic<bool>* cancel = nullptr;
    template <typename Profile>
    bool operator()(const std::optional<typename Profile::Geom_traits::FT>&,
                    const Profile&, std::size_t, std::size_t) const {
        return cancel && cancel->load();
    }
};

// 单块简化尝试：构造 ecm、折叠并校验；成功时输出 work 与偏差。
// denseOnly=true 时只折叠两侧均为"密集"（最短边 < denseThreshold）三角形的内部边，
// 其余边（稀疏三角形边、密集/稀疏交界边、边界、特征棱）全部约束固定。
bool simplifyOneAttempt(const chunk_detail::PartitionedChunk& base,
                        const SurfaceMesh& baseSmesh, const BoundarySig& baseSig,
                        const std::vector<Tri3>& baseTris, double eps,
                        double deviationFilterEps, double featureAngleDeg,
                        const std::atomic<bool>* cancel, bool denseOnly,
                        double denseThreshold, double samplingStepMm,
                        const GlobalFeatureHints* globalHints,
                        const std::vector<TriKey>& sparseKeys, SurfaceMesh& workOut,
                        ChunkDeviation& devOut, std::string& why, bool& cancelled,
                        bool& featureFlattened, bool protectFolds = false) {
    (void)base;
    cancelled = false;
    featureFlattened = false;
    SurfaceMesh work = baseSmesh;
    std::unique_ptr<TriTree> devTree;
    if (deviationFilterEps > 0.0 && !baseTris.empty()) {
        devTree = std::make_unique<TriTree>(baseTris.begin(), baseTris.end());
        devTree->build();
    }
    std::vector<Key3> protectedBoundaryKeys;
    std::vector<Key3> protectedFeatureKeys;
    auto prepassEdgePair =
        work.add_property_map<EdgeDesc, bool>("e:chunk_prepass", false);
    auto prepassEdge = prepassEdgePair.first;
    auto denseFeatPair =
        work.add_property_map<EdgeDesc, bool>("e:chunk_dense_feature", false);
    auto denseFeature = denseFeatPair.first;
    auto verticalFeatPair =
        work.add_property_map<EdgeDesc, bool>("e:chunk_vertical_feature", false);
    auto verticalFeature = verticalFeatPair.first;
    auto flattenEdgePair =
        work.add_property_map<EdgeDesc, bool>("e:chunk_flatten_feature", false);
    auto flattenFeatureEdge = flattenEdgePair.first;
    auto featRemPair =
        work.add_property_map<VertexDesc, bool>("v:chunk_feat_removable", false);
    auto featureRemovable = featRemPair.first;
    try {
        auto densePair = work.add_property_map<FaceDesc, bool>("f:chunk_dense", true);
        auto denseMap = densePair.first;
        if (denseOnly) {
            for (auto f : work.faces()) {
                const auto h = work.halfedge(f);
                const Point3& a = work.point(work.target(h));
                const Point3& b = work.point(work.target(work.next(h)));
                const Point3& c = work.point(work.target(work.next(work.next(h))));
                const double len = minEdgeLength(a, b, c);
                denseMap[f] = len > 1e-12 && len < denseThreshold;
            }
        }
        auto ecmPair =
            work.add_property_map<EdgeDesc, bool>("e:chunk_constrained", false);
        auto ecm = ecmPair.first;
        const auto isBorderEdge = [&work](EdgeDesc e) {
            const auto h = work.halfedge(e);
            return work.face(h) == SurfaceMesh::null_face() ||
                   work.face(work.opposite(h)) == SurfaceMesh::null_face();
        };
        const auto isFeatureConstrained = [&work, featureAngleDeg](FaceDesc f1,
                                                                   FaceDesc f2) {
            const Kernel::Vector_3 n1 = faceNormal(work, f1);
            const Kernel::Vector_3 n2 = faceNormal(work, f2);
            const double l1 = CGAL::to_double(n1.squared_length());
            const double l2 = CGAL::to_double(n2.squared_length());
            if (l1 <= 1e-24 || l2 <= 1e-24) return true;
            const double cosA = std::clamp(CGAL::to_double(n1 * n2), -1.0, 1.0);
            const double angleDeg = std::acos(cosA) * 180.0 / kPi;
            return angleDeg > featureAngleDeg;
        };

        if (denseOnly) {
            // 第一步：非边界边约束（密集/稀疏分界、特征棱），同时标记密集面之间的特征棱。
            for (auto e : work.edges()) {
                if (isBorderEdge(e)) continue;
                const auto h = work.halfedge(e);
                const FaceDesc f1 = work.face(h);
                const FaceDesc f2 = work.face(work.opposite(h));
                const bool bothDense = denseMap[f1] && denseMap[f2];
                const bool denseFeat = bothDense && isFeatureConstrained(f1, f2);
                bool vertical = false;
                if (denseFeat) {
                    const Point3& pu = work.point(work.source(h));
                    const Point3& pv = work.point(work.target(h));
                    const double dx = pv.x() - pu.x();
                    const double dy = pv.y() - pu.y();
                    const double dz = std::fabs(pv.z() - pu.z());
                    const double dh = std::sqrt(dx * dx + dy * dy);
                    if (dz > 1e-9 && dh <= 1e-6 * std::max(1.0, dz))
                        vertical = true;
                }
                denseFeature[e] = denseFeat;
                verticalFeature[e] = vertical;
                ecm[e] = !bothDense || denseFeat;
            }
            // 第二步：收集边界边、特征棱（含竖直连接棱）与去竖直后的特征折线邻接。
            std::map<std::size_t, std::vector<VertexDesc>> borderNbrs;
            std::map<std::size_t, std::vector<VertexDesc>> featureNbrs;
            std::map<std::size_t, std::vector<VertexDesc>> creaseNbrs;
            std::map<std::size_t, VertexDesc> featureVertexById;
            for (auto e : work.edges()) {
                const auto h = work.halfedge(e);
                const VertexDesc u = work.source(h);
                const VertexDesc v = work.target(h);
                if (isBorderEdge(e)) {
                    borderNbrs[static_cast<std::size_t>(u)].push_back(v);
                    borderNbrs[static_cast<std::size_t>(v)].push_back(u);
                } else if (denseFeature[e]) {
                    const std::size_t uid = static_cast<std::size_t>(u);
                    const std::size_t vid = static_cast<std::size_t>(v);
                    featureNbrs[uid].push_back(v);
                    featureNbrs[vid].push_back(u);
                    featureVertexById[uid] = u;
                    featureVertexById[vid] = v;
                    if (!verticalFeature[e]) {
                        creaseNbrs[uid].push_back(v);
                        creaseNbrs[vid].push_back(u);
                    }
                }
            }
            // 边界顶点：只有"直线中间点且不关联受约束内部边"才允许移除。
            auto remPair =
                work.add_property_map<VertexDesc, bool>("v:chunk_bnd_removable", false);
            auto removable = remPair.first;
            for (auto v : work.vertices()) {
                const auto it = borderNbrs.find(static_cast<std::size_t>(v));
                if (it == borderNbrs.end()) continue; // 内部顶点
                const std::vector<VertexDesc>& nbrs = it->second;
                // 仅按共享边界折线几何判定严格共线中间点(不依赖本块内部约束)，
                // 使相邻块独立简化时保持一致的边界顶点集合。
                bool removableV = false;
                if (nbrs.size() == 2u && !vertexIncidentConstrainedEdge(v, work, ecm) &&
                    isStrictlyCollinearThrough(work.point(nbrs[0]), work.point(v),
                                               work.point(nbrs[1]))) {
                    removableV = true;
                }
                removable[v] = removableV;
                if (!removableV) protectedBoundaryKeys.push_back(pointKey(work.point(v)));
            }
            const auto hasOtherConstrained = [&](VertexDesc v) {
                for (auto h : halfedges_around_target(v, work)) {
                    const auto e = edge(h, work);
                    if (!isBorderEdge(e) && get(ecm, e) && !get(denseFeature, e))
                        return true;
                }
                return false;
            };
            // 默认保护规则（与原实现一致）：内部特征顶点只在严格共线且无其它约束边
            // 时局部移除；圆弧特征点因竖直连接棱成为度3锚点而保持轮廓。
            for (const auto& kv : featureVertexById) {
                const VertexDesc v = kv.second;
                const std::size_t id = kv.first;
                if (borderNbrs.find(id) != borderNbrs.end()) continue;
                const auto fit = featureNbrs.find(id);
                if (fit == featureNbrs.end()) continue;
                const std::vector<VertexDesc>& fn = fit->second;
                bool removableF = false;
                if (fn.size() == 2u &&
                    isStraightThrough(work.point(fn[0]), work.point(v),
                                      work.point(fn[1])) &&
                    !hasOtherConstrained(v)) {
                    removableF = true;
                }
                featureRemovable[v] = removableF;
            }
            // 全局跨 Chunk 特征提示：若整条去竖直特征折线被判定为直线阶梯槽壁，
            // 压平其内部点（含度3锚点）；圆弧/封闭轮廓保持默认保护。
            const auto vidOf = [](VertexDesc v) {
                return static_cast<std::size_t>(v);
            };
            if (globalHints != nullptr && samplingStepMm > 0.0) {
                const auto featEdgeKey = [&vidOf](VertexDesc a, VertexDesc b) {
                    std::size_t x = vidOf(a);
                    std::size_t y = vidOf(b);
                    if (y < x) std::swap(x, y);
                    return std::pair<std::size_t, std::size_t>{x, y};
                };
                std::set<std::size_t> anchors;
                for (const auto& kv : featureVertexById) {
                    const std::size_t id = kv.first;
                    if (borderNbrs.find(id) != borderNbrs.end()) {
                        anchors.insert(id);
                        continue;
                    }
                    const auto cit = creaseNbrs.find(id);
                    if (cit == creaseNbrs.end()) continue;
                    const auto& cn = cit->second;
                    if (cn.size() != 2u || cn[0] == cn[1] ||
                        hasOtherConstrained(kv.second))
                        anchors.insert(id);
                }
                std::set<std::pair<std::size_t, std::size_t>> visitedEdges;
                for (const std::size_t aid : anchors) {
                    const auto nit = creaseNbrs.find(aid);
                    if (nit == creaseNbrs.end()) continue;
                    for (VertexDesc nb : nit->second) {
                        const VertexDesc a = featureVertexById.at(aid);
                        if (!visitedEdges.insert(featEdgeKey(a, nb)).second)
                            continue;
                        std::vector<VertexDesc> chain{a, nb};
                        VertexDesc prev = a;
                        VertexDesc cur = nb;
                        const std::size_t guard = featureVertexById.size() + 4u;
                        for (std::size_t step = 0; step < guard; ++step) {
                            const std::size_t cid = vidOf(cur);
                            if (anchors.find(cid) != anchors.end()) break;
                            const auto cit = creaseNbrs.find(cid);
                            if (cit == creaseNbrs.end() || cit->second.size() != 2u)
                                break;
                            const VertexDesc nxt =
                                (cit->second[0] == prev) ? cit->second[1]
                                                         : cit->second[0];
                            if (!visitedEdges.insert(featEdgeKey(cur, nxt)).second)
                                break;
                            chain.push_back(nxt);
                            prev = cur;
                            cur = nxt;
                        }
                        if (chain.size() < 3u || chain.front() == chain.back())
                            continue;
                        bool allStraight = true;
                        for (std::size_t k = 0; k + 1u < chain.size(); ++k) {
                            const HintEdgeKey hk = hintEdgeKey(
                                hintKeyOf(work.point(chain[k])),
                                hintKeyOf(work.point(chain[k + 1u])));
                            const auto hit = globalHints->edgeStraight.find(hk);
                            if (hit == globalHints->edgeStraight.end() ||
                                !hit->second) {
                                allStraight = false;
                                break;
                            }
                        }
                        if (!allStraight) continue;
                        for (std::size_t k = 1u; k + 1u < chain.size(); ++k) {
                            featureRemovable[chain[k]] = true;
                            featureFlattened = true;
                        }
                        for (std::size_t k = 0; k + 1u < chain.size(); ++k) {
                            const auto ep = edge(chain[k], chain[k + 1u], work);
                            if (ep.second) flattenFeatureEdge[ep.first] = true;
                        }
                    }
                }
            }
            {
                std::set<std::size_t> protectedIds;
                for (const auto& kv : featureVertexById) {
                    const VertexDesc v = kv.second;
                    if (borderNbrs.find(kv.first) != borderNbrs.end()) continue;
                    if (!featureRemovable[v] && protectedIds.insert(kv.first).second)
                        protectedFeatureKeys.push_back(pointKey(work.point(v)));
                }
            }
            // 第三步：边界边与密集特征棱仅在至少一端可移除时放开（预简化用）。
            // 竖直连接棱仅当端点已被压平（至少一端可移除）时解除约束，且永不作为
            // 预简化折叠目标（prepassEdge=false），防止上下棱线互折破坏槽深。
            for (auto e : work.edges()) {
                const auto h = work.halfedge(e);
                const VertexDesc u = work.source(h);
                const VertexDesc v = work.target(h);
                if (isBorderEdge(e)) {
                    ecm[e] = !(removable[u] || removable[v]);
                    prepassEdge[e] = true;
                } else if (denseFeature[e]) {
                    ecm[e] = !(featureRemovable[u] || featureRemovable[v]);
                    prepassEdge[e] = !verticalFeature[e];
                }
            }
        } else {
            for (auto e : work.edges()) {
                const auto h = work.halfedge(e);
                const FaceDesc f1 = work.face(h);
                const FaceDesc f2 = work.face(work.opposite(h));
                bool constrained = false;
                if (f1 == SurfaceMesh::null_face() ||
                    f2 == SurfaceMesh::null_face()) {
                    constrained = true;
                } else if (denseOnly && !(denseMap[f1] && denseMap[f2])) {
                    constrained = true;
                } else {
                    constrained = isFeatureConstrained(f1, f2);
                }
                ecm[e] = constrained;
            }
        }

        using GH = SMS::GarlandHeckbert_plane_policies<SurfaceMesh, Kernel>;
        using BaseFilter = SMS::Bounded_normal_change_filter<BoundaryFoldFilter>;
        const BoundaryFoldFilter foldFilter{protectFolds};
        const BaseFilter baseFilter(foldFilter);
        using NormalFilter = SMS::Bounded_normal_change_filter<>;
        using EnvelopeFilter = SMS::Polyhedral_envelope_filter<Kernel, NormalFilter>;
        ChunkStopPredicate stop;
        stop.cancel = cancel;
        if (denseOnly) {
            std::vector<Key3> allProtected = protectedBoundaryKeys;
            allProtected.insert(allProtected.end(), protectedFeatureKeys.begin(),
                                protectedFeatureKeys.end());
            const std::set<Key3> protectedSet(allProtected.begin(),
                                              allProtected.end());
            // 第一遍：在内部仍是密集网格时先把边界直边与直特征棱上的共线点收缩掉。
            auto runPrepass = [&](const auto& filter) {
                GH gh(work);
                SMS::Constrained_placement<GH, decltype(ecm)> basePlacement(
                    ecm, gh.get_placement());
                BoundaryFixedPlacement<SMS::Constrained_placement<GH, decltype(ecm)>,
                                       decltype(ecm)>
                    boundaryPlacement(ecm, basePlacement, protectedSet,
                                      prepassEdge);
                BoundaryOnlyCost<GH, decltype(prepassEdge)> boundaryCost(
                    gh, prepassEdge);
                SMS::edge_collapse(work, stop,
                                   CGAL::parameters::geom_traits(Kernel())
                                       .edge_is_constrained_map(ecm)
                                       .get_cost(boundaryCost)
                                       .get_placement(boundaryPlacement)
                                       .filter(filter));
            };
            for (int prepassPass = 0; prepassPass < 3; ++prepassPass) {
                const std::size_t before = work.number_of_vertices();
                if (devTree) {
                    DeviationFilter<BaseFilter> filter(
                        devTree.get(), deviationFilterEps, baseFilter);
                    runPrepass(filter);
                } else if (featureFlattened) {
                    runPrepass(foldFilter);
                } else {
                    runPrepass(baseFilter);
                }
                if (work.number_of_vertices() == before) break;
            }
            {
                std::string prepassWhy;
                if (!validateOpenChunk(work, &prepassWhy)) {
                    why = "边界预简化结果无效：" + prepassWhy;
                    return false;
                }
                if (!protectedFeatureKeys.empty()) {
                    std::set<Key3> present;
                    for (auto v : work.vertices())
                        present.insert(pointKey(work.point(v)));
                    for (const Key3& k : protectedFeatureKeys) {
                        if (present.find(k) == present.end()) {
                            why = "受保护特征顶点丢失";
                            return false;
                        }
                    }
                }
            }
            // 边界直边已最简：剩余边界边全部固定，重建内部边约束后做整体简化。
            for (auto e : work.edges()) {
                if (isBorderEdge(e)) {
                    ecm[e] = true;
                    continue;
                }
                const auto h = work.halfedge(e);
                const FaceDesc f1 = work.face(h);
                const FaceDesc f2 = work.face(work.opposite(h));
                bool constrained = !(denseMap[f1] && denseMap[f2]) ||
                                   isFeatureConstrained(f1, f2);
                if (denseFeature[e]) {
                    const VertexDesc u = work.source(h);
                    const VertexDesc v = work.target(h);
                    if (flattenFeatureEdge[e]) constrained = false;
                    if (verticalFeature[e] &&
                        (featureRemovable[u] || featureRemovable[v]))
                        constrained = false;
                }
                ecm[e] = constrained;
            }
            auto runMain = [&](const auto& filter) {
                GH gh(work);
                SMS::Constrained_placement<GH, decltype(ecm)> basePlacement(
                    ecm, gh.get_placement());
                SkipEdgesCost<GH, decltype(verticalFeature)> cost(
                    gh, verticalFeature);
                SMS::edge_collapse(work, stop,
                                   CGAL::parameters::geom_traits(Kernel())
                                       .edge_is_constrained_map(ecm)
                                       .get_cost(cost)
                                       .get_placement(basePlacement)
                                       .filter(filter));
            };
            if (devTree) {
                DeviationFilter<BaseFilter> filter(
                    devTree.get(), deviationFilterEps, baseFilter);
                runMain(filter);
            } else {
                runMain(baseFilter);
            }
            // 平面块 Delaunay 翻转：不改顶点/边界轮廓，只消除 QEM 扇形近重合边。
            flipPlanarDelaunay(work, ecm, denseMap);
        } else {
            GH gh(work);
            SMS::Constrained_placement<GH, decltype(ecm)> basePlacement(
                ecm, gh.get_placement());
            EnvelopeFilter filter(eps, NormalFilter());
            SMS::edge_collapse(work, stop,
                               CGAL::parameters::geom_traits(Kernel())
                                   .edge_is_constrained_map(ecm)
                                   .get_cost(gh.get_cost())
                                   .get_placement(basePlacement)
                                   .filter(filter));
        }
    } catch (const std::exception& e) {
        why = e.what();
        return false;
    } catch (...) {
        why = "未知异常";
        return false;
    }
    if (cancel && cancel->load()) {
        cancelled = true;
        why = "已取消";
        return false;
    }
    if (!validateOpenChunk(work, &why)) return false;
    if (denseOnly) {
        const BoundaryGeometry baseGeom = collectBoundaryGeometry(baseSmesh);
        const BoundaryGeometry outGeom = collectBoundaryGeometry(work);
        if (!boundaryGeometryPreserved(baseGeom, outGeom, protectedBoundaryKeys)) {
            why = "块边界几何发生变化";
            return false;
        }
    } else {
        const BoundarySig outSig = boundarySignature(work);
        if (!(outSig == baseSig)) {
            why = "块边界顶点/边发生变化";
            return false;
        }
    }
    if (denseOnly && !sparseTrianglesPreserved(work, sparseKeys)) {
        why = "已最简区域三角形被修改";
        return false;
    }
    const std::vector<Tri3> outTris = surfaceTriangles(work);
    if (outTris.empty()) {
        why = "简化结果为空";
        return false;
    }
    devOut = measureChunkDeviation(baseTris, outTris);
    workOut = std::move(work);
    return true;
}

// 小步长下，孔底偶尔会多出挂在内部边上的极薄单片，导致整块非流形。
// 只移除第三个顶点独占、距共用边不超过 0.1 微米且在公差内的附片。
// 必须还剩两个方向相反的邻面；后续偏差仍相对未清理的输入计算。
bool removeTinyFins(chunk_detail::PartitionedChunk& base, double tol) {
    std::vector<unsigned> uses(base.positions.size());
    for (const auto& t : base.triangles)
        for (auto v : t) ++uses[v];
    using Edge = std::pair<std::uint32_t, std::uint32_t>;
    struct IncidentFaces { unsigned total = 0, singleTip = 0; };
    std::map<Edge, IncidentFaces> counts;
    const double limit = std::min(tol, 1e-4);
    for (const auto& t : base.triangles) {
        for (int j = 0; j < 3; ++j) {
            const auto a = t[j], b = t[(j + 1) % 3], tip = t[(j + 2) % 3];
            if (uses[tip] != 1 || uses[a] < 3 || uses[b] < 3) continue;
            const Vec3 ab = base.positions[b] - base.positions[a];
            const Vec3 ap = base.positions[tip] - base.positions[a];
            const double u = std::clamp(ap.dot(ab) / ab.lengthSq(), 0.0, 1.0);
            if ((ap - ab * u).lengthSq() <= limit * limit) {
                counts.try_emplace(Edge{a, b});
                counts.try_emplace(Edge{b, a});
            }
        }
    }
    if (counts.empty()) return false;
    for (const auto& t : base.triangles) {
        for (int j = 0; j < 3; ++j) {
            auto it = counts.find({t[j], t[(j + 1) % 3]});
            if (it == counts.end()) continue;
            ++it->second.total;
            if (uses[t[(j + 2) % 3]] == 1) ++it->second.singleTip;
        }
    }
    auto& tris = base.triangles;
    const auto last = std::remove_if(tris.begin(), tris.end(), [&](const auto& t) {
        for (int j = 0; j < 3; ++j) {
            if (uses[t[(j + 2) % 3]] != 1) continue;
            const auto a = t[j], b = t[(j + 1) % 3];
            auto it = counts.find({a, b});
            if (it == counts.end()) continue;
            const auto& opposite = counts.at({b, a});
            if (it->second.total == 2 && opposite.total == 1 &&
                it->second.singleTip == 1 && opposite.singleTip == 0) return true;
        }
        return false;
    });
    if (last == tris.end()) return false;
    tris.erase(last, tris.end());
    PMP::remove_isolated_points_in_polygon_soup(base.positions, tris);
    return true;
}

struct DisplayOutcome {
    ChunkCoord coord;
    ChunkMesh mesh;
    bool simplified = false;
    bool fallback = false;
    bool unchanged = false;
    bool retried = false;
    bool cancelled = false;
    double devOut = 0.0;
    double devIn = 0.0;
    std::string warning;
    std::vector<TriKey> sparseKeys;
    double rimTolerance = 0.0;
};

using RimSamples = std::map<Key3Pair, std::vector<Vec3>>;
using RimVertices = std::map<std::array<float, 3>, VertexDesc>;

// 只收缩平台与竖壁共用的轮廓。移除 v 后，平台用一条弦替换两条短边，
// 侧壁同步更新；开边、分叉、尖角和其它曲面保持原样。
bool collapseRimVertex(SurfaceMesh& sm, VertexDesc v, double tol, double arcTol,
                       double cosTurn, RimSamples& samples, RimVertices& ids) {
    if (CGAL::is_border(v, sm)) return false;
    std::array<HalfedgeDesc, 2> rim;
    int count = 0;
    const Vec3 p = toVec3(sm.point(v));
    for (auto h : halfedges_around_target(v, sm)) {
        const auto u = sm.source(h);
        if (sm.point(u).z() != p.z) continue;
        const auto opposite = sm.opposite(h);
        const bool flatLeft = sm.point(sm.target(sm.next(h))).z() == p.z;
        const bool flatRight = sm.point(sm.target(sm.next(opposite))).z() == p.z;
        if (flatLeft == flatRight) continue;
        if (count == 2) return false;
        rim[count++] = h;
    }
    if (count != 2) return false;
    const Vec3 a = toVec3(sm.point(sm.source(rim[0])));
    const Vec3 b = toVec3(sm.point(sm.source(rim[1])));
    const Vec3 ap = p - a, pb = b - p;
    if (ap.dot(pb) <= cosTurn * ap.length() * pb.length()) return false;
    // 只给平缓转向的竖直壁面使用圆弧公差。斜面、圆角过渡仍走原公差。
    bool vertical = ap.dot(pb) > std::cos(15.0 * kPi / 180.0) * ap.length() * pb.length();
    const Vec3 normal = (b - a).cross({0, 0, 1}).normalized();
    // 整个局部壁面必须落在弦的公差带内，避免只检查顶面而削平下方曲面。
    double lo = std::min(0.0, ap.dot(normal));
    double hi = std::max(0.0, ap.dot(normal));
    for (auto h : halfedges_around_target(v, sm)) {
        const Vec3 q = toVec3(sm.point(sm.source(h)));
        if (q.z != p.z || sm.point(sm.target(sm.next(h))).z() != p.z) {
            const auto n = faceNormal(sm, sm.face(h));
            if (std::fabs(n.z()) >= cosTurn) return false;
        }
        if (q.z == p.z) continue;
        if (!(q.x == p.x && q.y == p.y) && !(q.x == a.x && q.y == a.y) &&
            !(q.x == b.x && q.y == b.y)) vertical = false;
        const double d = (q - a).dot(normal);
        lo = std::min(lo, d);
        hi = std::max(hi, d);
    }
    const double limit = vertical ? arcTol : tol;
    if (hi - lo > limit) return false;
    // 连续合并时，检验被两条旧弦替代的全部采样点，防止逐步削平圆弧。
    const auto ka = pointKey(sm.point(sm.source(rim[0])));
    const auto kb = pointKey(sm.point(sm.source(rim[1])));
    const auto kp = pointKey(sm.point(v));
    const auto left = samples.find(canonicalEdgeKey(ka, kp));
    const auto right = samples.find(canonicalEdgeKey(kp, kb));
    const Vec3 chord = b - a;
    for (auto it : {left, right}) {
        if (it == samples.end()) continue;
        for (const Vec3& q : it->second) {
            const double t = std::clamp((q - a).dot(chord) / chord.lengthSq(), 0.0, 1.0);
            if ((q - a - chord * t).lengthSq() > limit * limit) return false;
        }
    }
    if (ap.lengthSq() > pb.lengthSq() || (ap.lengthSq() == pb.lengthSq() && kb < ka))
        std::swap(rim[0], rim[1]);
    for (auto h : rim) {
        const auto e = sm.edge(h);
        if (!CGAL::Euler::does_satisfy_link_condition(e, sm)) continue;
        const VertexDesc dst = sm.source(h);
        const Point3 target = sm.point(dst);
        const Vec3 next = toVec3(target);
        bool safe = true;
        for (auto around : halfedges_around_target(v, sm)) {
            const auto u = sm.source(around);
            const auto w = sm.target(sm.next(around));
            if (u == dst || w == dst) continue; // 折叠时被删除的两个三角形
            const Vec3 x = toVec3(sm.point(u));
            const Vec3 y = toVec3(sm.point(w));
            const Vec3 before = (x - p).cross(y - p);
            const Vec3 after = (x - next).cross(y - next);
            if (before.dot(after) <= 0.0 || after.lengthSq() <= 4e-24) {
                safe = false;
                break;
            }
        }
        if (!safe) continue;
        const auto kept = CGAL::Euler::collapse_edge(e, sm);
        sm.point(kept) = target;
        // CGAL 可能删除目标顶点的描述符，更新坐标索引以便按同一 XY 顺序
        // 处理上下两圈，避免不一致的折叠方向产生跨越多段圆弧的长对角线。
        auto key = [](const Vec3& q) {
            return std::array<float, 3>{float(q.x), float(q.y), float(q.z)};
        };
        ids.at(key(p)) = SurfaceMesh::null_vertex();
        ids.at(key(next)) = kept;
        auto& merged = samples[canonicalEdgeKey(ka, kb)];
        for (auto it : {left, right}) {
            if (it == samples.end()) continue;
            if (it->second.size() > merged.size()) merged.swap(it->second);
            merged.insert(merged.end(), it->second.begin(), it->second.end());
            samples.erase(it);
        }
        merged.push_back(p);
        return true;
    }
    return false;
}

// 顶面可能恰在 Z 分块面，和槽壁属于不同块。将同一 XY 列中已经简化
// 的块临时按精确坐标连接，保留面归属。整列通过双向偏差门后再一起替换。
void simplifyPlanarRims(std::vector<DisplayOutcome>& parts, std::size_t begin,
                        std::size_t end, const std::vector<const ChunkMesh*>& inputs,
                        const ChunkSimplifyParams& params, double tol, double arcTol, double slack,
                        const std::atomic<bool>* cancel) {
    SurfaceMesh sm;
    auto owner = sm.add_property_map<FaceDesc, std::size_t>("f:owner", 0).first;
    RimVertices ids;
    std::set<Key3> fixed;
    for (std::size_t i = begin; i < end; ++i) {
        const auto& part = parts[i];
        if (!part.simplified) continue;
        if (cancel && cancel->load()) return;
        for (const auto& t : part.sparseKeys) fixed.insert(t.begin(), t.end());
        const auto& m = part.mesh;
        std::vector<VertexDesc> verts;
        for (const auto& v : m.vertices) {
            const std::array<float, 3> xyz{v.px, v.py, v.pz};
            auto [it, added] = ids.try_emplace(xyz);
            if (added) it->second = sm.add_vertex(Point3{v.px, v.py, v.pz});
            verts.push_back(it->second);
        }
        for (std::size_t k = 0; k < m.indices.size(); k += 3) {
            const auto f = sm.add_face(verts[m.indices[k]], verts[m.indices[k + 1]],
                                       verts[m.indices[k + 2]]);
            if (f == SurfaceMesh::null_face()) return;
            owner[f] = i;
        }
    }
    if (sm.is_empty() || !validateOpenChunk(sm, nullptr)) return;
    const auto boundary = boundarySignature(sm);
    const double cosTurn = std::cos(params.featureAngleDeg * kPi / 180.0);
    const auto before = sm.number_of_faces();
    RimSamples samples;
    for (int pass = 0; pass < 4; ++pass) {
        const auto n = sm.number_of_faces();
        for (const auto& entry : ids) {
            if (cancel && cancel->load()) return;
            const auto v = entry.second;
            if (v != SurfaceMesh::null_vertex() && !fixed.count(pointKey(sm.point(v))))
                collapseRimVertex(sm, v, tol, arcTol, cosTurn, samples, ids);
        }
        if (sm.number_of_faces() == n) break;
    }
    if (sm.number_of_faces() == before || !validateOpenChunk(sm, nullptr) ||
        !(boundarySignature(sm) == boundary) || PMP::does_self_intersect(sm)) return;
    std::vector<Vec3> points(sm.num_vertices());
    for (auto v : sm.vertices()) points[v.idx()] = toVec3(sm.point(v));
    std::vector<std::vector<std::array<std::uint32_t, 3>>> tris(end - begin);
    for (auto f : sm.faces()) {
        const auto h = sm.halfedge(f);
        tris[owner[f] - begin].push_back({sm.source(h).idx(), sm.target(h).idx(),
                                         sm.target(sm.next(h)).idx()});
    }
    std::vector<std::pair<ChunkMesh, ChunkDeviation>> candidates(end - begin);
    for (std::size_t i = begin; i < end; ++i) {
        if (!parts[i].simplified) continue;
        if (cancel && cancel->load()) return;
        const auto& faces = tris[i - begin];
        if (faces.empty()) return;
        auto& [mesh, dev] = candidates[i - begin];
        mesh = chunk_detail::makeFlatChunkMesh(points, faces);
        const auto original = chunk_detail::weldChunkMesh(*inputs[i], params.weldEpsilonMm);
        const auto reduced = chunk_detail::weldChunkMesh(mesh, params.weldEpsilonMm);
        if (reduced.triangles.size() != faces.size()) return;
        SurfaceMesh check;
        if (!buildOpenSurfaceMesh(reduced, check, nullptr) ||
            !sparseTrianglesPreserved(check, parts[i].sparseKeys)) return;
        dev = measureChunkDeviation(baseTriangles(original), baseTriangles(reduced));
        if (dev.inToOut > arcTol + slack || dev.outToIn > arcTol + slack) return;
    }
    for (std::size_t i = begin; i < end; ++i) {
        if (!parts[i].simplified) continue;
        auto& [mesh, dev] = candidates[i - begin];
        parts[i].mesh = std::move(mesh);
        parts[i].rimTolerance = arcTol;
        parts[i].devIn = dev.inToOut;
        parts[i].devOut = dev.outToIn;
    }
}

} // namespace

ChunkSimplifyResult simplifyChunksLocal(const TriMesh& fullTruthMesh,
                                        const ChunkSimplifyParams& params,
                                        const std::atomic<bool>* cancel) {
    ChunkSimplifyResult result;
    ChunkSimplifyReport& rep = result.report;
    const Clock::time_point tStart = Clock::now();
    if (cancel && cancel->load()) {
        rep.cancelled = true;
        rep.error = "已取消";
        return result;
    }

    // 阶段 A：基础表面焊接/预检。
    MeshSimplifyParams wp;
    wp.weldEpsilonMm = params.weldEpsilonMm;
    const MeshWeldResult weld = weldExportMesh(fullTruthMesh, wp);
    rep.inputTriangles = weld.inputTriangles;
    if (!weld.ok) {
        rep.ok = false;
        rep.error = weld.error;
        return result;
    }
    rep.inputTriangles = weld.weldedTriangles;

    const double tol =
        params.toleranceMm > 0.0
            ? params.toleranceMm
            : std::clamp(params.autoToleranceRatio * params.dexelStepMm, 0.001, 0.02);
    rep.toleranceUsedMm = tol;
    const double maxAbs = maxAbsOf(weld.mesh.vertices);
    const double slack =
        std::max(1e-5, 8.0 * std::numeric_limits<float>::epsilon() * maxAbs);

    // 阶段 B：分块。
    const auto partitioned = chunk_detail::partitionIntoChunks(weld.mesh, params);
    if (partitioned.empty()) {
        rep.ok = false;
        rep.error = "没有可导出的网格";
        return result;
    }
    rep.chunkCount = partitioned.size();

    // 阶段 C：逐块简化（块间可并行，结果按 ChunkCoord 顺序汇总保证确定性）。
    struct ChunkOutcome {
        ChunkCoord coord;
        ChunkMesh mesh;
        std::size_t triangles = 0;
        bool fallback = false;
        bool retried = false;
        bool cancelled = false;
        double devOut = 0.0;
        double devIn = 0.0;
        std::string warning;
    };

    std::vector<ChunkCoord> keys;
    std::vector<const chunk_detail::PartitionedChunk*> bases;
    keys.reserve(partitioned.size());
    bases.reserve(partitioned.size());
    for (const auto& kv : partitioned) {
        keys.push_back(kv.first);
        bases.push_back(&kv.second);
    }
    const std::size_t n = keys.size();

    auto processChunk = [&](std::size_t idx) -> ChunkOutcome {
        ChunkOutcome out;
        out.coord = keys[idx];
        const chunk_detail::PartitionedChunk& base = *bases[idx];
        auto fallback = [&](const std::string& reason) {
            out.fallback = true;
            out.warning = "块(" + std::to_string(out.coord.x) + "," +
                          std::to_string(out.coord.y) + "," +
                          std::to_string(out.coord.z) + ")回退: " + reason;
            out.mesh =
                chunk_detail::makeFlatChunkMesh(base.positions, base.triangles);
            out.triangles = out.mesh.indices.size() / 3u;
        };
        if (cancel && cancel->load()) {
            out.cancelled = true;
            return out;
        }
        if (chunk_detail::testForceFallbackChunkOrdinal >= 0 &&
            static_cast<int>(idx) == chunk_detail::testForceFallbackChunkOrdinal) {
            fallback("测试注入失败");
            return out;
        }
        SurfaceMesh baseSmesh;
        std::string why;
        if (!buildOpenSurfaceMesh(base, baseSmesh, &why)) {
            fallback(why);
            return out;
        }
        const BoundarySig baseSig = boundarySignature(baseSmesh);
        const std::vector<Tri3> baseTris = baseTriangles(base);

        bool accepted = false;
        SurfaceMesh acceptedMesh;
        ChunkDeviation acceptedDev;
        bool chunkRetried = false;
        for (int attempt = 0; attempt < 3; ++attempt) {
            if (cancel && cancel->load()) {
                out.cancelled = true;
                return out;
            }
            const double eps = tol / static_cast<double>(1 << attempt);
            SurfaceMesh work;
            ChunkDeviation dev;
            std::string attemptWhy;
            bool cancelled = false;
            bool featureFlattened = false;
            const bool ok = simplifyOneAttempt(
                base, baseSmesh, baseSig, baseTris, eps, 0.0,
                params.featureAngleDeg, cancel, false, 0.0, 0.0, nullptr, {},
                work, dev, attemptWhy, cancelled, featureFlattened);
            if (cancelled) {
                out.cancelled = true;
                return out;
            }
            if (ok && dev.outToIn <= tol + slack && dev.inToOut <= tol + slack) {
                if (attempt > 0) chunkRetried = true;
                accepted = true;
                acceptedMesh = std::move(work);
                acceptedDev = dev;
                break;
            }
            why = ok ? "偏差超过容限" : attemptWhy;
        }
        if (!accepted) {
            fallback(why);
            return out;
        }
        std::vector<Vec3> outPos;
        std::vector<std::array<std::uint32_t, 3>> outTris;
        surfaceToGeometry(acceptedMesh, outPos, outTris);
        ChunkMesh mesh = chunk_detail::makeFlatChunkMesh(outPos, outTris);
        if (mesh.indices.empty()) {
            fallback("简化后无有效三角形");
            return out;
        }
        out.mesh = std::move(mesh);
        out.triangles = out.mesh.indices.size() / 3u;
        out.retried = chunkRetried;
        out.devOut = acceptedDev.outToIn;
        out.devIn = acceptedDev.inToOut;
        return out;
    };

    std::size_t nThreads = params.workerThreads;
    if (nThreads == 0) {
        const unsigned hc = std::thread::hardware_concurrency();
        nThreads = static_cast<std::size_t>(std::clamp<unsigned>(
            hc > 1 ? hc - 1 : 1u, 1u, 8u));
    }
    nThreads = std::clamp<std::size_t>(nThreads, 1u, n);
    std::vector<ChunkOutcome> outcomes(n);
    if (nThreads <= 1) {
        for (std::size_t i = 0; i < n; ++i) {
            outcomes[i] = processChunk(i);
            if (chunk_detail::testAfterChunkHook)
                chunk_detail::testAfterChunkHook(i);
        }
    } else {
        std::atomic<std::size_t> next{0};
        std::vector<std::thread> threads;
        threads.reserve(nThreads);
        for (std::size_t t = 0; t < nThreads; ++t) {
            threads.emplace_back([&]() {
                for (;;) {
                    const std::size_t i = next.fetch_add(1);
                    if (i >= n) break;
                    outcomes[i] = processChunk(i);
                    if (chunk_detail::testAfterChunkHook)
                        chunk_detail::testAfterChunkHook(i);
                }
            });
        }
        for (std::thread& th : threads) th.join();
    }

    // 最后一块完成/偏差测量/结果汇总前的取消检查（避免最后阶段置位被忽略）。
    if (cancel && cancel->load()) {
        rep.cancelled = true;
        rep.error = "已取消";
        rep.ok = false;
        rep.elapsedMs = msSince(tStart);
        result.chunks.clear();
        result.exportMesh.triangles.clear();
        return result;
    }
    for (const ChunkOutcome& out : outcomes) {
        if (out.cancelled) {
            rep.cancelled = true;
            rep.error = "已取消";
            rep.ok = false;
            rep.elapsedMs = msSince(tStart);
            result.chunks.clear();
            result.exportMesh.triangles.clear();
            return result;
        }
    }
    for (ChunkOutcome& out : outcomes) {
        result.chunks[out.coord] = std::move(out.mesh);
        rep.outputTriangles += out.triangles;
        if (out.fallback) {
            ++rep.fallbackChunks;
            if (!rep.warning.empty()) rep.warning += "；";
            rep.warning += out.warning;
        } else {
            ++rep.simplifiedChunks;
            if (out.retried) ++rep.retriedChunks;
            rep.maxDeviationOutToInMm =
                std::max(rep.maxDeviationOutToInMm, out.devOut);
            rep.maxDeviationInToOutMm =
                std::max(rep.maxDeviationInToOutMm, out.devIn);
        }
    }

    result.exportMesh = mergeExportChunks(result.chunks);
    rep.elapsedMs = msSince(tStart);
    rep.ok = true;
    return result;
}

ChunkSimplifyResult simplifyDisplayChunksLocal(
    const std::map<ChunkCoord, ChunkMesh>& displayChunks,
    const ChunkSimplifyParams& params, const std::atomic<bool>* cancel) {
    ChunkSimplifyResult result;
    ChunkSimplifyReport& rep = result.report;
    const Clock::time_point tStart = Clock::now();
    if (cancel && cancel->load()) {
        rep.cancelled = true;
        rep.error = "已取消";
        return result;
    }
    if (displayChunks.empty()) {
        rep.ok = false;
        rep.error = "没有可导出的网格";
        return result;
    }
    const double tol =
        params.toleranceMm > 0.0
            ? params.toleranceMm
            : std::clamp(params.autoToleranceRatio * params.dexelStepMm, 0.001, 0.02);
    rep.toleranceUsedMm = tol;
    const double chunkSize = params.chunkSize > 0.0 ? params.chunkSize : 10.0;
    const double denseThreshold = params.denseEdgeThresholdMm > 0.0
                                      ? params.denseEdgeThresholdMm
                                      : 0.25 * chunkSize;
    double maxAbsCoord = 0.0;
    std::size_t inputTris = 0;
    for (const auto& kv : displayChunks) {
        inputTris += kv.second.indices.size() / 3u;
        for (const MeshVertex& v : kv.second.vertices) {
            if (!std::isfinite(v.px) || !std::isfinite(v.py) || !std::isfinite(v.pz))
                continue;
            maxAbsCoord = std::max({maxAbsCoord, std::fabs(static_cast<double>(v.px)),
                                    std::fabs(static_cast<double>(v.py)),
                                    std::fabs(static_cast<double>(v.pz))});
        }
    }
    rep.inputTriangles = inputTris;
    rep.chunkCount = displayChunks.size();
    // 原始面和共享裁剪轮廓均须保留，不再对已裁剪的表面做折叠或重新缝合。
    if (std::all_of(displayChunks.begin(), displayChunks.end(), [](const auto& kv) {
            return kv.second.sources.size() * 3 == kv.second.indices.size();
        })) {
        result.chunks = displayChunks;
        result.exportMesh = mergeExportChunks(result.chunks);
        rep.outputTriangles = inputTris;
        rep.unchangedChunks = rep.chunkCount;
        rep.elapsedMs = msSince(tStart);
        rep.ok = true;
        return result;
    }
    const double slack =
        std::max(1e-5, 8.0 * std::numeric_limits<float>::epsilon() * maxAbsCoord);

    std::vector<ChunkCoord> keys;
    std::vector<const ChunkMesh*> inputs;
    keys.reserve(displayChunks.size());
    inputs.reserve(displayChunks.size());
    for (const auto& kv : displayChunks) {
        keys.push_back(kv.first);
        inputs.push_back(&kv.second);
    }
    const std::size_t n = keys.size();
    const GlobalFeatureHints featureHints = buildGlobalFeatureHints(
        displayChunks, params.weldEpsilonMm, denseThreshold,
        params.featureAngleDeg, params.dexelStepMm);

    auto processChunk = [&](std::size_t idx) -> DisplayOutcome {
        DisplayOutcome out;
        out.coord = keys[idx];
        const ChunkMesh& orig = *inputs[idx];
        auto keepOriginal = [&]() {
            out.mesh = orig;
        };
        auto fallback = [&](const std::string& reason) {
            out.fallback = true;
            out.warning = "块(" + std::to_string(out.coord.x) + "," +
                          std::to_string(out.coord.y) + "," +
                          std::to_string(out.coord.z) + ")回退: " + reason;
            keepOriginal();
        };
        if (cancel && cancel->load()) {
            out.cancelled = true;
            return out;
        }
        chunk_detail::PartitionedChunk base =
            chunk_detail::weldChunkMesh(orig, params.weldEpsilonMm);
        if (base.triangles.empty()) {
            out.unchanged = true;
            keepOriginal();
            return out;
        }
        bool hasDense = false;
        std::vector<TriKey> sparseKeys;
        for (const auto& t : base.triangles) {
            const Vec3& a = base.positions[t[0]];
            const Vec3& b = base.positions[t[1]];
            const Vec3& c = base.positions[t[2]];
            const Point3 pa{a.x, a.y, a.z};
            const Point3 pb{b.x, b.y, b.z};
            const Point3 pc{c.x, c.y, c.z};
            const double len = minEdgeLength(pa, pb, pc);
            if (len > 1e-12 && len < denseThreshold) {
                hasDense = true;
            } else {
                sparseKeys.push_back(triangleKey(pa, pb, pc));
            }
        }
        if (!hasDense) {
            out.unchanged = true;
            keepOriginal();
            return out;
        }
        std::sort(sparseKeys.begin(), sparseKeys.end());

        SurfaceMesh baseSmesh;
        std::string why;
        const std::vector<Tri3> baseTris = baseTriangles(base);
        if (!buildOpenSurfaceMesh(base, baseSmesh, &why)) {
            baseSmesh.clear();
            if (params.twoPointFiveAxis || !removeTinyFins(base, tol) ||
                !buildOpenSurfaceMesh(base, baseSmesh, &why)) {
                fallback(why);
                return out;
            }
        }
        const BoundarySig baseSig = boundarySignature(baseSmesh);
        bool accepted = false;
        SurfaceMesh acceptedMesh;
        ChunkDeviation acceptedDev;
        bool chunkRetried = false;
        for (int attempt = 0; attempt < 3; ++attempt) {
            if (cancel && cancel->load()) {
                out.cancelled = true;
                return out;
            }
            const double eps = tol / static_cast<double>(1 << attempt);
            SurfaceMesh work;
            ChunkDeviation dev;
            std::string attemptWhy;
            bool cancelled = false;
            bool featureFlattened = false;
            const double devFilterEps = attempt == 0 ? 0.0 : eps;
            const bool ok = simplifyOneAttempt(
                base, baseSmesh, baseSig, baseTris, eps, devFilterEps,
                params.featureAngleDeg, cancel, true, denseThreshold,
                params.dexelStepMm, &featureHints, sparseKeys, work, dev,
                attemptWhy, cancelled, featureFlattened, !params.twoPointFiveAxis);
            if (cancelled) {
                out.cancelled = true;
                return out;
            }
            const double flattenTol =
                (params.twoPointFiveAxis && featureFlattened && params.dexelStepMm > 0.0)
                    ? std::max(tol, 0.5 * params.dexelStepMm)
                    : tol;
            if (ok && dev.outToIn <= flattenTol + slack &&
                dev.inToOut <= flattenTol + slack) {
                if (attempt > 0) chunkRetried = true;
                accepted = true;
                acceptedMesh = std::move(work);
                acceptedDev = dev;
                break;
            }
            why = ok ? "偏差超过容限" : attemptWhy;
        }
        if (!accepted) {
            fallback(why);
            return out;
        }
        std::vector<Vec3> outPos;
        std::vector<std::array<std::uint32_t, 3>> outTris;
        surfaceToGeometry(acceptedMesh, outPos, outTris);
        ChunkMesh mesh = chunk_detail::makeFlatChunkMesh(outPos, outTris);
        if (mesh.indices.empty()) {
            fallback("简化后无有效三角形");
            return out;
        }
        out.mesh = std::move(mesh);
        out.simplified = true;
        out.retried = chunkRetried;
        out.sparseKeys = std::move(sparseKeys);
        out.devOut = acceptedDev.outToIn;
        out.devIn = acceptedDev.inToOut;
        return out;
    };

    std::size_t nThreads = params.workerThreads;
    if (nThreads == 0) {
        const unsigned hc = std::thread::hardware_concurrency();
        nThreads = static_cast<std::size_t>(
            std::clamp<unsigned>(hc > 1 ? hc - 1 : 1u, 1u, 8u));
    }
    auto parallelFor = [&](std::size_t count, const auto& fn) {
        const auto workers = std::min(nThreads, count);
        if (workers <= 1) {
            for (std::size_t i = 0; i < count && !(cancel && cancel->load()); ++i) fn(i);
            return;
        }
        std::atomic<std::size_t> next{0};
        std::vector<std::thread> threads;
        threads.reserve(workers);
        for (std::size_t t = 0; t < workers; ++t) {
            threads.emplace_back([&]() {
                for (;;) {
                    const std::size_t i = next.fetch_add(1);
                    if (i >= count || (cancel && cancel->load())) break;
                    fn(i);
                }
            });
        }
        for (std::thread& th : threads) th.join();
    };
    std::vector<DisplayOutcome> outcomes(n);
    parallelFor(n, [&](std::size_t i) { outcomes[i] = processChunk(i); });
    if (cancel && cancel->load()) {
        rep.cancelled = true;
        rep.error = "已取消";
        rep.ok = false;
        rep.elapsedMs = msSince(tStart);
        return result;
    }
    for (const DisplayOutcome& out : outcomes) {
        if (out.cancelled) {
            rep.cancelled = true;
            rep.error = "已取消";
            rep.ok = false;
            rep.elapsedMs = msSince(tStart);
            return result;
        }
    }
    // 先消除逐块简化在共享边界留下的 T 形接缝，否则顶面与壁面可能没有
    // 匹配的半边。列内同步减点保持整列外边界不变，无需再次缝合。
    for (auto& out : outcomes) result.chunks.emplace(out.coord, std::move(out.mesh));
    stitchAllChunkBoundaries(result.chunks, params.chunkOrigin, params.chunkSize);
    std::vector<std::size_t> columns{0};
    for (std::size_t i = 0; i < n; ++i) {
        outcomes[i].mesh = std::move(result.chunks.at(keys[i]));
        if (i && (keys[i].x != keys[i - 1].x || keys[i].y != keys[i - 1].y))
            columns.push_back(i);
    }
    columns.push_back(n);
    const double arcTol = !params.twoPointFiveAxis && params.toleranceMm <= 0.0
        ? std::max(tol, std::min(0.01, 0.2 * params.dexelStepMm)) : tol;
    parallelFor(columns.size() - 1, [&](std::size_t col) {
        try {
            simplifyPlanarRims(outcomes, columns[col], columns[col + 1], inputs,
                               params, tol, arcTol, slack, cancel);
        } catch (const CGAL::Failure_exception&) {
            // 未能建立合法的临时表面时保留已缝合的逐块结果。
        }
    });
    if (cancel && cancel->load()) {
        result.chunks.clear();
        rep.cancelled = true;
        rep.error = "已取消";
        rep.elapsedMs = msSince(tStart);
        return result;
    }
    for (DisplayOutcome& out : outcomes) {
        rep.toleranceUsedMm = std::max(rep.toleranceUsedMm, out.rimTolerance);
        rep.outputTriangles += out.mesh.indices.size() / 3u;
        result.chunks[out.coord] = std::move(out.mesh);
        if (out.unchanged) {
            ++rep.unchangedChunks;
        } else if (out.fallback) {
            ++rep.fallbackChunks;
            if (!rep.warning.empty()) rep.warning += "；";
            rep.warning += out.warning;
        } else if (out.simplified) {
            ++rep.simplifiedChunks;
            if (out.retried) ++rep.retriedChunks;
            rep.maxDeviationOutToInMm =
                std::max(rep.maxDeviationOutToInMm, out.devOut);
            rep.maxDeviationInToOutMm =
                std::max(rep.maxDeviationInToOutMm, out.devIn);
        }
    }
    result.exportMesh = mergeExportChunks(result.chunks);
    rep.elapsedMs = msSince(tStart);
    rep.ok = true;
    return result;
}

} // namespace camx::sim
