#include "Sim/Export/chunk_simplify.h"

#include "Sim/Export/chunk_simplify_internal.h"
#include "Sim/Export/export_mesh_capture.h"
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
#include <CGAL/boost/graph/helpers.h>
#include <CGAL/boost/graph/properties.h>
#include <CGAL/number_utils.h>
#include <CGAL/Polygon_mesh_processing/manifoldness.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/repair_polygon_soup.h>
#include <CGAL/Polyhedral_envelope.h>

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
bool isStraightThroughVec(const Vec3& a, const Vec3& b, const Vec3& c) {
    const Vec3 e1 = a - b;
    const Vec3 e2 = c - b;
    const double l1 = e1.length();
    const double l2 = e2.length();
    if (!(l1 > 1e-12) || !(l2 > 1e-12)) return false;
    const double cosA = e1.dot(e2) / (l1 * l2);
    const double crossN = e1.cross(e2).length() / (l1 * l2);
    return crossN <= 1e-6 && cosA <= -0.999999;
}

bool isStraightThrough(const Point3& a, const Point3& b, const Point3& c) {
    return isStraightThroughVec(toVec3(a), toVec3(b), toVec3(c));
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

// 边界顶点是否不可移除：拐角（两侧边界边不共线）、非流形边界、或关联受约束
// 内部边（特征棱、密集/稀疏分界等）。
template <typename EdgeMap>
bool boundaryVertexIsProtected(VertexDesc v, const SurfaceMesh& sm,
                               const EdgeMap& ecm) {
    std::vector<Point3> nbrs;
    for (auto h : halfedges_around_target(v, sm)) {
        const auto e = edge(h, sm);
        if (sm.face(h) == SurfaceMesh::null_face() ||
            sm.face(sm.opposite(h)) == SurfaceMesh::null_face()) {
            nbrs.push_back(sm.point(sm.source(h)));
        } else if (get(ecm, e)) {
            return true;
        }
    }
    if (nbrs.size() != 2u) return true;
    return !isStraightThrough(nbrs[0], sm.point(v), nbrs[1]);
}

// 边界共线点可被合并，但边界顶点位置始终固定在原始坐标：
// - 边界-内部边：若内部端点是受约束顶点则拒绝折叠，否则落在边界端点原坐标；
// - 边界-边界边：保护端点优先保留原坐标；两端都可移除时取一端原坐标。
// 内部-内部边沿用 CGAL Constrained_placement。
template <typename BasePlacement, typename EdgeMap>
class BoundaryFixedPlacement {
public:
    BoundaryFixedPlacement(EdgeMap ecm, const BasePlacement& base)
        : ecm_(ecm), base_(base) {}

    template <typename Profile>
    std::optional<typename Profile::Point> operator()(const Profile& profile) const {
        const SurfaceMesh& sm = profile.surface_mesh();
        const VertexDesc v0 = profile.v0();
        const VertexDesc v1 = profile.v1();
        const bool b0 = CGAL::is_border(v0, sm).has_value();
        const bool b1 = CGAL::is_border(v1, sm).has_value();
        if (!b0 && !b1) return base_(profile);
        if (b0 && b1) {
            const bool p0 = boundaryVertexIsProtected(v0, sm, ecm_);
            const bool p1 = boundaryVertexIsProtected(v1, sm, ecm_);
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
};

// 第一遍（只处理边界）：把非边界边的 cost 置空，使 CGAL 只折叠边界共线点；
// 此时内部密集网格仍完整，边界链可在不拉扯圆弧附近三角形的情况下收缩到角点。
template <typename BaseCost>
class BoundaryOnlyCost {
public:
    using Update_tag = CGAL::Tag_true;

    explicit BoundaryOnlyCost(const BaseCost& base) : base_(base) {}

    template <typename Profile>
    std::optional<typename Profile::FT> operator()(
        const Profile& profile,
        const std::optional<typename Profile::Point>& placement) const {
        if (!profile.is_v0_v1_a_border() && !profile.is_v1_v0_a_border())
            return std::nullopt;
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
};

using ChunkEnvelope = CGAL::Polyhedral_envelope<Kernel>;

// 基于简化前的块网格建立固定体积包络；边界预简化与主简化都使用同一包络，
// 避免在已变化/变薄的网格上重新构造包络。
std::shared_ptr<ChunkEnvelope> buildChunkEnvelope(const SurfaceMesh& sm,
                                                  double eps) {
    using Vector3i = typename ChunkEnvelope::Vector3i;
    const auto vim = get(boost::vertex_index, sm);
    std::size_t maxVertexIndex = 0;
    for (auto v : sm.vertices()) {
        maxVertexIndex =
            std::max(maxVertexIndex, static_cast<std::size_t>(get(vim, v)) + 1u);
    }
    std::vector<Point3> points(maxVertexIndex);
    for (auto v : sm.vertices()) {
        points[static_cast<std::size_t>(get(vim, v))] = sm.point(v);
    }
    std::vector<Vector3i> faces;
    faces.reserve(sm.number_of_faces());
    for (auto f : sm.faces()) {
        const auto h = sm.halfedge(f);
        faces.push_back(Vector3i{
            static_cast<int>(get(vim, sm.source(h))),
            static_cast<int>(get(vim, sm.target(h))),
            static_cast<int>(get(vim, sm.target(sm.next(h))))});
    }
    return std::make_shared<ChunkEnvelope>(points, faces, eps);
}

template <typename GeomTraits, typename BaseFilter>
class FixedEnvelopeFilter {
public:
    FixedEnvelopeFilter(std::shared_ptr<CGAL::Polyhedral_envelope<GeomTraits>> env,
                        const BaseFilter& base)
        : env_(std::move(env)), base_(base) {}

    template <typename Profile>
    std::optional<typename Profile::Point> operator()(
        const Profile& profile,
        std::optional<typename Profile::Point> op) const {
        using Point = typename Profile::Point;
        op = base_(profile, op);
        if (!op) return op;
        const auto& env = *env_;
        if (!env(*op)) return std::nullopt;
        const auto& link = profile.link();
        auto v = link.back();
        Point pv = get(profile.vertex_point_map(), v);
        for (std::size_t i = 0; i < link.size(); ++i) {
            auto w = link[i];
            Point pw = get(profile.vertex_point_map(), w);
            if (!env(*op, pv, pw)) return std::nullopt;
            pv = pw;
        }
        return op;
    }

private:
    std::shared_ptr<CGAL::Polyhedral_envelope<GeomTraits>> env_;
    BaseFilter base_;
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

struct ChunkDeviation {
    double outToIn = 0.0;
    double inToOut = 0.0;
};

using TriKey = std::array<Key3, 3>;
TriKey triangleKey(const Point3& a, const Point3& b, const Point3& c) {
    TriKey k{pointKey(a), pointKey(b), pointKey(c)};
    std::sort(k.begin(), k.end());
    return k;
}

double maxEdgeLength(const Point3& a, const Point3& b, const Point3& c) {
    const double ab2 = CGAL::to_double((b - a).squared_length());
    const double bc2 = CGAL::to_double((c - b).squared_length());
    const double ca2 = CGAL::to_double((a - c).squared_length());
    const double m2 = std::max({ab2, bc2, ca2});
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

ChunkDeviation measureChunkDeviation(const std::vector<Tri3>& baseTris,
                                     const std::vector<Tri3>& outTris) {
    ChunkDeviation d;
    if (baseTris.empty() || outTris.empty()) return d;
    TriTree baseTree(baseTris.begin(), baseTris.end());
    baseTree.build();
    TriTree outTree(outTris.begin(), outTris.end());
    outTree.build();
    const std::vector<Point3> baseSamples = samplesOf(baseTris);
    const std::vector<Point3> outSamples = samplesOf(outTris);
    for (const Point3& p : outSamples) {
        d.outToIn = std::max(d.outToIn, distToTree(baseTree, p));
    }
    for (const Point3& p : baseSamples) {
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
// denseOnly=true 时只折叠两侧均为"密集"（最长边 < denseThreshold）三角形的内部边，
// 其余边（稀疏三角形边、密集/稀疏交界边、边界、特征棱）全部约束固定。
bool simplifyOneAttempt(const chunk_detail::PartitionedChunk& base,
                        const SurfaceMesh& baseSmesh, const BoundarySig& baseSig,
                        const std::vector<Tri3>& baseTris, double eps,
                        double featureAngleDeg, const std::atomic<bool>* cancel,
                        bool denseOnly, double denseThreshold,
                        const std::vector<TriKey>& sparseKeys, SurfaceMesh& workOut,
                        ChunkDeviation& devOut, std::string& why, bool& cancelled) {
    (void)base;
    cancelled = false;
    SurfaceMesh work = baseSmesh;
    std::vector<Key3> protectedBoundaryKeys;
    try {
        auto densePair = work.add_property_map<FaceDesc, bool>("f:chunk_dense", true);
        auto denseMap = densePair.first;
        if (denseOnly) {
            for (auto f : work.faces()) {
                const auto h = work.halfedge(f);
                const Point3& a = work.point(work.target(h));
                const Point3& b = work.point(work.target(work.next(h)));
                const Point3& c = work.point(work.target(work.next(work.next(h))));
                const double len = maxEdgeLength(a, b, c);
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
            // 第一步：非边界边约束（密集/稀疏分界、特征棱）。
            for (auto e : work.edges()) {
                if (isBorderEdge(e)) continue;
                const auto h = work.halfedge(e);
                const FaceDesc f1 = work.face(h);
                const FaceDesc f2 = work.face(work.opposite(h));
                ecm[e] = !(denseMap[f1] && denseMap[f2]) ||
                         isFeatureConstrained(f1, f2);
            }
            // 第二步：收集边界顶点相邻的边界边；只有"直线中间点且不关联受约束
            // 内部边"的边界顶点允许被移除，其余（拐角/特征交点）固定。
            std::map<std::size_t, std::vector<VertexDesc>> borderNbrs;
            for (auto e : work.edges()) {
                if (!isBorderEdge(e)) continue;
                const auto h = work.halfedge(e);
                const VertexDesc u = work.source(h);
                const VertexDesc v = work.target(h);
                borderNbrs[static_cast<std::size_t>(u)].push_back(v);
                borderNbrs[static_cast<std::size_t>(v)].push_back(u);
            }
            auto remPair =
                work.add_property_map<VertexDesc, bool>("v:chunk_bnd_removable", false);
            auto removable = remPair.first;
            for (auto v : work.vertices()) {
                const auto it = borderNbrs.find(static_cast<std::size_t>(v));
                if (it == borderNbrs.end()) continue; // 内部顶点
                const std::vector<VertexDesc>& nbrs = it->second;
                bool removableV = false;
                if (nbrs.size() == 2u && !vertexIncidentConstrainedEdge(v, work, ecm) &&
                    isStraightThrough(work.point(nbrs[0]), work.point(v),
                                      work.point(nbrs[1]))) {
                    removableV = true;
                }
                removable[v] = removableV;
                if (!removableV) protectedBoundaryKeys.push_back(pointKey(work.point(v)));
            }
            // 第三步：边界边仅在至少一端可移除时放开（用于合并共线中间点）。
            for (auto e : work.edges()) {
                if (!isBorderEdge(e)) continue;
                const auto h = work.halfedge(e);
                const VertexDesc u = work.source(h);
                const VertexDesc v = work.target(h);
                ecm[e] = !(removable[u] || removable[v]);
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
        using BaseFilter = SMS::Bounded_normal_change_filter<>;
        using EnvelopeFilter = SMS::Polyhedral_envelope_filter<Kernel, BaseFilter>;
        ChunkStopPredicate stop;
        stop.cancel = cancel;
        if (denseOnly) {
            const std::shared_ptr<ChunkEnvelope> fixedEnv =
                buildChunkEnvelope(baseSmesh, eps);
            // 第一遍：在内部仍是密集网格时先把边界直边共线点收缩掉。
            {
                GH gh(work);
                SMS::Constrained_placement<GH, decltype(ecm)> basePlacement(
                    ecm, gh.get_placement());
                BoundaryFixedPlacement<SMS::Constrained_placement<GH, decltype(ecm)>,
                                       decltype(ecm)>
                    boundaryPlacement(ecm, basePlacement);
                BoundaryOnlyCost<GH> boundaryCost(gh);
                FixedEnvelopeFilter<Kernel, BaseFilter> filter(fixedEnv,
                                                               BaseFilter());
                SMS::edge_collapse(work, stop,
                                   CGAL::parameters::geom_traits(Kernel())
                                       .edge_is_constrained_map(ecm)
                                       .get_cost(boundaryCost)
                                       .get_placement(boundaryPlacement)
                                       .filter(filter));
            }
            {
                std::string prepassWhy;
                if (!validateOpenChunk(work, &prepassWhy)) {
                    why = "边界预简化结果无效：" + prepassWhy;
                    return false;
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
                ecm[e] = !(denseMap[f1] && denseMap[f2]) ||
                         isFeatureConstrained(f1, f2);
            }
            {
                GH gh(work);
                SMS::Constrained_placement<GH, decltype(ecm)> basePlacement(
                    ecm, gh.get_placement());
                FixedEnvelopeFilter<Kernel, BaseFilter> filter(fixedEnv,
                                                               BaseFilter());
                SMS::edge_collapse(work, stop,
                                   CGAL::parameters::geom_traits(Kernel())
                                       .edge_is_constrained_map(ecm)
                                       .get_cost(gh.get_cost())
                                       .get_placement(basePlacement)
                                       .filter(filter));
            }
        } else {
            GH gh(work);
            SMS::Constrained_placement<GH, decltype(ecm)> basePlacement(
                ecm, gh.get_placement());
            EnvelopeFilter filter(eps, BaseFilter());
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
            const bool ok = simplifyOneAttempt(
                base, baseSmesh, baseSig, baseTris, eps, params.featureAngleDeg,
                cancel, false, 0.0, {}, work, dev, attemptWhy, cancelled);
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
    const double slack =
        std::max(1e-5, 8.0 * std::numeric_limits<float>::epsilon() * maxAbsCoord);

    struct DisplayOutcome {
        ChunkCoord coord;
        ChunkMesh mesh;
        std::size_t triangles = 0;
        bool simplified = false;
        bool fallback = false;
        bool unchanged = false;
        bool retried = false;
        bool cancelled = false;
        double devOut = 0.0;
        double devIn = 0.0;
        std::string warning;
    };
    std::vector<ChunkCoord> keys;
    std::vector<const ChunkMesh*> inputs;
    keys.reserve(displayChunks.size());
    inputs.reserve(displayChunks.size());
    for (const auto& kv : displayChunks) {
        keys.push_back(kv.first);
        inputs.push_back(&kv.second);
    }
    const std::size_t n = keys.size();

    auto processChunk = [&](std::size_t idx) -> DisplayOutcome {
        DisplayOutcome out;
        out.coord = keys[idx];
        const ChunkMesh& orig = *inputs[idx];
        const std::size_t origTris = orig.indices.size() / 3u;
        auto keepOriginal = [&]() {
            out.mesh = orig;
            out.triangles = origTris;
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
            const double len = maxEdgeLength(pa, pb, pc);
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
            const bool ok = simplifyOneAttempt(
                base, baseSmesh, baseSig, baseTris, eps, params.featureAngleDeg,
                cancel, true, denseThreshold, sparseKeys, work, dev, attemptWhy,
                cancelled);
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
        out.simplified = true;
        out.retried = chunkRetried;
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
    nThreads = std::clamp<std::size_t>(nThreads, 1u, n);
    std::vector<DisplayOutcome> outcomes(n);
    if (nThreads <= 1) {
        for (std::size_t i = 0; i < n; ++i) outcomes[i] = processChunk(i);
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
                }
            });
        }
        for (std::thread& th : threads) th.join();
    }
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
    for (DisplayOutcome& out : outcomes) {
        result.chunks[out.coord] = std::move(out.mesh);
        rep.outputTriangles += out.triangles;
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
