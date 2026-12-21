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
#include <optional>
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
        for (auto e : work.edges()) {
            const auto h = work.halfedge(e);
            const FaceDesc f1 = work.face(h);
            const FaceDesc f2 = work.face(work.opposite(h));
            bool constrained = false;
            if (f1 == SurfaceMesh::null_face() || f2 == SurfaceMesh::null_face()) {
                constrained = true;
            } else if (denseOnly && !(denseMap[f1] && denseMap[f2])) {
                constrained = true;
            } else {
                const Kernel::Vector_3 n1 = faceNormal(work, f1);
                const Kernel::Vector_3 n2 = faceNormal(work, f2);
                const double l1 = CGAL::to_double(n1.squared_length());
                const double l2 = CGAL::to_double(n2.squared_length());
                if (l1 <= 1e-24 || l2 <= 1e-24) {
                    constrained = true;
                } else {
                    const double cosA = std::clamp(CGAL::to_double(n1 * n2), -1.0, 1.0);
                    const double angleDeg = std::acos(cosA) * 180.0 / kPi;
                    constrained = angleDeg > featureAngleDeg;
                }
            }
            ecm[e] = constrained;
        }

        SMS::GarlandHeckbert_plane_policies<SurfaceMesh, Kernel> gh(work);
        using PlacementBase = std::decay_t<decltype(gh.get_placement())>;
        SMS::Constrained_placement<PlacementBase, decltype(ecm)> placement(
            ecm, gh.get_placement());
        using BaseFilter = SMS::Bounded_normal_change_filter<>;
        SMS::Polyhedral_envelope_filter<Kernel, BaseFilter> filter(eps, BaseFilter());
        ChunkStopPredicate stop;
        stop.cancel = cancel;
        SMS::edge_collapse(work, stop,
                           CGAL::parameters::geom_traits(Kernel())
                               .edge_is_constrained_map(ecm)
                               .get_cost(gh.get_cost())
                               .get_placement(placement)
                               .filter(filter));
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
    const BoundarySig outSig = boundarySignature(work);
    if (!(outSig == baseSig)) {
        why = "块边界顶点/边发生变化";
        return false;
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
