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
#include <CGAL/Polygon_mesh_processing/connected_components.h>
#include <CGAL/Polygon_mesh_processing/manifoldness.h>
#include <CGAL/Polygon_mesh_processing/measure.h>
#include <CGAL/Polygon_mesh_processing/orient_polygon_soup.h>
#include <CGAL/Polygon_mesh_processing/orientation.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/remesh_planar_patches.h>
#include <CGAL/Polygon_mesh_processing/repair_polygon_soup.h>
#include <CGAL/Polygon_mesh_processing/self_intersections.h>

#include <boost/graph/graph_traits.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iterator>
#include <limits>
#include <optional>
#include <string>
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
using Clock = std::chrono::steady_clock;
constexpr double kPi = 3.14159265358979323846;

double msSince(Clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

// 面连通分量与有向体积（signedVolume6 = 6 × 有向体积）。
struct FaceComponent {
    std::vector<FaceDesc> faces;
    double signedVolume6 = 0.0;
};

// BFS 提取各面连通分量并累加有向体积（∑ dot(a, b × c)）。
std::vector<FaceComponent> faceComponents(const SurfaceMesh& sm) {
    std::size_t maxFace = 0;
    for (auto f : sm.faces()) {
        maxFace = std::max(maxFace, static_cast<std::size_t>(f) + 1u);
    }
    std::vector<char> visited(maxFace, 0);
    std::vector<FaceComponent> comps;
    for (auto f : sm.faces()) {
        const std::size_t fi = static_cast<std::size_t>(f);
        if (fi >= visited.size() || visited[fi]) continue;
        FaceComponent comp;
        std::vector<FaceDesc> stack{f};
        visited[fi] = 1;
        while (!stack.empty()) {
            const FaceDesc cur = stack.back();
            stack.pop_back();
            comp.faces.push_back(cur);
            const auto h = sm.halfedge(cur);
            const Point3& a = sm.point(sm.target(h));
            const Point3& b = sm.point(sm.target(sm.next(h)));
            const Point3& c = sm.point(sm.target(sm.next(sm.next(h))));
            comp.signedVolume6 +=
                a.x() * (b.y() * c.z() - b.z() * c.y()) +
                a.y() * (b.z() * c.x() - b.x() * c.z()) +
                a.z() * (b.x() * c.y() - b.y() * c.x());
            auto hh = h;
            do {
                const FaceDesc nb = sm.face(sm.opposite(hh));
                if (nb != SurfaceMesh::null_face()) {
                    const std::size_t ni = static_cast<std::size_t>(nb);
                    if (ni < visited.size() && !visited[ni]) {
                        visited[ni] = 1;
                        stack.push_back(nb);
                    }
                }
                hh = sm.next(hh);
            } while (hh != h);
        }
        comps.push_back(std::move(comp));
    }
    return comps;
}

// 把每个闭合连通分量统一为朝外（有向体积 > 0）。
void orientComponentsOutward(SurfaceMesh& sm) {
    for (const FaceComponent& comp : faceComponents(sm)) {
        if (comp.signedVolume6 < 0.0) {
            PMP::reverse_face_orientations(comp.faces, sm);
        }
    }
}

// 闭合、流形（边/顶点）、无退化面、每个连通分量外向校验；可选输出实测标志。
bool checkMeshHealth(const SurfaceMesh& sm, std::string* why, bool* closedOut = nullptr,
                     bool* manifoldOut = nullptr, bool* outwardOut = nullptr) {
    if (closedOut) *closedOut = false;
    if (manifoldOut) *manifoldOut = false;
    if (outwardOut) *outwardOut = false;
    if (sm.number_of_faces() == 0) {
        if (why) *why = "网格为空";
        return false;
    }
    if (!CGAL::is_triangle_mesh(sm)) {
        if (why) *why = "网格不是三角网格";
        return false;
    }
    if (!CGAL::is_closed(sm)) {
        if (why) *why = "网格不闭合";
        return false;
    }
    if (closedOut) *closedOut = true;
    if (!CGAL::is_valid_polygon_mesh(sm)) {
        if (why) *why = "网格无效";
        return false;
    }
    // 退化面（面积 ≤ GeometryTolerance::degenerateTriangleArea = 1e-12 ⇒ 叉积长² ≤ 4e-24）。
    for (auto f : sm.faces()) {
        const auto h = sm.halfedge(f);
        const Point3& p0 = sm.point(sm.target(h));
        const Point3& p1 = sm.point(sm.target(sm.next(h)));
        const Point3& p2 = sm.point(sm.target(sm.next(sm.next(h))));
        const Kernel::Vector_3 cr = CGAL::cross_product(p1 - p0, p2 - p0);
        if (!(CGAL::to_double(cr.squared_length()) > 4e-24)) {
            if (why) *why = "网格包含退化三角形";
            return false;
        }
    }
    std::vector<boost::graph_traits<SurfaceMesh>::halfedge_descriptor> nmv;
    PMP::non_manifold_vertices(sm, std::back_inserter(nmv));
    if (!nmv.empty()) {
        if (why) *why = "网格存在非流形顶点";
        return false;
    }
    if (manifoldOut) *manifoldOut = true;
    for (const FaceComponent& comp : faceComponents(sm)) {
        if (!(comp.signedVolume6 > 0.0)) {
            if (why) *why = "网格法向不朝外";
            return false;
        }
    }
    if (outwardOut) *outwardOut = true;
    return true;
}

// 按 Surface_mesh 内部顶点/面索引输出三角网格。
TriMesh surfaceMeshToTriMesh(SurfaceMesh& sm) {
    sm.collect_garbage();
    TriMesh out;
    out.vertices.resize(sm.number_of_vertices());
    for (auto v : sm.vertices()) {
        const Point3& p = sm.point(v);
        out.vertices[static_cast<std::size_t>(v)] = Vec3{p.x(), p.y(), p.z()};
    }
    out.triangles.reserve(sm.number_of_faces());
    for (auto f : sm.faces()) {
        auto h = sm.halfedge(f);
        const std::size_t v0 = static_cast<std::size_t>(sm.target(h));
        const std::size_t v1 = static_cast<std::size_t>(sm.target(sm.next(h)));
        const std::size_t v2 = static_cast<std::size_t>(sm.target(sm.next(sm.next(h))));
        out.triangles.push_back({static_cast<std::uint32_t>(v0),
                                 static_cast<std::uint32_t>(v1),
                                 static_cast<std::uint32_t>(v2)});
    }
    return out;
}

MeshSimplifyResult failResult(MeshSimplifyResult& r, const std::string& error) {
    r.report.ok = false;
    r.report.error = error;
    return std::move(r);
}

double computeMaxAbsCoord(const TriMesh& mesh) {
    double m = 0.0;
    for (const Vec3& p : mesh.vertices) {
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

using Tri3 = Kernel::Triangle_3;
using TriPrim =
    CGAL::AABB_triangle_primitive_3<Kernel, std::vector<Tri3>::const_iterator>;
using TriTree = CGAL::AABB_tree<CGAL::AABB_traits_3<Kernel, TriPrim>>;

std::vector<Tri3> trianglesFromTriMesh(const TriMesh& mesh) {
    std::vector<Tri3> out;
    out.reserve(mesh.triangles.size());
    for (const auto& t : mesh.triangles) {
        const Vec3& a = mesh.vertices[t[0]];
        const Vec3& b = mesh.vertices[t[1]];
        const Vec3& c = mesh.vertices[t[2]];
        out.emplace_back(Point3{a.x, a.y, a.z}, Point3{b.x, b.y, b.z},
                         Point3{c.x, c.y, c.z});
    }
    return out;
}

std::vector<Tri3> trianglesFromSurface(const SurfaceMesh& sm) {
    std::vector<Tri3> out;
    out.reserve(sm.number_of_faces());
    for (auto f : sm.faces()) {
        const auto h = sm.halfedge(f);
        const Point3& a = sm.point(sm.target(h));
        const Point3& b = sm.point(sm.target(sm.next(h)));
        const Point3& c = sm.point(sm.target(sm.next(sm.next(h))));
        out.emplace_back(a, b, c);
    }
    return out;
}

void addTriSamples(const Point3& a, const Point3& b, const Point3& c,
                   std::vector<Point3>& out) {
    out.emplace_back((a.x() + b.x() + c.x()) / 3.0, (a.y() + b.y() + c.y()) / 3.0,
                     (a.z() + b.z() + c.z()) / 3.0);
    out.emplace_back((a.x() + b.x()) * 0.5, (a.y() + b.y()) * 0.5,
                     (a.z() + b.z()) * 0.5);
    out.emplace_back((b.x() + c.x()) * 0.5, (b.y() + c.y()) * 0.5,
                     (b.z() + c.z()) * 0.5);
    out.emplace_back((c.x() + a.x()) * 0.5, (c.y() + a.y()) * 0.5,
                     (c.z() + a.z()) * 0.5);
}

std::vector<Point3> samplePointsFromTriMesh(const TriMesh& mesh) {
    std::vector<Point3> out;
    out.reserve(mesh.vertices.size() + mesh.triangles.size() * 4u);
    for (const Vec3& v : mesh.vertices) out.emplace_back(v.x, v.y, v.z);
    for (const auto& t : mesh.triangles) {
        const Vec3& a = mesh.vertices[t[0]];
        const Vec3& b = mesh.vertices[t[1]];
        const Vec3& c = mesh.vertices[t[2]];
        addTriSamples(Point3{a.x, a.y, a.z}, Point3{b.x, b.y, b.z},
                      Point3{c.x, c.y, c.z}, out);
    }
    return out;
}

std::vector<Point3> samplePointsFromSurface(const SurfaceMesh& sm) {
    std::vector<Point3> out;
    out.reserve(sm.number_of_vertices() + sm.number_of_faces() * 4u);
    for (auto v : sm.vertices()) out.push_back(sm.point(v));
    for (auto f : sm.faces()) {
        const auto h = sm.halfedge(f);
        const Point3& a = sm.point(sm.target(h));
        const Point3& b = sm.point(sm.target(sm.next(h)));
        const Point3& c = sm.point(sm.target(sm.next(sm.next(h))));
        addTriSamples(a, b, c, out);
    }
    return out;
}

double distanceToTree(const TriTree& tree, const Point3& p) {
    const double sq = CGAL::to_double(tree.squared_distance(p));
    return sq > 0.0 ? std::sqrt(sq) : 0.0;
}

struct DeviationResult {
    double outToInMax = 0.0;
    double inToOutMax = 0.0;
    double rms = 0.0;
};

DeviationResult measureDeviation(const TriTree& origTree, const TriTree& simpTree,
                                 const std::vector<Point3>& origSamples,
                                 const std::vector<Point3>& simpSamples) {
    DeviationResult d;
    double sumSq = 0.0;
    for (const Point3& p : simpSamples) {
        const double dist = distanceToTree(origTree, p);
        d.outToInMax = std::max(d.outToInMax, dist);
        sumSq += dist * dist;
    }
    d.rms = simpSamples.empty() ? 0.0 : std::sqrt(sumSq / simpSamples.size());
    for (const Point3& p : origSamples) {
        d.inToOutMax = std::max(d.inToOutMax, distanceToTree(simpTree, p));
    }
    return d;
}

struct ExportStopPredicate {
    std::size_t maxFaces = 0;
    const std::atomic<bool>* cancel = nullptr;

    template <typename Profile>
    bool operator()(const std::optional<typename Profile::Geom_traits::FT>&,
                    const Profile& profile, std::size_t, std::size_t) const {
        if (cancel && cancel->load()) return true;
        if (maxFaces > 0) {
            const auto& mesh = profile.surface_mesh();
            if (static_cast<std::size_t>(mesh.number_of_faces()) <= maxFaces)
                return true;
        }
        return false;
    }
};

} // namespace

MeshSimplifyResult simplifyMeshForExport(const TriMesh& rawSoup,
                                         const MeshSimplifyParams& params,
                                         const std::atomic<bool>* cancel) {
    MeshSimplifyResult result;
    MeshSimplifyReport& report = result.report;

    if (cancel && cancel->load()) {
        report.cancelled = true;
        report.error = "已取消";
        return result;
    }

    // ---- 阶段 1：合并/焊接/拓扑预检（无 CGAL） ----
    const Clock::time_point tStage1 = Clock::now();
    const MeshWeldResult weld = weldExportMesh(rawSoup, params);
    report.inputTriangles = weld.inputTriangles;
    report.weldedVertices = weld.weldedVertices;
    report.weldedTriangles = weld.weldedTriangles;
    report.inputOpenEdges = weld.openEdges;
    report.inputNonManifoldEdges = weld.nonManifoldEdges;
    report.stageElapsedMs[0] = msSince(tStage1);
    if (!weld.ok) {
        report.ok = false;
        report.error = weld.error;
        return result;
    }
    if (cancel && cancel->load()) {
        report.cancelled = true;
        report.error = "已取消";
        return result;
    }

    // ---- 阶段 2：CGAL 修复、定向、转 Surface_mesh、拆分非流形顶点 ----
    const Clock::time_point tStage2 = Clock::now();
    std::vector<Point3> points;
    points.reserve(weld.mesh.vertices.size());
    for (const Vec3& v : weld.mesh.vertices) points.emplace_back(v.x, v.y, v.z);
    std::vector<std::vector<std::size_t>> polygons;
    polygons.reserve(weld.mesh.triangles.size());
    for (const auto& t : weld.mesh.triangles) {
        polygons.push_back({static_cast<std::size_t>(t[0]),
                            static_cast<std::size_t>(t[1]),
                            static_cast<std::size_t>(t[2])});
    }

    try {
        PMP::repair_polygon_soup(points, polygons);
        PMP::orient_polygon_soup(points, polygons);
        if (!PMP::is_polygon_soup_a_polygon_mesh(polygons)) {
            return failResult(result, "输入网格非流形：无法转换为流形网格");
        }
    } catch (const std::exception& e) {
        return failResult(result, std::string("输入网格修复失败：") + e.what());
    } catch (...) {
        return failResult(result, "输入网格修复失败：未知异常");
    }

    SurfaceMesh smesh;
    try {
        PMP::polygon_soup_to_polygon_mesh(points, polygons, smesh);
        PMP::duplicate_non_manifold_vertices(smesh);
        orientComponentsOutward(smesh);
    } catch (const std::exception& e) {
        return failResult(result, std::string("输入网格转换失败：") + e.what());
    } catch (...) {
        return failResult(result, "输入网格转换失败：未知异常");
    }

    std::string why;
    if (!checkMeshHealth(smesh, &why)) {
        return failResult(result, "输入网格校验失败：" + why);
    }
    report.volumeBefore = CGAL::to_double(PMP::volume(smesh));
    report.stageElapsedMs[1] = msSince(tStage2);

    bool inputSelfIntersecting = false;
    if (params.runSelfIntersectionCheck) {
        const Clock::time_point tSi = Clock::now();
        inputSelfIntersecting = PMP::does_self_intersect(smesh);
        report.stageElapsedMs[4] += msSince(tSi);
    }

    // ---- 阶段 3：平面片精确重网格 ----
    if (params.enablePlanarStage) {
        const Clock::time_point tStage3 = Clock::now();
        bool planarOk = false;
        std::string planarWhy;
        SurfaceMesh planarOut;
        try {
            auto ecmIn =
                smesh.add_property_map<EdgeDesc, bool>("e:planar_constrained", false)
                    .first;
            PMP::remesh_planar_patches(
                smesh, planarOut,
                CGAL::parameters::geom_traits(Kernel())
                    .edge_is_constrained_map(ecmIn)
                    .cosine_of_maximum_angle(params.planarCosThreshold),
                CGAL::parameters::default_values());
            planarOk = checkMeshHealth(planarOut, &planarWhy);
        } catch (const std::exception& e) {
            planarWhy = e.what();
            planarOk = false;
        } catch (...) {
            planarWhy = "未知异常";
            planarOk = false;
        }
        if (planarOk) {
            smesh = std::move(planarOut);
        } else {
            report.warning = "平面片重网格失败，已回退到仅 QEM";
        }
        report.stageElapsedMs[2] = msSince(tStage3);
        if (cancel && cancel->load()) {
            report.cancelled = true;
            report.error = "已取消";
            return result;
        }
    }
    report.planarTriangles = smesh.number_of_faces();

    // ---- 阶段 4/5：受包络约束的 QEM 边折叠 + 校验（in-to-out 失败时 ε 减半重试） ----
    const double tol =
        params.toleranceMm > 0.0
            ? params.toleranceMm
            : std::clamp(params.autoToleranceRatio * params.dexelStepMm, 0.001, 0.02);
    report.toleranceUsedMm = tol;
    const double maxAbsCoord = computeMaxAbsCoord(weld.mesh);
    const double slack =
        std::max(1e-5, 8.0 * std::numeric_limits<float>::epsilon() * maxAbsCoord);

    const SurfaceMesh baseMesh = smesh;
    const std::vector<Tri3> origTris = trianglesFromTriMesh(weld.mesh);
    TriTree origTree(origTris.begin(), origTris.end());
    origTree.build();
    const std::vector<Point3> origSamples = samplePointsFromTriMesh(weld.mesh);

    bool accepted = false;
    bool finalSelfIntersecting = false;
    bool finalClosed = false;
    bool finalManifold = false;
    bool finalOutward = false;
    DeviationResult lastDev;
    std::string lastError;

    for (int attempt = 0; attempt < 3; ++attempt) {
        if (cancel && cancel->load()) {
            report.cancelled = true;
            report.error = "已取消";
            report.ok = false;
            return result;
        }
        smesh = baseMesh;
        const double eps = tol / static_cast<double>(1 << attempt);
        report.qemAttempts = static_cast<std::size_t>(attempt + 1);

        const Clock::time_point tQem = Clock::now();
        {
            // 特征约束边：二面角超过阈值或边界边。
            const std::string ecmName =
                std::string("e:qem_constrained_") + std::to_string(attempt);
            auto ecm = smesh.add_property_map<EdgeDesc, bool>(ecmName, false).first;
            for (auto e : smesh.edges()) {
                const auto h = smesh.halfedge(e);
                const FaceDesc f1 = smesh.face(h);
                const FaceDesc f2 = smesh.face(smesh.opposite(h));
                bool constrained = false;
                if (f1 == SurfaceMesh::null_face() || f2 == SurfaceMesh::null_face()) {
                    constrained = true;
                } else {
                    const Kernel::Vector_3 n1 = faceNormal(smesh, f1);
                    const Kernel::Vector_3 n2 = faceNormal(smesh, f2);
                    const double l1 = CGAL::to_double(n1.squared_length());
                    const double l2 = CGAL::to_double(n2.squared_length());
                    if (l1 <= 1e-24 || l2 <= 1e-24) {
                        constrained = true;
                    } else {
                        const double cosA = std::clamp(CGAL::to_double(n1 * n2), -1.0, 1.0);
                        const double angleDeg = std::acos(cosA) * 180.0 / kPi;
                        constrained = angleDeg > params.featureAngleDeg;
                    }
                }
                ecm[e] = constrained;
            }

            SMS::GarlandHeckbert_plane_policies<SurfaceMesh, Kernel> gh(smesh);
            using PlacementBase = std::decay_t<decltype(gh.get_placement())>;
            SMS::Constrained_placement<PlacementBase, decltype(ecm)> placement(
                ecm, gh.get_placement());
            using BaseFilter = SMS::Bounded_normal_change_filter<>;
            SMS::Polyhedral_envelope_filter<Kernel, BaseFilter> filter(eps,
                                                                        BaseFilter());
            ExportStopPredicate stop;
            stop.maxFaces = params.maxFaces;
            stop.cancel = cancel;
            SMS::edge_collapse(
                smesh, stop,
                CGAL::parameters::geom_traits(Kernel())
                    .edge_is_constrained_map(ecm)
                    .get_cost(gh.get_cost())
                    .get_placement(placement)
                    .filter(filter));
        }
        report.stageElapsedMs[3] += msSince(tQem);
        if (cancel && cancel->load()) {
            report.cancelled = true;
            report.error = "已取消";
            report.ok = false;
            return result;
        }

        const Clock::time_point tVal = Clock::now();
        std::string topoWhy;
        bool attemptClosed = false;
        bool attemptManifold = false;
        bool attemptOutward = false;
        if (!checkMeshHealth(smesh, &topoWhy, &attemptClosed, &attemptManifold,
                             &attemptOutward)) {
            lastError = "简化结果校验失败：" + topoWhy;
            report.stageElapsedMs[4] += msSince(tVal);
            continue;
        }
        finalSelfIntersecting = false;
        if (params.runSelfIntersectionCheck) {
            finalSelfIntersecting = PMP::does_self_intersect(smesh);
            if (finalSelfIntersecting && !inputSelfIntersecting) {
                lastError = "简化结果校验失败：存在自交";
                report.stageElapsedMs[4] += msSince(tVal);
                continue;
            }
        }

        const std::vector<Tri3> simpTris = trianglesFromSurface(smesh);
        TriTree simpTree(simpTris.begin(), simpTris.end());
        simpTree.build();
        const std::vector<Point3> simpSamples = samplePointsFromSurface(smesh);
        lastDev = measureDeviation(origTree, simpTree, origSamples, simpSamples);
        report.stageElapsedMs[4] += msSince(tVal);

        if (lastDev.outToInMax > tol + slack) {
            lastError = "简化结果校验失败：偏差 " + std::to_string(lastDev.outToInMax) +
                        " mm 超过容限 " + std::to_string(tol) + " mm";
            continue;
        }
        if (lastDev.inToOutMax > tol + slack) {
            lastError = "简化结果校验失败：反向偏差 " +
                        std::to_string(lastDev.inToOutMax) + " mm 超过容限 " +
                        std::to_string(tol) + " mm";
            continue;
        }
        finalClosed = attemptClosed;
        finalManifold = attemptManifold;
        finalOutward = attemptOutward;
        accepted = true;
        break;
    }

    if (!accepted) {
        report.ok = false;
        report.error = lastError.empty() ? "简化结果校验失败" : lastError;
        return result;
    }

    report.simplifiedTriangles = smesh.number_of_faces();
    report.volumeAfter = CGAL::to_double(PMP::volume(smesh));
    {
        auto fcc = smesh.add_property_map<FaceDesc, std::size_t>("f:export_cc", 0).first;
        report.components = PMP::connected_components(smesh, fcc);
    }
    report.maxDeviationOutToInMm = lastDev.outToInMax;
    report.maxDeviationInToOutMm = lastDev.inToOutMax;
    report.rmsDeviationMm = lastDev.rms;
    report.selfIntersecting = finalSelfIntersecting;
    report.closed = finalClosed;
    report.manifold = finalManifold;
    report.outward = finalOutward;
    report.ok = true;
    result.mesh = surfaceMeshToTriMesh(smesh);
    return result;
}

} // namespace camx::sim
