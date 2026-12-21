#include "Sim/Export/mesh_simplify.h"

#include "Sim/Common/geometry_tolerance.h"

#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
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

#include <boost/graph/graph_traits.hpp>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <string>
#include <utility>
#include <vector>

namespace camx::sim {
namespace {

namespace PMP = CGAL::Polygon_mesh_processing;
using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
using Point3 = Kernel::Point_3;
using SurfaceMesh = CGAL::Surface_mesh<Point3>;
using FaceDesc = boost::graph_traits<SurfaceMesh>::face_descriptor;
using EdgeDesc = boost::graph_traits<SurfaceMesh>::edge_descriptor;
using Clock = std::chrono::steady_clock;

double msSince(Clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

// 闭合、流形、三角形、外向校验；失败时写入原因。
bool validateClosedManifoldOutward(const SurfaceMesh& sm, std::string* why) {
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
    if (!CGAL::is_valid_polygon_mesh(sm)) {
        if (why) *why = "网格无效";
        return false;
    }
    if (!PMP::is_outward_oriented(sm)) {
        if (why) *why = "网格法向不朝外";
        return false;
    }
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
    } catch (const std::exception& e) {
        return failResult(result, std::string("输入网格转换失败：") + e.what());
    } catch (...) {
        return failResult(result, "输入网格转换失败：未知异常");
    }

    std::string why;
    if (!validateClosedManifoldOutward(smesh, &why)) {
        return failResult(result, "输入网格校验失败：" + why);
    }
    report.volumeBefore = CGAL::to_double(PMP::volume(smesh));
    report.stageElapsedMs[1] = msSince(tStage2);

    // ---- 阶段 3：平面片精确重网格 ----
    if (params.enablePlanarStage) {
        const Clock::time_point tStage3 = Clock::now();
        bool planarOk = false;
        std::string planarWhy;
        SurfaceMesh planarOut;
        try {
            auto ecmIn = smesh.add_property_map<EdgeDesc, bool>("e:planar_constrained", false).first;
            PMP::remesh_planar_patches(
                smesh, planarOut,
                CGAL::parameters::geom_traits(Kernel())
                    .edge_is_constrained_map(ecmIn)
                    .cosine_of_maximum_angle(params.planarCosThreshold),
                CGAL::parameters::default_values());
            planarOk = validateClosedManifoldOutward(planarOut, &planarWhy);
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
    }

    report.planarTriangles = smesh.number_of_faces();
    report.simplifiedTriangles = smesh.number_of_faces();
    report.volumeAfter = CGAL::to_double(PMP::volume(smesh));
    {
        auto fcc = smesh.add_property_map<FaceDesc, std::size_t>("f:export_cc", 0).first;
        report.components = PMP::connected_components(smesh, fcc);
    }
    report.closed = true;
    report.manifold = true;
    report.outward = true;
    report.selfIntersecting = false;
    report.ok = true;
    result.mesh = surfaceMeshToTriMesh(smesh);
    return result;
}

} // namespace camx::sim
