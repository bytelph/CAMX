// 仿真结果网格导出简化（STL）单元测试。
// Task 1: 阶段 1 焊接/预检、二进制 STL 写、stub 行为（无 CGAL 依赖）。
// 后续任务在此文件追加 CGAL 平面/曲面/场景测试。

#include "Sim/Export/export_mesh_capture.h"
#include "Sim/Export/mesh_simplify.h"
#include "Sim/Chunk/chunk.h"
#include "Sim/Chunk/chunk_manager.h"
#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Common/task_pool.h"
#include "Sim/Demo/three_axis_demo.h"
#include "Sim/Pipeline/batch_sweep_processor.h"
#include "Sim/Render/stock_display_mesh.h"
#include "Sim/Stock/stl_reader.h"
#include "Sim/Tool/tool_mesh.h"
#include "Sim/ZMap/zmap_surface.h"
#include "Sim/ZMap/zmap_sweep.h"
#include "test_runner.h"

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <set>
#include <string>
#include <tuple>
#include <vector>

namespace {

using namespace camx::sim;

void addFlatTri(TriMesh& m, const Vec3& a, const Vec3& b, const Vec3& c) {
    const std::uint32_t base = static_cast<std::uint32_t>(m.vertices.size());
    m.vertices.push_back(a);
    m.vertices.push_back(b);
    m.vertices.push_back(c);
    m.triangles.push_back({base, base + 1u, base + 2u});
}

// 在平面四边形 a-b-c-d（a→b→c→d 逆时针朝外）上做 n×n 细分，flat-shaded。
void addSubdividedQuad(TriMesh& m, const Vec3& a, const Vec3& b, const Vec3& c,
                       const Vec3& d, int n) {
    auto p = [&](int i, int j) {
        const double u = static_cast<double>(i) / static_cast<double>(n);
        const double v = static_cast<double>(j) / static_cast<double>(n);
        return a + (b - a) * u + (d - a) * v;
    };
    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            addFlatTri(m, p(i, j), p(i + 1, j), p(i + 1, j + 1));
            addFlatTri(m, p(i, j), p(i + 1, j + 1), p(i, j + 1));
        }
    }
}

// [0,sx]×[0,sy]×[0,sz] 长方体，6 面各 n×n 细分，flat-shaded（每三角形独立顶点），外法向。
TriMesh makeBoxSoup(double sx, double sy, double sz, int n) {
    TriMesh m;
    const Vec3 p000{0, 0, 0}, p100{sx, 0, 0}, p010{0, sy, 0}, p110{sx, sy, 0};
    const Vec3 p001{0, 0, sz}, p101{sx, 0, sz}, p011{0, sy, sz},
        p111{sx, sy, sz};
    addSubdividedQuad(m, p000, p001, p011, p010, n); // -X
    addSubdividedQuad(m, p100, p110, p111, p101, n); // +X
    addSubdividedQuad(m, p000, p100, p101, p001, n); // -Y
    addSubdividedQuad(m, p010, p011, p111, p110, n); // +Y
    addSubdividedQuad(m, p000, p010, p110, p100, n); // -Z
    addSubdividedQuad(m, p001, p101, p111, p011, n); // +Z
    return m;
}

TriMesh makeGridBoxSoup(int n, double side) { return makeBoxSoup(side, side, side, n); }

// 闭合外向经纬球面：共享顶点，两极单顶点三角扇，中间纬带四边形分 2 三角形。
TriMesh makeSphereMesh(double radius, int lat, int lon) {
    TriMesh m;
    constexpr double kPi = 3.14159265358979323846;
    const std::uint32_t north = 0;
    m.vertices.push_back(Vec3{0.0, 0.0, radius});
    const int ringCount = lat - 1;
    for (int k = 1; k < lat; ++k) {
        const double theta = kPi * static_cast<double>(k) / static_cast<double>(lat);
        const double rr = radius * std::sin(theta);
        const double z = radius * std::cos(theta);
        for (int j = 0; j < lon; ++j) {
            const double phi = 2.0 * kPi * static_cast<double>(j) / static_cast<double>(lon);
            m.vertices.push_back(Vec3{rr * std::cos(phi), rr * std::sin(phi), z});
        }
    }
    const std::uint32_t south = static_cast<std::uint32_t>(m.vertices.size());
    m.vertices.push_back(Vec3{0.0, 0.0, -radius});
    auto ring = [&](int k, int j) -> std::uint32_t {
        const int jj = ((j % lon) + lon) % lon;
        return static_cast<std::uint32_t>(1 + k * lon + jj);
    };
    for (int j = 0; j < lon; ++j) {
        m.triangles.push_back({north, ring(0, j), ring(0, j + 1)});
    }
    for (int k = 0; k + 1 < ringCount; ++k) {
        for (int j = 0; j < lon; ++j) {
            const std::uint32_t a = ring(k, j);
            const std::uint32_t b = ring(k, j + 1);
            const std::uint32_t c = ring(k + 1, j + 1);
            const std::uint32_t d = ring(k + 1, j);
            m.triangles.push_back({a, d, c});
            m.triangles.push_back({a, c, b});
        }
    }
    const int last = ringCount - 1;
    for (int j = 0; j < lon; ++j) {
        m.triangles.push_back({south, ring(last, j + 1), ring(last, j)});
    }
    return m;
}

void addTetraOutward(TriMesh& m, const Vec3 p[4]) {
    static constexpr int kFaces[4][3] = {{1, 2, 3}, {0, 3, 2}, {0, 1, 3}, {0, 2, 1}};
    static constexpr int kOpp[4] = {0, 1, 2, 3};
    for (int f = 0; f < 4; ++f) {
        Vec3 a = p[kFaces[f][0]];
        Vec3 b = p[kFaces[f][1]];
        Vec3 c = p[kFaces[f][2]];
        const Vec3 n = (b - a).cross(c - a);
        if (n.dot(p[kOpp[f]] - a) > 0.0) std::swap(b, c);
        addFlatTri(m, a, b, c);
    }
}

// 两个闭合外向四面体共享一个顶点 (0,0,0)（捏合非流形顶点）。
TriMesh makeTwoTetrahedraSharingVertex() {
    TriMesh m;
    const Vec3 a[4] = {{0, 0, 0}, {2, 0, 0}, {0, 2, 0}, {0, 0, 2}};
    const Vec3 b[4] = {{0, 0, 0}, {-2, 0, 0}, {0, -2, 0}, {0, 0, -2}};
    addTetraOutward(m, a);
    addTetraOutward(m, b);
    return m;
}

TriMesh makeThinSlabSoup() { return makeBoxSoup(20.0, 20.0, 0.05, 10); }

// 闭合但整体法向朝内的四面体（与 makeTetraSoupWithShift(0) 绕向相反）。
TriMesh makeReversedTetraSoup() {
    TriMesh m;
    const Vec3 a[4] = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    addTetraOutward(m, a);
    for (auto& t : m.triangles) std::swap(t[1], t[2]);
    return m;
}

TriMesh makeOpenCubeSoup() {
    TriMesh m = makeGridBoxSoup(1, 2.0);
    m.triangles.pop_back();
    m.vertices.resize(m.vertices.size() - 3u);
    return m;
}

TriMesh makeNonManifoldEdgeSoup() {
    TriMesh m;
    addFlatTri(m, Vec3{0, 0, 0}, Vec3{2, 0, 0}, Vec3{0, 2, 0});
    addFlatTri(m, Vec3{0, 0, 0}, Vec3{2, 0, 0}, Vec3{0, 0, 2});
    addFlatTri(m, Vec3{0, 0, 0}, Vec3{2, 0, 0}, Vec3{0, -2, 0});
    return m;
}

// 闭合外向四面体 (0,0,0),(1,0,0),(0,1,0),(0,0,1)；
// 面 (A,B,D) 上的 B 顶点平移 shift（模拟跨块/浮点量化不一致）。
TriMesh makeTetraSoupWithShift(double shift) {
    TriMesh m;
    const Vec3 A{0, 0, 0}, B{1, 0, 0}, C{0, 1, 0}, D{0, 0, 1};
    const Vec3 Bshift{1.0 + shift, 0, 0};
    addFlatTri(m, B, C, D);
    addFlatTri(m, A, D, C);
    addFlatTri(m, A, Bshift, D);
    addFlatTri(m, A, C, B);
    return m;
}

// 闭合外向凸六棱柱：顶点取有理坐标 (4r,0),(2r,4r),(-2r,4r),(-4r,0),(-2r,-4r),(2r,-4r)，
// 侧面 subdiv×subdiv 四边形细分 flat-shaded，端盖中心扇形。
// 说明：用有理坐标 + subdiv 取 4 的幂（如 4）可让细分边界点在 double 下严格共线，
// 从而在默认精确共面/共线阈值（cos=1）下验证平面片重网格；正六边形含无理数坐标，
// 细分点舍入后不严格共线，精确阈值下会被正确保留为角点。
TriMesh makeHexPrismSoup(int subdiv, double radius, double height) {
    TriMesh m;
    const double r = radius;
    const double hex[6][2] = {{4.0 * r, 0.0},  {2.0 * r, 4.0 * r},
                              {-2.0 * r, 4.0 * r}, {-4.0 * r, 0.0},
                              {-2.0 * r, -4.0 * r}, {2.0 * r, -4.0 * r}};
    Vec3 bottom[6];
    Vec3 top[6];
    for (int k = 0; k < 6; ++k) {
        bottom[k] = Vec3{hex[k][0], hex[k][1], 0.0};
        top[k] = Vec3{hex[k][0], hex[k][1], height};
    }
    for (int k = 0; k < 6; ++k) {
        const int kn = (k + 1) % 6;
        addSubdividedQuad(m, bottom[k], bottom[kn], top[kn], top[k], subdiv);
    }
    const Vec3 topCenter{0, 0, height};
    const Vec3 bottomCenter{0, 0, 0};
    // 端盖必须使用与侧面细分一致的边界顶点（避免 T 型接点导致开放边）。
    std::vector<Vec3> topRim;
    std::vector<Vec3> bottomRim;
    for (int k = 0; k < 6; ++k) {
        const int kn = (k + 1) % 6;
        for (int i = 0; i < subdiv; ++i) {
            const double u = static_cast<double>(i) / static_cast<double>(subdiv);
            topRim.push_back(top[k] + (top[kn] - top[k]) * u);
            bottomRim.push_back(bottom[k] + (bottom[kn] - bottom[k]) * u);
        }
    }
    const std::size_t rimCount = topRim.size();
    for (std::size_t i = 0; i < rimCount; ++i) {
        const Vec3& a = topRim[i];
        const Vec3& b = topRim[(i + 1) % rimCount];
        addFlatTri(m, topCenter, a, b);
        const Vec3& c = bottomRim[i];
        const Vec3& d = bottomRim[(i + 1) % rimCount];
        addFlatTri(m, bottomCenter, d, c);
    }
    return m;
}

void appendDuplicateTri(TriMesh& m, const TriMesh& src, std::size_t triIndex,
                        bool reverse) {
    const auto& t = src.triangles[triIndex];
    Vec3 a = src.vertices[t[0]];
    Vec3 b = src.vertices[t[1]];
    Vec3 c = src.vertices[t[2]];
    if (reverse) std::swap(b, c);
    addFlatTri(m, a, b, c);
}

std::vector<unsigned char> readAllBytes(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    return std::vector<unsigned char>(std::istreambuf_iterator<char>(in),
                                      std::istreambuf_iterator<char>());
}

} // namespace

int main() {
    namespace fs = std::filesystem;
    const fs::path dir = fs::temp_directory_path();

    // ---- 1. 空输入拒绝 ----
    {
        const MeshWeldResult r = weldExportMesh(TriMesh{}, MeshSimplifyParams{});
        CHECK(!r.ok);
        CHECK(r.error == "没有可导出的网格");

        TriMesh degenerateOnly;
        addFlatTri(degenerateOnly, Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{2, 0, 0});
        const MeshWeldResult rd =
            weldExportMesh(degenerateOnly, MeshSimplifyParams{});
        CHECK(!rd.ok);
        CHECK(rd.error == "没有可导出的网格");
        CHECK(rd.inputTriangles == 1u);

        TriMesh outOfRange;
        outOfRange.vertices = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
        outOfRange.triangles = {{0, 1, 3}};
        const MeshWeldResult ro =
            weldExportMesh(outOfRange, MeshSimplifyParams{});
        CHECK(!ro.ok);
        CHECK(ro.error == "没有可导出的网格");

        const MeshSimplifyResult rs =
            simplifyMeshForExport(degenerateOnly, MeshSimplifyParams{});
        CHECK(!rs.report.ok);
        CHECK(rs.report.error == "没有可导出的网格");
        CHECK(rs.report.inputTriangles == 1u);
    }

    // ---- 2. 细分长方体焊接 ----
    {
        const TriMesh raw = makeGridBoxSoup(4, 2.0);
        CHECK(raw.triangles.size() == 192u);
        const MeshWeldResult r = weldExportMesh(raw, MeshSimplifyParams{});
        CHECK(r.inputTriangles == 192u);
        CHECK(r.weldedVertices == 98u); // 5^3 - 3^3
        CHECK(r.weldedTriangles == 192u);
        CHECK(r.openEdges == 0u);
        CHECK(r.nonManifoldEdges == 0u);
        CHECK(r.ok);
        CHECK(r.mesh.vertices.size() == 98u);
        CHECK(r.mesh.triangles.size() == 192u);
    }

    // ---- 3. 缺一面（开放边）拒绝 ----
    {
        const MeshWeldResult r = weldExportMesh(makeOpenCubeSoup(), MeshSimplifyParams{});
        CHECK(!r.ok);
        CHECK(r.openEdges == 3u);
        CHECK(r.error.find("不闭合") != std::string::npos);
    }

    // ---- 4. 三面共边（非流形边）拒绝 ----
    {
        const MeshWeldResult r =
            weldExportMesh(makeNonManifoldEdgeSoup(), MeshSimplifyParams{});
        CHECK(!r.ok);
        CHECK(r.nonManifoldEdges == 1u);
        CHECK(r.error.find("非流形") != std::string::npos);
    }

    // ---- 5. 退化三角形、同向/反向重复面 ----
    {
        const TriMesh cube = makeGridBoxSoup(1, 2.0);
        CHECK(cube.triangles.size() == 12u);

        TriMesh withDegenerate = cube;
        addFlatTri(withDegenerate, Vec3{0, 0, 0}, Vec3{0.5, 0, 0}, Vec3{1, 0, 0});
        const MeshWeldResult rDeg =
            weldExportMesh(withDegenerate, MeshSimplifyParams{});
        CHECK(rDeg.inputTriangles == 13u);
        CHECK(rDeg.weldedTriangles == 12u);
        CHECK(rDeg.ok);

        TriMesh withSameDup = cube;
        appendDuplicateTri(withSameDup, cube, 0, false);
        const MeshWeldResult rSame =
            weldExportMesh(withSameDup, MeshSimplifyParams{});
        CHECK(rSame.weldedTriangles == 12u);
        CHECK(rSame.ok);

        TriMesh withRevDup = cube;
        appendDuplicateTri(withRevDup, cube, 0, true);
        const MeshWeldResult rRev =
            weldExportMesh(withRevDup, MeshSimplifyParams{});
        CHECK(!rRev.ok);
        CHECK(rRev.error.find("重复") != std::string::npos);
    }

    // ---- 6. 焊接容限（显式/自动） ----
    {
        MeshSimplifyParams p;
        p.weldEpsilonMm = 1e-4;
        const MeshWeldResult r1 = weldExportMesh(makeTetraSoupWithShift(5e-5), p);
        CHECK(r1.ok);
        CHECK(r1.weldedVertices == 4u);
        CHECK(r1.weldedTriangles == 4u);
        CHECK(r1.openEdges == 0u);

        p.weldEpsilonMm = 1e-6;
        const MeshWeldResult r2 = weldExportMesh(makeTetraSoupWithShift(5e-5), p);
        CHECK(!r2.ok);
        CHECK(r2.openEdges > 0u);
    }

    // ---- 7. 二进制 STL 写/读回 + 失败清理 ----
    {
        const fs::path stlPath = dir / "camx_test_mesh_simplify_box.stl";
        fs::remove(stlPath);
        const TriMesh cube = weldExportMesh(makeGridBoxSoup(1, 2.0), {}).mesh;
        std::string err = "init";
        const bool ok = writeBinaryStl(stlPath.string(), cube, &err);
        CHECK(ok);
        CHECK(err.empty());

        // 文件头不得以 solid 开头；每面法线单位且与顶点几何法向一致。
        const std::vector<unsigned char> bytes = readAllBytes(stlPath.string());
        CHECK(bytes.size() == 84u + 50u * 12u);
        CHECK(bytes.size() >= 5u);
        CHECK(std::memcmp(bytes.data(), "solid", 5) != 0);
        std::uint32_t count = 0;
        if (bytes.size() >= 84u) {
            std::memcpy(&count, bytes.data() + 80, sizeof(count));
        }
        CHECK(count == 12u);
        for (std::uint32_t t = 0; t + 1 <= count && bytes.size() >= 84u + 50u * (t + 1);
             ++t) {
            const std::size_t off = 84u + static_cast<std::size_t>(t) * 50u;
            float n[3];
            float v[9];
            std::memcpy(n, bytes.data() + off, 12);
            std::memcpy(v, bytes.data() + off + 12, 36);
            const Vec3 nf{n[0], n[1], n[2]};
            CHECK_NEAR(nf.length(), 1.0, 1e-4);
            const Vec3 a{v[0], v[1], v[2]};
            const Vec3 b{v[3], v[4], v[5]};
            const Vec3 c{v[6], v[7], v[8]};
            const Vec3 ng = (b - a).cross(c - a).normalized();
            CHECK(nf.dot(ng) > 0.999);
        }

        const StlReadResult rr = readStlFile(stlPath.string());
        CHECK(rr.ok);
        CHECK(rr.mesh.triangles.size() == 12u);
        const Aabb bb = rr.mesh.boundingBox();
        CHECK_NEAR(bb.min.x, 0.0, 1e-5);
        CHECK_NEAR(bb.min.y, 0.0, 1e-5);
        CHECK_NEAR(bb.min.z, 0.0, 1e-5);
        CHECK_NEAR(bb.max.x, 2.0, 1e-5);
        CHECK_NEAR(bb.max.y, 2.0, 1e-5);
        CHECK_NEAR(bb.max.z, 2.0, 1e-5);

        fs::remove(stlPath);

        const fs::path badPath =
            dir / "camx_no_such_dir_simplify_test" / "x.stl";
        fs::remove_all(badPath.parent_path());
        std::string err2;
        const bool ok2 = writeBinaryStl(badPath.string(), cube, &err2);
        CHECK(!ok2);
        CHECK(!err2.empty());
        CHECK(!fs::exists(badPath));
        CHECK(!fs::exists(badPath.string() + ".tmp"));
    }

    // ---- 8. 预检优先于 CGAL 未启用；stub 行为 ----
    {
        const MeshSimplifyResult pre =
            simplifyMeshForExport(makeOpenCubeSoup(), MeshSimplifyParams{});
        CHECK(!pre.report.ok);
        CHECK(pre.report.error.find("不闭合") != std::string::npos);

        const MeshSimplifyResult r =
            simplifyMeshForExport(makeGridBoxSoup(1, 2.0), MeshSimplifyParams{});
        CHECK(r.report.inputTriangles == 12u);
        CHECK(r.report.weldedTriangles == 12u);
        CHECK(r.report.weldedVertices == 8u);
#ifdef CAMX_HAS_CGAL
        // 后续任务覆盖 ok 路径。
#else
        CHECK(!r.report.ok);
        CHECK(r.report.error == "CGAL 未启用（CAMX_WITH_CGAL=OFF）");
#endif
    }

    // ---- 9. CGAL 平面片重网格：细分立方体 → 12 三角形，零位移/体积精确 ----
    {
        const TriMesh raw = makeGridBoxSoup(20, 10.0);
        const MeshWeldResult weld = weldExportMesh(raw, MeshSimplifyParams{});
        CHECK(weld.ok);
        CHECK(weld.weldedTriangles == 4800u);
        const MeshSimplifyResult r =
            simplifyMeshForExport(raw, MeshSimplifyParams{});
#ifdef CAMX_HAS_CGAL
        CHECK(r.report.ok);
        if (!r.report.ok) std::printf("cgalPlanarCube error: %s\n", r.report.error.c_str());
        CHECK(r.report.closed && r.report.manifold && r.report.outward);
        CHECK(!r.report.selfIntersecting);
        CHECK(r.report.inputTriangles == 4800u);
        CHECK(r.report.weldedTriangles == 4800u);
        CHECK(r.report.planarTriangles == 12u);
        CHECK(r.report.simplifiedTriangles == 12u);
        CHECK(r.mesh.triangles.size() == 12u);
        CHECK_NEAR(r.report.volumeBefore, 1000.0, 1e-6);
        CHECK_NEAR(r.report.volumeAfter, 1000.0, 1e-6);
        std::set<std::tuple<long long, long long, long long>> inputVerts;
        for (const Vec3& v : weld.mesh.vertices) {
            inputVerts.insert({std::llround(v.x * 1e9), std::llround(v.y * 1e9),
                               std::llround(v.z * 1e9)});
        }
        for (const Vec3& v : r.mesh.vertices) {
            CHECK(inputVerts.count({std::llround(v.x * 1e9), std::llround(v.y * 1e9),
                                    std::llround(v.z * 1e9)}) != 0u);
        }
#else
        CHECK(!r.report.ok);
        CHECK(r.report.error == "CGAL 未启用（CAMX_WITH_CGAL=OFF）");
#endif
    }

    // ---- 10. CGAL 平面片重网格：六棱柱 → 20 三角形（6×2 侧面 + 2×4 端盖） ----
    {
        const TriMesh raw = makeHexPrismSoup(4, 2.0, 8.0);
        const MeshSimplifyResult r =
            simplifyMeshForExport(raw, MeshSimplifyParams{});
#ifdef CAMX_HAS_CGAL
        CHECK(r.report.ok);
        if (!r.report.ok) std::printf("cgalPlanarPrism error: %s\n", r.report.error.c_str());
        CHECK(r.report.closed && r.report.manifold && r.report.outward);
        CHECK(r.report.planarTriangles == 20u);
        CHECK(r.report.simplifiedTriangles == 20u);
        // 有理六边形面积 192 × 高 8 = 1536。
        CHECK_NEAR(r.report.volumeBefore, 1536.0, 1e-6);
        CHECK_NEAR(r.report.volumeAfter, 1536.0, 1e-6);
#endif
    }

    // ---- 11. 平面片阶段可关闭（跳过时 planarTriangles == weldedTriangles） ----
    {
        const TriMesh raw = makeGridBoxSoup(8, 2.0);
        MeshSimplifyParams p;
        p.enablePlanarStage = false;
        const MeshSimplifyResult r = simplifyMeshForExport(raw, p);
#ifdef CAMX_HAS_CGAL
        CHECK(r.report.ok);
        CHECK(r.report.planarTriangles == r.report.weldedTriangles);
        CHECK(r.report.planarTriangles == 768u);
        CHECK(r.report.simplifiedTriangles <= 768u);
#else
        CHECK(!r.report.ok);
        CHECK(r.report.error == "CGAL 未启用（CAMX_WITH_CGAL=OFF）");
#endif
    }

    // ---- 12. CGAL QEM：高细分球面 ε=0.01 至少减面 5 倍、双程偏差有界 ----
#ifdef CAMX_HAS_CGAL
    {
        const TriMesh raw = makeSphereMesh(2.0, 48, 96);
        MeshSimplifyParams p;
        p.toleranceMm = 0.01;
        const MeshSimplifyResult r = simplifyMeshForExport(raw, p);
        CHECK(r.report.ok);
        if (!r.report.ok) std::printf("cgalSphereSimplify error: %s\n", r.report.error.c_str());
        CHECK(r.report.closed && r.report.manifold && r.report.outward);
        CHECK(!r.report.selfIntersecting);
        CHECK(r.report.inputTriangles > 8000u);
        CHECK(r.report.simplifiedTriangles * 5u <= r.report.inputTriangles);
        CHECK(r.report.maxDeviationOutToInMm <= 0.01 + 1e-5);
        CHECK(r.report.maxDeviationInToOutMm <= 0.01 + 1e-5);
        CHECK(r.report.rmsDeviationMm <= r.report.maxDeviationOutToInMm + 1e-12);
        CHECK_NEAR(r.report.toleranceUsedMm, 0.01, 1e-12);
        CHECK(std::fabs(r.report.volumeAfter - r.report.volumeBefore) /
                  r.report.volumeBefore <
              0.01);
        CHECK(r.mesh.triangles.size() == r.report.simplifiedTriangles);
        std::printf("cgalSphereSimplify: %zu -> %zu tris, dev %.4g/%.4g mm, attempts %zu, "
                    "ms weld=%.0f fix=%.0f planar=%.0f qem=%.0f val=%.0f\n",
                    r.report.inputTriangles, r.report.simplifiedTriangles,
                    r.report.maxDeviationOutToInMm, r.report.maxDeviationInToOutMm,
                    r.report.qemAttempts, r.report.stageElapsedMs[0],
                    r.report.stageElapsedMs[1], r.report.stageElapsedMs[2],
                    r.report.stageElapsedMs[3], r.report.stageElapsedMs[4]);
    }

    // ---- 13. 容限单调：ε 更大 → 面数不增且更少 ----
    {
        const TriMesh raw = makeSphereMesh(3.0, 32, 64);
        MeshSimplifyParams pSmall;
        pSmall.toleranceMm = 0.02;
        MeshSimplifyParams pLarge;
        pLarge.toleranceMm = 0.1;
        const MeshSimplifyResult a = simplifyMeshForExport(raw, pSmall);
        const MeshSimplifyResult b = simplifyMeshForExport(raw, pLarge);
        CHECK(a.report.ok);
        CHECK(b.report.ok);
        CHECK(a.report.simplifiedTriangles >= b.report.simplifiedTriangles);
        CHECK(b.report.simplifiedTriangles < a.report.simplifiedTriangles);
        CHECK(b.report.maxDeviationOutToInMm <= 0.1 + 1e-5);
        CHECK(b.report.maxDeviationInToOutMm <= 0.1 + 1e-5);
    }

    // ---- 14. 自动容限公式 ----
    {
        const TriMesh raw = makeGridBoxSoup(2, 2.0);
        auto used = [&](double step, double tol) {
            MeshSimplifyParams p;
            p.dexelStepMm = step;
            p.toleranceMm = tol;
            return simplifyMeshForExport(raw, p).report;
        };
        CHECK_NEAR(used(0.5, 0.0).toleranceUsedMm, 0.01, 1e-12);
        CHECK_NEAR(used(0.05, 0.0).toleranceUsedMm, 0.001, 1e-12);
        CHECK_NEAR(used(2.0, 0.0).toleranceUsedMm, 0.02, 1e-12);
        CHECK_NEAR(used(0.5, 0.005).toleranceUsedMm, 0.005, 1e-12);
    }

    // ---- 15. maxFaces 停止谓词 ----
    {
        const TriMesh raw = makeSphereMesh(3.0, 32, 64);
        MeshSimplifyParams p;
        p.toleranceMm = 1.0;
        p.maxFaces = 500;
        const MeshSimplifyResult r = simplifyMeshForExport(raw, p);
        CHECK(r.report.ok);
        CHECK(r.report.simplifiedTriangles <= 500u);
        CHECK(r.report.simplifiedTriangles > 0u);
        CHECK(r.report.closed && r.report.manifold && r.report.outward);
        CHECK(r.report.maxDeviationOutToInMm <= 1.0 + 1e-5);
        CHECK(r.report.maxDeviationInToOutMm <= 1.0 + 1e-5);
    }

    // ---- 16. 捏合非流形顶点拆分：两个闭合分量 ----
    {
        const TriMesh raw = makeTwoTetrahedraSharingVertex();
        const MeshWeldResult w = weldExportMesh(raw, MeshSimplifyParams{});
        CHECK(w.ok);
        CHECK(w.weldedVertices == 7u);
        CHECK(w.weldedTriangles == 8u);
        CHECK(w.openEdges == 0u);
        CHECK(w.nonManifoldEdges == 0u);
        MeshSimplifyParams p;
        p.toleranceMm = 0.01;
        const MeshSimplifyResult r = simplifyMeshForExport(raw, p);
        CHECK(r.report.ok);
        if (!r.report.ok) std::printf("cgalPinchedVertexRepair error: %s\n", r.report.error.c_str());
        CHECK(r.report.closed && r.report.manifold && r.report.outward);
        CHECK(r.report.components == 2u);
        CHECK(r.mesh.vertices.size() == 8u); // 共享顶点已拆分
        CHECK_NEAR(r.report.volumeAfter, 8.0 / 3.0, 1e-6);
    }

    // ---- 16b. 整体内向的闭合输入：应自动翻转为外向 ----
    {
        const TriMesh raw = makeReversedTetraSoup();
        MeshSimplifyParams p;
        p.toleranceMm = 0.01;
        const MeshSimplifyResult r = simplifyMeshForExport(raw, p);
        CHECK(r.report.ok);
        if (!r.report.ok)
            std::printf("cgalReversedTetraOriented error: %s\n", r.report.error.c_str());
        CHECK(r.report.closed && r.report.manifold && r.report.outward);
        CHECK(r.report.volumeAfter > 0.0);
        CHECK_NEAR(r.report.volumeAfter, 1.0 / 6.0, 1e-6);
        // 输出三角形绕向也必须外向（有向体积为正）。
        double vol6 = 0.0;
        for (const auto& t : r.mesh.triangles) {
            const Vec3& a = r.mesh.vertices[t[0]];
            const Vec3& b = r.mesh.vertices[t[1]];
            const Vec3& c = r.mesh.vertices[t[2]];
            vol6 += a.dot(b.cross(c));
        }
        CHECK(vol6 > 0.0);
    }

    // ---- 16c. 多连通分量混合朝向：每个分量都必须外向，体积为正和 ----
    {
        TriMesh raw = makeTwoTetrahedraSharingVertex();
        for (std::size_t k = 4; k < raw.triangles.size(); ++k)
            std::swap(raw.triangles[k][1], raw.triangles[k][2]);
        MeshSimplifyParams p;
        p.toleranceMm = 0.01;
        const MeshSimplifyResult r = simplifyMeshForExport(raw, p);
        CHECK(r.report.ok);
        if (!r.report.ok)
            std::printf("cgalMixedOrientationComponents error: %s\n",
                        r.report.error.c_str());
        CHECK(r.report.closed && r.report.manifold && r.report.outward);
        CHECK(r.report.components == 2u);
        CHECK(r.mesh.vertices.size() == 8u);
        CHECK_NEAR(r.report.volumeAfter, 8.0 / 3.0, 1e-6);
    }

    // ---- 17. 薄板 + 大容限契约：成功则双程偏差必须 ≤ 容限 ----
    {
        const TriMesh raw = makeThinSlabSoup();
        MeshSimplifyParams p;
        p.toleranceMm = 0.5;
        const MeshSimplifyResult r = simplifyMeshForExport(raw, p);
        const double slack = 1e-5;
        const bool contractOk =
            !r.report.ok ||
            (r.report.maxDeviationOutToInMm <= 0.5 + slack &&
             r.report.maxDeviationInToOutMm <= 0.5 + slack && r.report.closed &&
             r.report.manifold && r.report.outward);
        CHECK(contractOk);
    }
#endif

    // ---- 18. 取消 ----
    {
        std::atomic<bool> cancel{true};
        const MeshSimplifyResult r =
            simplifyMeshForExport(makeSphereMesh(10.0, 24, 48), MeshSimplifyParams{},
                                  &cancel);
        CHECK(!r.report.ok);
        CHECK(r.report.cancelled);
        CHECK(r.report.error == "已取消");
        CHECK(r.mesh.triangles.empty());
    }

#ifdef CAMX_HAS_CGAL
    // ---- 19. 确定性 + 简化结果 STL 读回 ----
    {
        const TriMesh raw = makeSphereMesh(10.0, 24, 48);
        MeshSimplifyParams p;
        p.toleranceMm = 0.05;
        const MeshSimplifyResult a = simplifyMeshForExport(raw, p);
        const MeshSimplifyResult b = simplifyMeshForExport(raw, p);
        CHECK(a.report.ok);
        CHECK(b.report.ok);
        CHECK(a.report.simplifiedTriangles == b.report.simplifiedTriangles);
        CHECK_NEAR(a.report.volumeAfter, b.report.volumeAfter, 1e-9);
        CHECK_NEAR(a.report.maxDeviationInToOutMm, b.report.maxDeviationInToOutMm, 1e-9);

        const fs::path stlPath = dir / "camx_test_mesh_simplify_sphere.stl";
        fs::remove(stlPath);
        std::string err;
        CHECK(writeBinaryStl(stlPath.string(), a.mesh, &err));
        const std::vector<unsigned char> bytes = readAllBytes(stlPath.string());
        std::uint32_t count = 0;
        if (bytes.size() >= 84u) std::memcpy(&count, bytes.data() + 80, sizeof(count));
        CHECK(count == a.mesh.triangles.size());
        for (std::uint32_t t = 0; t < count && bytes.size() >= 84u + 50u * (t + 1); ++t) {
            const std::size_t off = 84u + static_cast<std::size_t>(t) * 50u;
            float n[3];
            std::memcpy(n, bytes.data() + off, 12);
            const Vec3 nf{n[0], n[1], n[2]};
            CHECK_NEAR(nf.length(), 1.0, 1e-4);
        }
        const StlReadResult rr = readStlFile(stlPath.string());
        CHECK(rr.ok);
        CHECK(rr.mesh.triangles.size() == a.mesh.triangles.size());
        const Aabb bb = rr.mesh.boundingBox();
        CHECK(bb.min.x >= -10.1 && bb.min.y >= -10.1 && bb.min.z >= -10.1);
        CHECK(bb.max.x <= 10.1 && bb.max.y <= 10.1 && bb.max.z <= 10.1);
        CHECK(bb.max.x - bb.min.x > 19.0);
        fs::remove(stlPath);
    }
    // ---- 20~22. 真实重建场景（ZMap 演示最终表面网格）端到端 ----
    {
        FlatCircleDemo flat = buildFlatCircleDemo(1.0, 24);
        ZMapSweepProcessor proc;
        std::uint64_t sid = 0;
        bool flatApplied = true;
        for (std::size_t i = 0; i + 1 < flat.op.poses.size(); ++i) {
            const ZMapSweepResult sr =
                proc.process(flat.stock, flat.op.profile, flat.op.poses[i],
                             flat.op.poses[i + 1], ++sid);
            if (sr.status != ZMapSweepStatus::Applied) flatApplied = false;
        }
        CHECK(flatApplied);
        const TriMesh flatRaw = buildZMapSurfaceMesh(flat.stock);
        CHECK(!flatRaw.triangles.empty());

        MeshSimplifyParams p;
        p.dexelStepMm = 1.0;
        const MeshSimplifyResult r1 = simplifyMeshForExport(flatRaw, p);
        CHECK(r1.report.ok);
        if (!r1.report.ok)
            std::printf("sceneFlatCircle error: %s\n", r1.report.error.c_str());
        CHECK(r1.report.closed && r1.report.manifold && r1.report.outward);
        CHECK(!r1.report.selfIntersecting);
        CHECK(r1.report.inputTriangles > 5000u);
        CHECK(r1.report.simplifiedTriangles * 2u <= r1.report.inputTriangles);
        CHECK(r1.report.maxDeviationOutToInMm <= 0.02 + 1e-5);
        CHECK(r1.report.maxDeviationInToOutMm <= 0.02 + 1e-5);
        CHECK(std::fabs(r1.report.volumeAfter - r1.report.volumeBefore) /
                  r1.report.volumeBefore <
              0.02);
        std::printf("sceneFlatCircle: %zu -> %zu tris, dev %.4g/%.4g mm, "
                    "ms weld=%.0f fix=%.0f planar=%.0f qem=%.0f val=%.0f\n",
                    r1.report.inputTriangles, r1.report.simplifiedTriangles,
                    r1.report.maxDeviationOutToInMm, r1.report.maxDeviationInToOutMm,
                    r1.report.stageElapsedMs[0], r1.report.stageElapsedMs[1],
                    r1.report.stageElapsedMs[2], r1.report.stageElapsedMs[3],
                    r1.report.stageElapsedMs[4]);

        MeshSimplifyParams pSmall;
        pSmall.toleranceMm = 0.002;
        const MeshSimplifyResult r2 = simplifyMeshForExport(flatRaw, pSmall);
        CHECK(r2.report.ok);
        CHECK(r2.report.closed && r2.report.manifold && r2.report.outward);
        CHECK(r2.report.maxDeviationOutToInMm <= 0.002 + 1e-5);
        CHECK(r2.report.maxDeviationInToOutMm <= 0.002 + 1e-5);
        CHECK(r2.report.simplifiedTriangles >= r1.report.simplifiedTriangles);

        // 球头下孔 ZMap 表面在孔口竖直台阶处存在显示网格 T 型接点（开放边）；
        // 按 spec 红线不猜补面，应被阶段 1 预检明确拒绝。
        BallHoleDemo hole = buildBallHoleDemo(1.0, 12);
        ZMapSweepProcessor proc2;
        std::uint64_t sid2 = 0;
        bool holeApplied = true;
        for (std::size_t i = 0; i + 1 < hole.op.poses.size(); ++i) {
            const ZMapSweepResult sr =
                proc2.process(hole.stock, hole.op.profile, hole.op.poses[i],
                              hole.op.poses[i + 1], ++sid2);
            if (sr.status != ZMapSweepStatus::Applied) holeApplied = false;
        }
        CHECK(holeApplied);
        const TriMesh holeRaw = buildZMapSurfaceMesh(hole.stock);
        CHECK(!holeRaw.triangles.empty());
        const MeshSimplifyResult rh = simplifyMeshForExport(holeRaw, p);
        CHECK(!rh.report.ok);
        CHECK(rh.report.inputOpenEdges > 0u);
        CHECK(rh.report.error.find("不闭合") != std::string::npos);

        // 光滑 ZMap 曲面（无尖锐台阶 → 无 T 型接点，闭合重建网格）端到端简化。
        ZMapModel bump = makeBoxZMapStock(40.0, 40.0, 20.0, 1.0);
        for (int v = 0; v < bump.ny; ++v) {
            for (int u = 0; u < bump.nx; ++u) {
                const double x = bump.xMin + static_cast<double>(u) * bump.dx;
                const double y = bump.yMin + static_cast<double>(v) * bump.dy;
                const double r2 = (x - 20.0) * (x - 20.0) + (y - 20.0) * (y - 20.0);
                bump.mutableHeight(u, v) = 20.0 - 2.0 * std::exp(-r2 / (2.0 * 8.0 * 8.0));
            }
        }
        const TriMesh bumpRaw = buildZMapSurfaceMesh(bump);
        CHECK(!bumpRaw.triangles.empty());
        const MeshSimplifyResult rb = simplifyMeshForExport(bumpRaw, p);
        CHECK(rb.report.ok);
        if (!rb.report.ok)
            std::printf("sceneSmoothBump error: %s\n", rb.report.error.c_str());
        CHECK(rb.report.closed && rb.report.manifold && rb.report.outward);
        CHECK(rb.report.inputTriangles > 2000u);
        CHECK(rb.report.simplifiedTriangles * 2u <= rb.report.inputTriangles);
        CHECK(rb.report.maxDeviationOutToInMm <= 0.02 + 1e-5);
        CHECK(rb.report.maxDeviationInToOutMm <= 0.02 + 1e-5);
        CHECK(std::fabs(rb.report.volumeAfter - rb.report.volumeBefore) /
                  rb.report.volumeBefore <
              0.02);
        std::printf("sceneSmoothBump: %zu -> %zu tris, dev %.4g/%.4g mm, "
                    "ms weld=%.0f fix=%.0f planar=%.0f qem=%.0f val=%.0f\n",
                    rb.report.inputTriangles, rb.report.simplifiedTriangles,
                    rb.report.maxDeviationOutToInMm, rb.report.maxDeviationInToOutMm,
                    rb.report.stageElapsedMs[0], rb.report.stageElapsedMs[1],
                    rb.report.stageElapsedMs[2], rb.report.stageElapsedMs[3],
                    rb.report.stageElapsedMs[4]);
    }
#endif

    // ---- 23. mergeExportChunks：按 map 顺序合并、索引偏移正确 ----
    {
        ChunkMesh a;
        a.vertices = {{0, 0, 0, 0, 0, 1}, {1, 0, 0, 0, 0, 1}, {0, 1, 0, 0, 0, 1}};
        a.indices = {0, 1, 2};
        ChunkMesh b;
        b.vertices = {{2, 0, 0, 0, 0, 1}, {3, 0, 0, 0, 0, 1}, {2, 1, 0, 0, 0, 1}};
        b.indices = {0, 1, 2};
        std::map<ChunkCoord, ChunkMesh> visible;
        visible[ChunkCoord{0, 0, 0}] = a;
        visible[ChunkCoord{1, 0, 0}] = b;
        const TriMesh m = mergeExportChunks(visible);
        CHECK(m.vertices.size() == 6u);
        CHECK(m.triangles.size() == 2u);
        CHECK(m.triangles[0][0] == 0u);
        CHECK(m.triangles[1][0] == 3u);
        CHECK(m.vertices[3].x == 2.0);
        CHECK(m.vertices[5].y == 1.0);
    }

    // ---- 24. effectiveSamplingStepMm：Tri-Dexel / ZMap 有效步长 ----
    {
        const TriDexelModel td =
            makeSolidStock(RectangularStockSpec{100.0, 60.0, 20.0}, 0.5);
        CHECK_NEAR(effectiveSamplingStepMm(td), 0.5, 1e-12);
        ZMapModel z;
        z.dx = 0.25;
        z.dy = 0.3;
        CHECK_NEAR(effectiveSamplingStepMm(z), 0.3, 1e-12);
    }

#ifdef CAMX_HAS_CGAL
    // ---- 25. Tri-Dexel 导出路径：由最终真值模型整模型重建（不经 Chunk 分块） ----
    {
        using namespace camx::sim;
        TriDexelModel model =
            makeSolidStock(RectangularStockSpec{40.0, 40.0, 20.0}, 1.0);
        BallHoleDemo demo = buildBallHoleDemo(1.0, 12);
        BatchOperation op;
        op.profile = demo.op.profile;
        op.tool = revolveProfileWithTolerance(op.profile, 0.005);
        op.poses = demo.op.poses;
        BatchSweepOptions bo;
        bo.tryWholePath = false;
        bo.continuous = true;
        bo.useGpu = false;
        TaskPool pool(2, 16);
        BatchSweepProcessor batch(GeometryTolerance{}, bo);
        const BatchSweepResult br = batch.apply(model, {op}, pool, nullptr);
        CHECK(br.ok);
        const TriMesh raw = reconstructTriDexelExportMesh(model);
        const MeshWeldResult w = weldExportMesh(raw, MeshSimplifyParams{});
        std::printf("exportTriDexelBallHole: raw tris=%zu weld ok=%d open=%zu nm=%zu err=%s\n",
                    raw.triangles.size(), static_cast<int>(w.ok), w.openEdges,
                    w.nonManifoldEdges, w.error.c_str());
        CHECK(w.ok);
        CHECK(w.openEdges == 0u);
        MeshSimplifyParams p;
        p.dexelStepMm = 1.0;
        const MeshSimplifyResult r = simplifyMeshForExport(raw, p);
        CHECK(r.report.ok);
        if (!r.report.ok)
            std::printf("exportTriDexelBallHole simplify error: %s\n",
                        r.report.error.c_str());
        CHECK(r.report.closed && r.report.manifold && r.report.outward);
        CHECK(r.report.simplifiedTriangles < r.report.inputTriangles);
        CHECK(r.report.maxDeviationOutToInMm <= 0.02 + 1e-5);
        CHECK(r.report.maxDeviationInToOutMm <= 0.02 + 1e-5);
    }
#endif

#ifdef CAMX_HAS_CGAL
    // ---- 26. ZMap 导出路径：GUI 分块显示网格不水密 → 必须由真值整模型重建 ----
    {
        FlatCircleDemo demo = buildFlatCircleDemo(1.0, 24);
        const Aabb stockAabb = demo.stock.bounds();
        std::map<ChunkCoord, ChunkMesh> visible = buildStockTileMeshes(
            makeBoxStockMesh(stockAabb), stockAabb, 10.0);
        ChunkManager chunks(ChunkManagerConfig{stockAabb.min, 10.0, 1},
                            GeometryTolerance{});
        ZMapSweepProcessor proc;
        std::uint64_t sid = 0;
        bool applied = true;
        for (std::size_t i = 0; i + 1 < demo.op.poses.size(); ++i) {
            const ZMapSweepResult sr =
                proc.process(demo.stock, demo.op.profile, demo.op.poses[i],
                             demo.op.poses[i + 1], ++sid, &chunks);
            if (sr.status != ZMapSweepStatus::Applied) applied = false;
        }
        CHECK(applied);
        for (const ChunkRebuildRequest& req : chunks.consumeDirtyChunks()) {
            const ChunkSnapshot snap = chunks.createSnapshot(demo.stock, req.coord);
            ChunkMesh cm = chunks.rebuild(snap);
            visible[req.coord] = std::move(cm);
        }
        // 显示分块拼接存在 T 型接点（开放边），不能直接导出。
        const TriMesh chunked = mergeExportChunks(visible);
        const MeshWeldResult wc = weldExportMesh(chunked, MeshSimplifyParams{});
        CHECK(!wc.ok);
        CHECK(wc.openEdges > 0u);
        // 导出必须从最终 ZMap 真值整模型重建，闭合且可简化。
        const TriMesh raw = reconstructZMapExportMesh(demo.stock);
        const MeshWeldResult w = weldExportMesh(raw, MeshSimplifyParams{});
        std::printf("exportZMapFlatCircle: raw tris=%zu weld ok=%d open=%zu err=%s\n",
                    raw.triangles.size(), static_cast<int>(w.ok), w.openEdges,
                    w.error.c_str());
        CHECK(w.ok);
        MeshSimplifyParams p;
        p.dexelStepMm = 1.0;
        const MeshSimplifyResult r = simplifyMeshForExport(raw, p);
        CHECK(r.report.ok);
        if (!r.report.ok)
            std::printf("exportZMapFlatCircle simplify error: %s\n",
                        r.report.error.c_str());
        CHECK(r.report.closed && r.report.manifold && r.report.outward);
        CHECK(r.report.simplifiedTriangles * 2u <= r.report.inputTriangles);
        CHECK(r.report.maxDeviationOutToInMm <= 0.02 + 1e-5);
        CHECK(r.report.maxDeviationInToOutMm <= 0.02 + 1e-5);
    }
#endif

#ifdef CAMX_HAS_CGAL
    // ---- 27. 其余 ZMap 演示的整模型导出网格闭合性诊断 ----
    {
        auto sweep = [](ZMapModel& stock, ZMapSweepProcessor& proc,
                        const DemoOperation& op, std::uint64_t& sid) {
            for (std::size_t i = 0; i + 1 < op.poses.size(); ++i)
                proc.process(stock, op.profile, op.poses[i], op.poses[i + 1], ++sid);
        };
        auto report = [](const char* name, const ZMapModel& stock, bool expectClosed) {
            const TriMesh raw = reconstructZMapExportMesh(stock);
            const MeshWeldResult w = weldExportMesh(raw, MeshSimplifyParams{});
            std::printf("%s: tris=%zu weld ok=%d open=%zu nm=%zu err=%s\n", name,
                        raw.triangles.size(), static_cast<int>(w.ok), w.openEdges,
                        w.nonManifoldEdges, w.error.c_str());
            CHECK(w.ok == expectClosed);
            if (!expectClosed) CHECK(w.openEdges > 0u);
        };
        {
            ThreeAxisTwoLineDemo d = buildThreeAxisTwoLineDemo(1.0, 10);
            ZMapSweepProcessor p;
            std::uint64_t sid = 0;
            sweep(d.stock, p, d.flatOp, sid);
            sweep(d.stock, p, d.ballOp, sid);
            report("zmap3AxisTwoLines", d.stock, false);
        }
        {
            SquareRingDemo d = buildSquareRingDemo(1.0, 12);
            ZMapSweepProcessor p;
            std::uint64_t sid = 0;
            sweep(d.stock, p, d.op, sid);
            report("zmapSquareRing", d.stock, true);
        }
        {
            TriangleRingDemo d = buildTriangleRingDemo(1.0, 12);
            ZMapSweepProcessor p;
            std::uint64_t sid = 0;
            sweep(d.stock, p, d.op, sid);
            report("zmapTriangleRing", d.stock, true);
        }
        {
            ThreeAxisCombinedDemo d = buildThreeAxisCombinedDemo(1.0);
            ZMapSweepProcessor p;
            std::uint64_t sid = 0;
            sweep(d.stock, p, d.circleOp, sid);
            sweep(d.stock, p, d.squareOp, sid);
            sweep(d.stock, p, d.triangleOp, sid);
            sweep(d.stock, p, d.flatLineOp, sid);
            sweep(d.stock, p, d.ballLineOp, sid);
            sweep(d.stock, p, d.ballHoleOp, sid);
            report("zmapCombined", d.stock, false);
        }
    }
#endif

    return camx::test::reportAndExit();
}
