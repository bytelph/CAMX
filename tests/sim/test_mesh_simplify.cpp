// 仿真结果网格导出简化（STL）单元测试。
// Task 1: 阶段 1 焊接/预检、二进制 STL 写、stub 行为（无 CGAL 依赖）。
// 后续任务在此文件追加 CGAL 平面/曲面/场景测试。

#include "Sim/Export/mesh_simplify.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Stock/stl_reader.h"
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

// [0,side]^3 长方体，6 面各 n×n 细分，flat-shaded（每三角形独立顶点），外法向。
TriMesh makeGridBoxSoup(int n, double side) {
    TriMesh m;
    const Vec3 p000{0, 0, 0}, p100{side, 0, 0}, p010{0, side, 0}, p110{side, side, 0};
    const Vec3 p001{0, 0, side}, p101{side, 0, side}, p011{0, side, side},
        p111{side, side, side};
    addSubdividedQuad(m, p000, p001, p011, p010, n); // -X
    addSubdividedQuad(m, p100, p110, p111, p101, n); // +X
    addSubdividedQuad(m, p000, p100, p101, p001, n); // -Y
    addSubdividedQuad(m, p010, p011, p111, p110, n); // +Y
    addSubdividedQuad(m, p000, p010, p110, p100, n); // -Z
    addSubdividedQuad(m, p001, p101, p111, p011, n); // +Z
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

    return camx::test::reportAndExit();
}
