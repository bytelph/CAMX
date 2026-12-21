// 仿真重建网格块内简化（Chunk-local simplification）单元测试。
// 设计见 docs/superpowers/specs/2026-12-21-chunk-internal-simplify-design.md。

#include "Sim/Export/chunk_simplify.h"
#include "Sim/Export/export_mesh_capture.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Demo/three_axis_demo.h"
#include "Sim/ZMap/zmap_sweep.h"
#include "test_runner.h"

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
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

void addSubdividedQuad(TriMesh& m, const Vec3& a, const Vec3& b, const Vec3& c,
                       const Vec3& d, int n) {
    (void)c;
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

// [0,side]^3 长方体，6 面各 n×n 细分，flat-shaded 外向。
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

} // namespace

int main() {
    // ---- 1. 空基础表面 ----
    {
        const ChunkSimplifyResult r = simplifyChunksLocal(TriMesh{}, ChunkSimplifyParams{});
        CHECK(!r.report.ok);
        CHECK(r.report.error == "没有可导出的网格");
        CHECK(r.chunks.empty());
        CHECK(r.exportMesh.triangles.empty());
    }

    // ---- 2. 开放基础表面：预检错误优先于 CGAL 未启用 ----
    {
        const ChunkSimplifyResult r =
            simplifyChunksLocal(makeOpenCubeSoup(), ChunkSimplifyParams{});
        CHECK(!r.report.ok);
        CHECK(r.report.error.find("不闭合") != std::string::npos);
        CHECK(r.chunks.empty());
    }

    // ---- 3. 闭合基础表面：CGAL OFF 时返回明确错误 ----
    {
        const ChunkSimplifyResult r =
            simplifyChunksLocal(makeGridBoxSoup(1, 2.0), ChunkSimplifyParams{});
        CHECK(r.report.inputTriangles == 12u);
#ifdef CAMX_HAS_CGAL
        // 后续任务覆盖 ok 路径。
#else
        CHECK(!r.report.ok);
        CHECK(r.report.error == "CGAL 未启用（CAMX_WITH_CGAL=OFF）");
        CHECK(r.chunks.empty());
        CHECK(r.exportMesh.triangles.empty());
#endif
    }

    // ---- 4. 预取消 ----
    {
        std::atomic<bool> cancel{true};
        const ChunkSimplifyResult r =
            simplifyChunksLocal(makeGridBoxSoup(1, 2.0), ChunkSimplifyParams{}, &cancel);
        CHECK(r.report.cancelled);
        CHECK(!r.report.ok);
        CHECK(r.report.error == "已取消");
        CHECK(r.chunks.empty());
    }

    return camx::test::reportAndExit();
}
