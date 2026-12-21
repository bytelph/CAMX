// 仿真重建网格块内简化（Chunk-local simplification）单元测试。
// 设计见 docs/superpowers/specs/2026-12-21-chunk-internal-simplify-design.md。

#include "Sim/Export/chunk_simplify.h"
#include "Sim/Export/export_mesh_capture.h"
#include "Sim/Export/mesh_simplify.h"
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

#ifdef CAMX_HAS_CGAL
    // ---- 5. 平面块内简化：边界固定、合并水密、键钳制、确定性 ----
    {
        const TriMesh raw = makeGridBoxSoup(10, 20.0);
        ChunkSimplifyParams p;
        p.chunkOrigin = Vec3{0.0, 0.0, 0.0};
        p.chunkSize = 10.0;
        p.layoutBounds = Aabb{{0.0, 0.0, 0.0}, {20.0, 20.0, 20.0}};
        p.toleranceMm = 0.01;
        p.workerThreads = 1;
        const ChunkSimplifyResult r = simplifyChunksLocal(raw, p);
        CHECK(r.report.ok);
        if (!r.report.ok)
            std::printf("chunkPlanarBox error: %s\n", r.report.error.c_str());
        CHECK(r.report.chunkCount > 1u);
        CHECK(r.report.outputTriangles < r.report.inputTriangles);
        const MeshWeldResult w = weldExportMesh(r.exportMesh, MeshSimplifyParams{});
        CHECK(w.ok);
        CHECK(w.openEdges == 0u);
        CHECK(w.nonManifoldEdges == 0u);
        CHECK(r.report.maxDeviationOutToInMm <= 0.01 + 1e-5);
        CHECK(r.report.maxDeviationInToOutMm <= 0.01 + 1e-5);
        const TriMesh merged = mergeExportChunks(r.chunks);
        CHECK(merged.triangles.size() == r.exportMesh.triangles.size());
        CHECK(merged.vertices.size() == r.exportMesh.vertices.size());

        // 分块索引必须钳制在 layoutBounds 内（最大边界平面归入最后一块）。
        for (const auto& kv : r.chunks) {
            CHECK(kv.first.x >= 0 && kv.first.x <= 1);
            CHECK(kv.first.y >= 0 && kv.first.y <= 1);
            CHECK(kv.first.z >= 0 && kv.first.z <= 1);
        }
        // 10×10×10 盒 + chunkSize 10：所有三角形都在唯一块 {0,0,0}。
        ChunkSimplifyParams p10 = p;
        p10.layoutBounds = Aabb{{0.0, 0.0, 0.0}, {10.0, 10.0, 10.0}};
        const ChunkSimplifyResult r10 =
            simplifyChunksLocal(makeGridBoxSoup(4, 10.0), p10);
        CHECK(r10.report.ok);
        CHECK(r10.report.chunkCount == 1u);
        for (const auto& kv : r10.chunks) {
            CHECK(kv.first.x == 0 && kv.first.y == 0 && kv.first.z == 0);
        }
        // 确定性。
        const ChunkSimplifyResult r2 = simplifyChunksLocal(raw, p);
        CHECK(r2.report.outputTriangles == r.report.outputTriangles);
        CHECK(r2.exportMesh.triangles.size() == r.exportMesh.triangles.size());
        double va = 0.0, vb = 0.0;
        for (const auto& t : r.exportMesh.triangles) {
            va += r.exportMesh.vertices[t[0]].dot(
                r.exportMesh.vertices[t[1]].cross(r.exportMesh.vertices[t[2]]));
        }
        for (const auto& t : r2.exportMesh.triangles) {
            vb += r2.exportMesh.vertices[t[0]].dot(
                r2.exportMesh.vertices[t[1]].cross(r2.exportMesh.vertices[t[2]]));
        }
        CHECK_NEAR(va, vb, 1e-9);
        std::printf("chunkPlanarBox: %zu -> %zu tris, chunks=%zu fallback=%zu retried=%zu dev=%.4g/%.4g\n",
                    r.report.inputTriangles, r.report.outputTriangles,
                    r.report.chunkCount, r.report.fallbackChunks,
                    r.report.retriedChunks, r.report.maxDeviationOutToInMm,
                    r.report.maxDeviationInToOutMm);
    }

    // ---- 6. ZMap 平底刀铣圆：整模型切块简化 + 导出合并水密 + 块键 ----
    {
        FlatCircleDemo demo = buildFlatCircleDemo(1.0, 24);
        ZMapSweepProcessor proc;
        std::uint64_t sid = 0;
        bool applied = true;
        for (std::size_t i = 0; i + 1 < demo.op.poses.size(); ++i) {
            const ZMapSweepResult sr =
                proc.process(demo.stock, demo.op.profile, demo.op.poses[i],
                             demo.op.poses[i + 1], ++sid);
            if (sr.status != ZMapSweepStatus::Applied) applied = false;
        }
        CHECK(applied);
        const TriMesh full = reconstructZMapExportMesh(demo.stock);
        ChunkSimplifyParams p;
        p.chunkOrigin = Vec3{0.0, 0.0, 0.0};
        p.chunkSize = 10.0;
        p.layoutBounds = demo.stock.bounds();
        p.twoPointFiveAxis = true;
        p.dexelStepMm = 1.0;
        p.workerThreads = 2;
        const ChunkSimplifyResult r = simplifyChunksLocal(full, p);
        CHECK(r.report.ok);
        if (!r.report.ok)
            std::printf("chunkFlatCircle error: %s\n", r.report.error.c_str());
        CHECK(r.report.chunkCount > 1u);
        CHECK(r.report.outputTriangles < r.report.inputTriangles);
        const MeshWeldResult w = weldExportMesh(r.exportMesh, MeshSimplifyParams{});
        CHECK(w.ok);
        CHECK(w.openEdges == 0u);
        CHECK(w.nonManifoldEdges == 0u);
        const Aabb b = demo.stock.bounds();
        const int maxX =
            std::max(0, static_cast<int>(std::ceil((b.max.x - p.chunkOrigin.x) /
                                                   p.chunkSize - 1e-12)) - 1);
        const int maxY =
            std::max(0, static_cast<int>(std::ceil((b.max.y - p.chunkOrigin.y) /
                                                   p.chunkSize - 1e-12)) - 1);
        for (const auto& kv : r.chunks) {
            CHECK(kv.first.z == 0);
            CHECK(kv.first.x >= 0 && kv.first.x <= maxX);
            CHECK(kv.first.y >= 0 && kv.first.y <= maxY);
        }
        CHECK(r.report.maxDeviationOutToInMm <= 0.02 + 1e-5);
        CHECK(r.report.maxDeviationInToOutMm <= 0.02 + 1e-5);
        std::printf("chunkFlatCircle: %zu -> %zu tris, chunks=%zu fallback=%zu retried=%zu dev=%.4g/%.4g ms=%.0f\n",
                    r.report.inputTriangles, r.report.outputTriangles,
                    r.report.chunkCount, r.report.fallbackChunks,
                    r.report.retriedChunks, r.report.maxDeviationOutToInMm,
                    r.report.maxDeviationInToOutMm, r.report.elapsedMs);
    }
#endif

    return camx::test::reportAndExit();
}
