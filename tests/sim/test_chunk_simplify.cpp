// 仿真重建网格块内简化（Chunk-local simplification）单元测试。
// 设计见 docs/superpowers/specs/2026-12-21-chunk-internal-simplify-design.md。

#include "Sim/Export/chunk_simplify.h"
#include "Sim/Export/chunk_simplify_internal.h"
#include "Sim/Export/export_mesh_capture.h"
#include "Sim/Export/mesh_simplify.h"
#include "Sim/Chunk/chunk_manager.h"
#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Common/task_pool.h"
#include "Sim/Demo/three_axis_demo.h"
#include "Sim/Pipeline/batch_sweep_processor.h"
#include "Sim/Render/stock_display_mesh.h"
#include "Sim/Tool/tool_mesh.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/NC/tool_pose_interpolator.h"
#include "Sim/ZMap/zmap_sweep.h"
#include "test_runner.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <set>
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

void addFlatChunkTri(ChunkMesh& m, const Vec3& a, const Vec3& b, const Vec3& c) {
    const Vec3 n = (b - a).cross(c - a).normalized();
    const std::uint32_t base = static_cast<std::uint32_t>(m.vertices.size());
    m.vertices.push_back({static_cast<float>(a.x), static_cast<float>(a.y),
                          static_cast<float>(a.z), static_cast<float>(n.x),
                          static_cast<float>(n.y), static_cast<float>(n.z)});
    m.vertices.push_back({static_cast<float>(b.x), static_cast<float>(b.y),
                          static_cast<float>(b.z), static_cast<float>(n.x),
                          static_cast<float>(n.y), static_cast<float>(n.z)});
    m.vertices.push_back({static_cast<float>(c.x), static_cast<float>(c.y),
                          static_cast<float>(c.z), static_cast<float>(n.x),
                          static_cast<float>(n.y), static_cast<float>(n.z)});
    m.indices.push_back(base);
    m.indices.push_back(base + 1u);
    m.indices.push_back(base + 2u);
}

// 已最简的 2 三角形正方形（边长 size，z=0 平面）。
ChunkMesh makeSparseSquareChunk(double size) {
    ChunkMesh m;
    const Vec3 a{0, 0, 0}, b{size, 0, 0}, c{size, size, 0}, d{0, size, 0};
    addFlatChunkTri(m, a, b, c);
    addFlatChunkTri(m, a, c, d);
    m.bounds = Aabb{{0, 0, 0}, {size, size, 0}};
    return m;
}

// 起点 (x0,y0)、n×n 单元、单元边长 cell 的密集平面网格（z=0）。
ChunkMesh makeDenseGridChunk(double x0, double y0, int n, double cell) {
    ChunkMesh m;
    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            const double ax = x0 + i * cell, ay = y0 + j * cell;
            const double bx = ax + cell, by = ay + cell;
            addFlatChunkTri(m, Vec3{ax, ay, 0}, Vec3{bx, ay, 0}, Vec3{bx, by, 0});
            addFlatChunkTri(m, Vec3{ax, ay, 0}, Vec3{bx, by, 0}, Vec3{ax, by, 0});
        }
    }
    return m;
}

void appendChunkMesh(ChunkMesh& dst, const ChunkMesh& src) {
    const std::uint32_t base = static_cast<std::uint32_t>(dst.vertices.size());
    dst.vertices.insert(dst.vertices.end(), src.vertices.begin(), src.vertices.end());
    for (std::uint32_t idx : src.indices) dst.indices.push_back(base + idx);
}

using QKey = std::array<long long, 3>;
bool chunkHasVertex(const ChunkMesh& m, const Vec3& p) {
    for (const MeshVertex& v : m.vertices) {
        if (std::fabs(v.px - static_cast<float>(p.x)) <= 1e-4f &&
            std::fabs(v.py - static_cast<float>(p.y)) <= 1e-4f &&
            std::fabs(v.pz - static_cast<float>(p.z)) <= 1e-4f)
            return true;
    }
    return false;
}

// 统计输出块顶面上位于 Chunk 直边内部、且两侧顶面边界边共线的冗余边界点数。
// 与壁面/特征棱相邻的边界点（折叠会重排特征附近三角化）不计入。
std::size_t countRedundantTopBorderVertices(const ChunkMesh& mesh, const Aabb& cb,
                                            double zTop) {
    using EKey = std::pair<QKey, QKey>;
    auto keyOf = [](const MeshVertex& v) {
        return QKey{std::llround(v.px * 1e5f), std::llround(v.py * 1e5f),
                    std::llround(v.pz * 1e5f)};
    };
    auto edgeKey = [](QKey a, QKey b) {
        if (b < a) std::swap(a, b);
        return EKey{a, b};
    };
    std::set<QKey> wallTopPositions;
    const std::size_t vCount = mesh.vertices.size();
    for (std::size_t k = 0; k + 2 < mesh.indices.size(); k += 3) {
        if (mesh.indices[k] >= vCount || mesh.indices[k + 1] >= vCount ||
            mesh.indices[k + 2] >= vCount)
            continue;
        const MeshVertex& v0 = mesh.vertices[mesh.indices[k]];
        if (std::fabs(v0.nz) >= 0.5f) continue; // 只看非顶/底面（壁面）
        for (int i = 0; i < 3; ++i) {
            const MeshVertex& vi = mesh.vertices[mesh.indices[k + i]];
            if (std::fabs(vi.pz - static_cast<float>(zTop)) <= 1e-3f)
                wallTopPositions.insert(keyOf(vi));
        }
    }
    std::map<QKey, Vec3> coord;
    std::map<EKey, int> edgeCount;
    for (std::size_t k = 0; k + 2 < mesh.indices.size(); k += 3) {
        if (mesh.indices[k] >= vCount || mesh.indices[k + 1] >= vCount ||
            mesh.indices[k + 2] >= vCount)
            continue;
        const MeshVertex* v[3] = {&mesh.vertices[mesh.indices[k]],
                                  &mesh.vertices[mesh.indices[k + 1]],
                                  &mesh.vertices[mesh.indices[k + 2]]};
        if (std::fabs(v[0]->pz - static_cast<float>(zTop)) > 1e-3f ||
            std::fabs(v[1]->pz - static_cast<float>(zTop)) > 1e-3f ||
            std::fabs(v[2]->pz - static_cast<float>(zTop)) > 1e-3f ||
            v[0]->nz < 0.5f)
            continue;
        for (int i = 0; i < 3; ++i) {
            const QKey ka = keyOf(*v[i]);
            const QKey kb = keyOf(*v[(i + 1) % 3]);
            coord[ka] = Vec3{v[i]->px, v[i]->py, v[i]->pz};
            coord[kb] = Vec3{v[(i + 1) % 3]->px, v[(i + 1) % 3]->py,
                             v[(i + 1) % 3]->pz};
            ++edgeCount[edgeKey(ka, kb)];
        }
    }
    std::map<QKey, std::vector<QKey>> adj;
    for (const auto& kv : edgeCount) {
        if (kv.second != 1) continue;
        adj[kv.first.first].push_back(kv.first.second);
        adj[kv.first.second].push_back(kv.first.first);
    }
    const auto nearVal = [](double a, double b) { return std::fabs(a - b) <= 1e-3; };
    std::size_t redundant = 0;
    for (const auto& kv : adj) {
        if (kv.second.size() != 2u) continue;
        if (wallTopPositions.count(kv.first) != 0u) continue;
        if (wallTopPositions.count(kv.second[0]) != 0u ||
            wallTopPositions.count(kv.second[1]) != 0u)
            continue;
        const Vec3 p = coord.at(kv.first);
        const bool onX = nearVal(p.x, cb.min.x) || nearVal(p.x, cb.max.x);
        const bool onY = nearVal(p.y, cb.min.y) || nearVal(p.y, cb.max.y);
        if (!(onX || onY)) continue;
        if (onX && onY) continue; // Chunk 角点
        const Vec3 a = coord.at(kv.second[0]);
        const Vec3 b = coord.at(kv.second[1]);
        const Vec3 e1 = a - p;
        const Vec3 e2 = b - p;
        const double l1 = e1.length();
        const double l2 = e2.length();
        if (!(l1 > 1e-9) || !(l2 > 1e-9)) continue;
        const double cosA = e1.dot(e2) / (l1 * l2);
        const double crossN = e1.cross(e2).length() / (l1 * l2);
        if (crossN <= 1e-4 && cosA <= -0.9999) ++redundant;
    }
    return redundant;
}

int countBottomFaces(const ChunkMesh& m) {
    int n = 0;
    const std::size_t vCount = m.vertices.size();
    for (std::size_t k = 0; k + 2 < m.indices.size(); k += 3) {
        if (m.indices[k] >= vCount) continue;
        if (m.vertices[m.indices[k]].nz < -0.9f) ++n;
    }
    return n;
}

bool chunkHasDenseTriangle(const ChunkMesh& m, double threshold) {
    const std::size_t vCount = m.vertices.size();
    for (std::size_t k = 0; k + 2 < m.indices.size(); k += 3) {
        if (m.indices[k] >= vCount || m.indices[k + 1] >= vCount ||
            m.indices[k + 2] >= vCount)
            continue;
        const MeshVertex& a = m.vertices[m.indices[k]];
        const MeshVertex& b = m.vertices[m.indices[k + 1]];
        const MeshVertex& c = m.vertices[m.indices[k + 2]];
        auto len2 = [](const MeshVertex& p, const MeshVertex& q) {
            const double dx = static_cast<double>(p.px) - q.px;
            const double dy = static_cast<double>(p.py) - q.py;
            const double dz = static_cast<double>(p.pz) - q.pz;
            return dx * dx + dy * dy + dz * dz;
        };
        const double m2 = std::max({len2(a, b), len2(b, c), len2(c, a)});
        if (m2 > 1e-24 && m2 < threshold * threshold) return true;
    }
    return false;
}

struct NearEdgeStats {
    int pairs3 = 0;
    int pairs8 = 0;
    int maxDeg = 0;
    double minGapDeg = 180.0;
};

NearEdgeStats analyzeNearCoincidentEdges(const ChunkMesh& m) {
    NearEdgeStats st;
    std::map<QKey, int> idx;
    std::vector<Vec3> pos;
    auto keyOfV = [](const MeshVertex& v) {
        return QKey{std::llround(v.px * 1e4f), std::llround(v.py * 1e4f),
                    std::llround(v.pz * 1e4f)};
    };
    auto idOf = [&](const MeshVertex& v) {
        const QKey k = keyOfV(v);
        const auto it = idx.find(k);
        if (it != idx.end()) return it->second;
        const int id = static_cast<int>(pos.size());
        idx.emplace(k, id);
        pos.push_back(Vec3{v.px, v.py, v.pz});
        return id;
    };
    std::set<std::pair<int, int>> edges;
    for (std::size_t k = 0; k + 2 < m.indices.size(); k += 3) {
        int ids[3];
        for (int i = 0; i < 3; ++i) ids[i] = idOf(m.vertices[m.indices[k + i]]);
        for (int i = 0; i < 3; ++i) {
            int a = ids[i], b = ids[(i + 1) % 3];
            if (a == b) continue;
            if (b < a) std::swap(a, b);
            edges.insert({a, b});
        }
    }
    std::map<int, std::vector<int>> adj;
    for (const auto& e : edges) {
        adj[e.first].push_back(e.second);
        adj[e.second].push_back(e.first);
    }
    for (const auto& kv : adj) {
        const Vec3& p = pos[static_cast<std::size_t>(kv.first)];
        const int d = static_cast<int>(kv.second.size());
        st.maxDeg = std::max(st.maxDeg, d);
        std::vector<Vec3> dirs;
        for (int nb : kv.second) {
            const Vec3 e = pos[static_cast<std::size_t>(nb)] - p;
            if (e.length() > 0.3) dirs.push_back(e.normalized());
        }
        for (std::size_t i = 0; i < dirs.size(); ++i) {
            for (std::size_t j = i + 1; j < dirs.size(); ++j) {
                const double c = std::clamp(dirs[i].dot(dirs[j]), -1.0, 1.0);
                const double ang = std::acos(c) * 180.0 / 3.14159265358979323846;
                if (ang < st.minGapDeg) st.minGapDeg = ang;
                if (ang < 3.0) ++st.pairs3;
                if (ang < 8.0) ++st.pairs8;
            }
        }
    }
    return st;
}

bool chunkHasTriangle(const ChunkMesh& m, const Vec3& a, const Vec3& b,
                      const Vec3& c) {
    auto key = [](const Vec3& p) {
        return QKey{std::llround(p.x * 1e5), std::llround(p.y * 1e5),
                    std::llround(p.z * 1e5)};
    };
    std::array<QKey, 3> want{key(a), key(b), key(c)};
    std::sort(want.begin(), want.end());
    const std::size_t vCount = m.vertices.size();
    for (std::size_t k = 0; k + 2 < m.indices.size(); k += 3) {
        if (m.indices[k] >= vCount || m.indices[k + 1] >= vCount ||
            m.indices[k + 2] >= vCount)
            continue;
        std::array<QKey, 3> got;
        for (int i = 0; i < 3; ++i) {
            const MeshVertex& v = m.vertices[m.indices[k + i]];
            got[i] = QKey{std::llround(v.px * 1e5), std::llround(v.py * 1e5),
                          std::llround(v.pz * 1e5)};
        }
        std::sort(got.begin(), got.end());
        if (got == want) return true;
    }
    return false;
}

// 闭合外向经纬球面（共享顶点，两极单顶点三角扇）。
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
    for (int j = 0; j < lon; ++j)
        m.triangles.push_back({north, ring(0, j), ring(0, j + 1)});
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
    for (int j = 0; j < lon; ++j)
        m.triangles.push_back({south, ring(last, j + 1), ring(last, j)});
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
        CHECK(r.report.fallbackChunks == 0u);
        CHECK(r.report.retriedChunks == 0u);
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
        // 默认 layoutBounds（未设置/零体积）应回退为网格包围盒，而不是全部塞进 {0,0,0}。
        ChunkSimplifyParams pDef;
        pDef.chunkSize = 10.0;
        pDef.toleranceMm = 0.01;
        pDef.workerThreads = 1;
        const ChunkSimplifyResult rDef = simplifyChunksLocal(raw, pDef);
        CHECK(rDef.report.ok);
        CHECK(rDef.report.chunkCount == r.report.chunkCount);
        for (const auto& kv : rDef.chunks) {
            CHECK(kv.first.x >= 0 && kv.first.x <= 1);
            CHECK(kv.first.y >= 0 && kv.first.y <= 1);
            CHECK(kv.first.z >= 0 && kv.first.z <= 1);
        }
        CHECK(weldExportMesh(rDef.exportMesh, MeshSimplifyParams{}).ok);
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
        p.workerThreads = 0;
        const ChunkSimplifyResult r = simplifyChunksLocal(full, p);
        CHECK(r.report.ok);
        if (!r.report.ok)
            std::printf("chunkFlatCircle error: %s\n", r.report.error.c_str());
        CHECK(r.report.chunkCount > 1u);
        CHECK(r.report.outputTriangles < r.report.inputTriangles);
        CHECK(r.report.fallbackChunks == 0u);
        CHECK(r.report.retriedChunks == 0u);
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
    // ---- 7. 曲面块内简化：球面切块、边界固定、误差门限 ----
    {
        const TriMesh raw = makeSphereMesh(5.0, 32, 64);
        ChunkSimplifyParams p;
        p.chunkOrigin = Vec3{-5.0, -5.0, -5.0};
        p.chunkSize = 4.0;
        p.layoutBounds = Aabb{{-5.0, -5.0, -5.0}, {5.0, 5.0, 5.0}};
        p.toleranceMm = 0.05;
        p.workerThreads = 2;
        const ChunkSimplifyResult r = simplifyChunksLocal(raw, p);
        CHECK(r.report.ok);
        if (!r.report.ok)
            std::printf("chunkCurvedSphere error: %s\n", r.report.error.c_str());
        CHECK(r.report.chunkCount > 1u);
        CHECK(r.report.outputTriangles < r.report.inputTriangles);
        CHECK(r.report.fallbackChunks == 0u);
        CHECK(r.report.retriedChunks == 0u);
        const MeshWeldResult w = weldExportMesh(r.exportMesh, MeshSimplifyParams{});
        CHECK(w.ok);
        CHECK(w.openEdges == 0u);
        CHECK(w.nonManifoldEdges == 0u);
        CHECK(r.report.maxDeviationOutToInMm <= 0.05 + 1e-5);
        CHECK(r.report.maxDeviationInToOutMm <= 0.05 + 1e-5);
        CHECK(r.report.elapsedMs > 0.0);
        std::printf("chunkCurvedSphere: %zu -> %zu tris, chunks=%zu fallback=%zu retried=%zu dev=%.4g/%.4g ms=%.0f\n",
                    r.report.inputTriangles, r.report.outputTriangles,
                    r.report.chunkCount, r.report.fallbackChunks,
                    r.report.retriedChunks, r.report.maxDeviationOutToInMm,
                    r.report.maxDeviationInToOutMm, r.report.elapsedMs);
        if (r.report.fallbackChunks > 0)
            std::printf("chunkCurvedSphere warnings: %s\n", r.report.warning.c_str());
    }

    // ---- 8. Tri-Dexel 全模型切块简化（球头下孔真值模型） ----
    {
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
        const TriMesh full = reconstructTriDexelExportMesh(model);
        ChunkSimplifyParams p;
        p.chunkOrigin = Vec3{0.0, 0.0, 0.0};
        p.chunkSize = 10.0;
        p.layoutBounds = triDexelModelAabb(model);
        p.twoPointFiveAxis = false;
        p.dexelStepMm = 1.0;
        p.workerThreads = 0;
        const ChunkSimplifyResult r = simplifyChunksLocal(full, p);
        CHECK(r.report.ok);
        if (!r.report.ok)
            std::printf("chunkTriDexelBallHole error: %s\n", r.report.error.c_str());
        CHECK(r.report.outputTriangles < r.report.inputTriangles);
        CHECK(r.report.fallbackChunks == 0u);
        CHECK(r.report.retriedChunks == 0u);
        const MeshWeldResult w = weldExportMesh(r.exportMesh, MeshSimplifyParams{});
        CHECK(w.ok);
        CHECK(w.openEdges == 0u);
        CHECK(w.nonManifoldEdges == 0u);
        CHECK(r.report.maxDeviationOutToInMm <= 0.02 + 1e-5);
        CHECK(r.report.maxDeviationInToOutMm <= 0.02 + 1e-5);
        std::printf("chunkTriDexelBallHole: %zu -> %zu tris, chunks=%zu fallback=%zu retried=%zu dev=%.4g/%.4g ms=%.0f\n",
                    r.report.inputTriangles, r.report.outputTriangles,
                    r.report.chunkCount, r.report.fallbackChunks,
                    r.report.retriedChunks, r.report.maxDeviationOutToInMm,
                    r.report.maxDeviationInToOutMm, r.report.elapsedMs);
    }

    // ---- 9. 开放基础表面拒绝（真实 ZMap 球头下孔 + 开放立方体计数） ----
    {
        BallHoleDemo demo = buildBallHoleDemo(1.0, 12);
        ZMapSweepProcessor proc;
        std::uint64_t sid = 0;
        for (std::size_t i = 0; i + 1 < demo.op.poses.size(); ++i) {
            proc.process(demo.stock, demo.op.profile, demo.op.poses[i],
                         demo.op.poses[i + 1], ++sid);
        }
        const TriMesh full = reconstructZMapExportMesh(demo.stock);
        ChunkSimplifyParams p;
        p.twoPointFiveAxis = true;
        p.layoutBounds = demo.stock.bounds();
        p.chunkOrigin = Vec3{0.0, 0.0, 0.0};
        p.chunkSize = 10.0;
        const ChunkSimplifyResult r = simplifyChunksLocal(full, p);
        CHECK(!r.report.ok);
        CHECK(r.report.error.find("不闭合") != std::string::npos);
        CHECK(r.chunks.empty());
        CHECK(r.exportMesh.triangles.empty());
        std::printf("chunkOpenBaseZMapBallHole: %s\n", r.report.error.c_str());

        const ChunkSimplifyResult ro =
            simplifyChunksLocal(makeOpenCubeSoup(), ChunkSimplifyParams{});
        CHECK(!ro.report.ok);
        CHECK(ro.report.error.find("3 条开放边") != std::string::npos);
    }

    // ---- 10. 重试/回退契约：成功则双程偏差受控且合并水密 ----
    {
        const TriMesh raw = makeSphereMesh(2.0, 16, 32);
        ChunkSimplifyParams p;
        p.chunkOrigin = Vec3{-2.0, -2.0, -2.0};
        p.chunkSize = 2.0;
        p.layoutBounds = Aabb{{-2.0, -2.0, -2.0}, {2.0, 2.0, 2.0}};
        p.toleranceMm = 0.5;
        p.workerThreads = 1;
        const ChunkSimplifyResult r = simplifyChunksLocal(raw, p);
        CHECK(r.report.ok);
        CHECK(r.report.maxDeviationOutToInMm <= 0.5 + 1e-5);
        CHECK(r.report.maxDeviationInToOutMm <= 0.5 + 1e-5);
        const MeshWeldResult w = weldExportMesh(r.exportMesh, MeshSimplifyParams{});
        CHECK(w.ok);
        CHECK(w.openEdges == 0u);
        CHECK(w.nonManifoldEdges == 0u);
    }

    // ---- 10b. 单块失败回退：回退基础块、其余块照常简化、合并仍水密 ----
    {
        const TriMesh raw = makeGridBoxSoup(10, 20.0);
        ChunkSimplifyParams p;
        p.chunkOrigin = Vec3{0.0, 0.0, 0.0};
        p.chunkSize = 10.0;
        p.layoutBounds = Aabb{{0.0, 0.0, 0.0}, {20.0, 20.0, 20.0}};
        p.toleranceMm = 0.01;
        p.workerThreads = 1;
        const ChunkSimplifyResult ref = simplifyChunksLocal(raw, p);
        CHECK(ref.report.ok);
        CHECK(ref.report.chunkCount >= 2u);
        camx::sim::chunk_detail::testForceFallbackChunkOrdinal = 1;
        const ChunkSimplifyResult r = simplifyChunksLocal(raw, p);
        camx::sim::chunk_detail::testForceFallbackChunkOrdinal = -1;
        CHECK(r.report.ok);
        CHECK(r.report.fallbackChunks == 1u);
        CHECK(r.report.simplifiedChunks == r.report.chunkCount - 1u);
        CHECK(r.report.warning.find("回退") != std::string::npos);
        CHECK(r.report.warning.find("(0,0,1)") != std::string::npos);
        CHECK(r.report.outputTriangles > ref.report.outputTriangles);
        const MeshWeldResult w = weldExportMesh(r.exportMesh, MeshSimplifyParams{});
        CHECK(w.ok);
        CHECK(w.openEdges == 0u);
        CHECK(w.nonManifoldEdges == 0u);
    }

    // ---- 10c. 任务中途取消与最后一块完成后取消 ----
    {
        const TriMesh raw = makeGridBoxSoup(10, 20.0);
        ChunkSimplifyParams p;
        p.chunkOrigin = Vec3{0.0, 0.0, 0.0};
        p.chunkSize = 10.0;
        p.layoutBounds = Aabb{{0.0, 0.0, 0.0}, {20.0, 20.0, 20.0}};
        p.toleranceMm = 0.01;
        p.workerThreads = 1;
        const ChunkSimplifyResult ref = simplifyChunksLocal(raw, p);
        CHECK(ref.report.ok);
        const std::size_t lastIdx = ref.report.chunkCount - 1u;

        // 中途取消：第一块完成后取消，后续块/汇总必须中止且无结果。
        {
            std::atomic<bool> cancel{false};
            camx::sim::chunk_detail::testAfterChunkHook =
                [&](std::size_t idx) {
                    if (idx == 0u) cancel.store(true);
                };
            const ChunkSimplifyResult r =
                simplifyChunksLocal(raw, p, &cancel);
            camx::sim::chunk_detail::testAfterChunkHook = {};
            CHECK(r.report.cancelled);
            CHECK(!r.report.ok);
            CHECK(r.report.error == "已取消");
            CHECK(r.chunks.empty());
            CHECK(r.exportMesh.triangles.empty());
        }
        // 最后一块完成后取消：汇总前取消检查也必须生效。
        {
            std::atomic<bool> cancel{false};
            camx::sim::chunk_detail::testAfterChunkHook =
                [&](std::size_t idx) {
                    if (idx == lastIdx) cancel.store(true);
                };
            const ChunkSimplifyResult r =
                simplifyChunksLocal(raw, p, &cancel);
            camx::sim::chunk_detail::testAfterChunkHook = {};
            CHECK(r.report.cancelled);
            CHECK(!r.report.ok);
            CHECK(r.report.error == "已取消");
            CHECK(r.chunks.empty());
            CHECK(r.exportMesh.triangles.empty());
        }
    }
#endif

    // ---- 12. 显示局部密集判定：稀疏 2 三角形块原样保留 ----
    {
        std::map<ChunkCoord, ChunkMesh> chunks;
        chunks[ChunkCoord{0, 0, 0}] = makeSparseSquareChunk(10.0);
        const ChunkSimplifyResult r =
            simplifyDisplayChunksLocal(chunks, ChunkSimplifyParams{});
#ifdef CAMX_HAS_CGAL
        CHECK(r.report.ok);
        CHECK(r.report.unchangedChunks == 1u);
        CHECK(r.report.simplifiedChunks == 0u);
        CHECK(r.report.inputTriangles == 2u);
        CHECK(r.report.outputTriangles == 2u);
        CHECK(chunkHasTriangle(r.chunks.at(ChunkCoord{0, 0, 0}), {0, 0, 0}, {10, 0, 0},
                               {10, 10, 0}));
        CHECK(chunkHasTriangle(r.chunks.at(ChunkCoord{0, 0, 0}), {0, 0, 0}, {10, 10, 0},
                               {0, 10, 0}));
#else
        CHECK(!r.report.ok);
        CHECK(r.report.error == "CGAL 未启用（CAMX_WITH_CGAL=OFF）");
#endif
    }

#ifdef CAMX_HAS_CGAL
    // ---- 13. 同一 Chunk 内稀疏+密集局部判定：只简化密集区域，稀疏三角形保留 ----
    {
        ChunkMesh mixed = makeSparseSquareChunk(10.0);
        appendChunkMesh(mixed, makeDenseGridChunk(12.0, 0.0, 8, 1.0)); // 128 三角形
        std::map<ChunkCoord, ChunkMesh> chunks;
        chunks[ChunkCoord{0, 0, 0}] = mixed;
        ChunkSimplifyParams p;
        p.chunkSize = 10.0;
        p.toleranceMm = 0.01;
        p.workerThreads = 1;
        const ChunkSimplifyResult r = simplifyDisplayChunksLocal(chunks, p);
        CHECK(r.report.ok);
        if (!r.report.ok)
            std::printf("displayMixed error: %s\n", r.report.error.c_str());
        CHECK(r.report.unchangedChunks == 0u);
        CHECK(r.report.simplifiedChunks == 1u);
        CHECK(r.report.fallbackChunks == 0u);
        CHECK(r.report.inputTriangles == 130u);
        CHECK(r.report.outputTriangles == 4u);
        CHECK(r.report.maxDeviationOutToInMm <= 0.01 + 1e-5);
        CHECK(r.report.maxDeviationInToOutMm <= 0.01 + 1e-5);
        const ChunkMesh& out = r.chunks.at(ChunkCoord{0, 0, 0});
        CHECK(chunkHasTriangle(out, {0, 0, 0}, {10, 0, 0}, {10, 10, 0}));
        CHECK(chunkHasTriangle(out, {0, 0, 0}, {10, 10, 0}, {0, 10, 0}));
        std::printf("displayMixed: %zu -> %zu tris (sparse 2 preserved)\n",
                    r.report.inputTriangles, r.report.outputTriangles);

        // 阈值调到 0.1mm：没有密集三角形 → 整块原样保留。
        ChunkSimplifyParams pTiny = p;
        pTiny.denseEdgeThresholdMm = 0.1;
        const ChunkSimplifyResult rt = simplifyDisplayChunksLocal(chunks, pTiny);
        CHECK(rt.report.ok);
        CHECK(rt.report.unchangedChunks == 1u);
        CHECK(rt.report.simplifiedChunks == 0u);
        CHECK(rt.report.outputTriangles == 130u);
    }

    // ---- 14. 多 Chunk 混合：稀疏块保持不动，密集块简化，导出=合并结果 ----
    {
        std::map<ChunkCoord, ChunkMesh> chunks;
        chunks[ChunkCoord{0, 0, 0}] = makeSparseSquareChunk(10.0);
        chunks[ChunkCoord{1, 0, 0}] = makeDenseGridChunk(0.0, 0.0, 8, 1.0);
        ChunkSimplifyParams p;
        p.chunkSize = 10.0;
        p.toleranceMm = 0.01;
        p.workerThreads = 2;
        const ChunkSimplifyResult r = simplifyDisplayChunksLocal(chunks, p);
        CHECK(r.report.ok);
        CHECK(r.report.chunkCount == 2u);
        CHECK(r.report.unchangedChunks == 1u);
        CHECK(r.report.simplifiedChunks == 1u);
        CHECK(r.report.fallbackChunks == 0u);
        CHECK(r.chunks.size() == 2u);
        CHECK(r.chunks.at(ChunkCoord{0, 0, 0}).indices.size() == 6u);
        CHECK(r.chunks.at(ChunkCoord{1, 0, 0}).indices.size() / 3u < 128u);
        const TriMesh merged = mergeExportChunks(r.chunks);
        CHECK(merged.triangles.size() == r.exportMesh.triangles.size());
        CHECK(r.report.outputTriangles == merged.triangles.size());
        CHECK(r.report.outputTriangles < r.report.inputTriangles);
    }
#endif

#ifdef CAMX_HAS_CGAL
    // ---- 15. GUI 分块显示快照：稀疏毛坯直显块保留、密集切削块局部简化 ----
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
        ChunkSimplifyParams p;
        p.chunkSize = 10.0;
        p.dexelStepMm = 1.0;
        p.workerThreads = 0;
        const ChunkSimplifyResult r = simplifyDisplayChunksLocal(visible, p);
        CHECK(r.report.ok);
        if (!r.report.ok)
            std::printf("displayGuiFlatCircle error: %s\n", r.report.error.c_str());
        CHECK(r.report.chunkCount == visible.size());
        CHECK(r.chunks.size() == visible.size());
        CHECK(r.report.outputTriangles < r.report.inputTriangles);
        CHECK(r.report.simplifiedChunks > 0u);
        // 原始稀疏块（三角形数 <= 4 且所有边都大于阈值）必须原样保留。
        std::size_t sparseChecked = 0;
        for (const auto& kv : visible) {
            const std::size_t tris = kv.second.indices.size() / 3u;
            if (tris > 4u) continue;
            ++sparseChecked;
            const ChunkMesh& outMesh = r.chunks.at(kv.first);
            CHECK(outMesh.indices.size() == kv.second.indices.size());
            CHECK(outMesh.vertices.size() == kv.second.vertices.size());
            if (!outMesh.vertices.empty() && !kv.second.vertices.empty()) {
                CHECK_NEAR(outMesh.vertices[0].px, kv.second.vertices[0].px, 1e-6);
                CHECK_NEAR(outMesh.vertices[0].py, kv.second.vertices[0].py, 1e-6);
                CHECK_NEAR(outMesh.vertices[0].pz, kv.second.vertices[0].pz, 1e-6);
            }
        }
        CHECK(sparseChecked > 0u);
        CHECK(r.report.unchangedChunks >= sparseChecked);
        CHECK(r.report.fallbackChunks == 0u);
        CHECK(r.report.maxDeviationOutToInMm <= r.report.toleranceUsedMm + 1e-5);
        CHECK(r.report.maxDeviationInToOutMm <= r.report.toleranceUsedMm + 1e-5);
        // 简化后的顶面不应再保留 Chunk 直边上的共线冗余顶点（扇形边）；
        // 稀疏毛坯直显块（裁剪保留的原始块）不在检查范围内。
        std::size_t redundantBorder = 0;
        for (const auto& kv : r.chunks) {
            if (!chunkHasDenseTriangle(visible.at(kv.first), 2.5)) continue;
            const int cx = kv.first.x;
            const int cy = kv.first.y;
            const Aabb cb{{cx * 10.0, cy * 10.0, 0.0},
                          {(cx + 1) * 10.0, (cy + 1) * 10.0, 30.0}};
            redundantBorder +=
                countRedundantTopBorderVertices(kv.second, cb, stockAabb.max.z);
        }
        CHECK(redundantBorder == 0u);
        CHECK(r.report.outputTriangles < 1600u); // 固定边界时约 2534
        {
            NearEdgeStats agg;
            std::size_t wallTris = 0, flatTris = 0;
            for (const auto& kv : r.chunks) {
                if (!chunkHasDenseTriangle(visible.at(kv.first), 2.5)) continue;
                const NearEdgeStats st = analyzeNearCoincidentEdges(kv.second);
                agg.pairs3 += st.pairs3;
                agg.pairs8 += st.pairs8;
                agg.maxDeg = std::max(agg.maxDeg, st.maxDeg);
                agg.minGapDeg = std::min(agg.minGapDeg, st.minGapDeg);
                const ChunkMesh& cm = kv.second;
                for (std::size_t k = 0; k + 2 < cm.indices.size(); k += 3) {
                    const float nz = cm.vertices[cm.indices[k]].nz;
                    if (std::fabs(nz) > 0.9f) ++flatTris;
                    else ++wallTris;
                }
            }
            std::printf("flatCircle faces: flat=%zu wall=%zu\n", flatTris, wallTris);
            // 原先轮廓上的多余共线点使水平面保留 267 片。
            CHECK(flatTris < 260u);
            // Delaunay 翻转后不再有 <3° 的近重合同端点边对（翻转前 12 对/3°、67 对/8°，
            // 最小夹角 0.54°）；顶点集合与圆弧边界不变，输出三角形数不变。
            CHECK(agg.pairs3 == 0);
            CHECK(agg.pairs8 <= 30);
            CHECK(agg.minGapDeg >= 3.0);
            std::printf("nearCoincident flatCircle: pairs3=%d pairs8=%d maxDeg=%d minGap=%.2f\n",
                        agg.pairs3, agg.pairs8, agg.maxDeg, agg.minGapDeg);
        }
        const TriMesh merged = mergeExportChunks(r.chunks);
        CHECK(merged.triangles.size() == r.exportMesh.triangles.size());
        std::printf("displayGuiFlatCircle: %zu -> %zu tris, chunks=%zu simplified=%zu unchanged=%zu fallback=%zu ms=%.0f\n",
                    r.report.inputTriangles, r.report.outputTriangles,
                    r.report.chunkCount, r.report.simplifiedChunks,
                    r.report.unchangedChunks, r.report.fallbackChunks,
                    r.report.elapsedMs);
    }
#endif

#ifdef CAMX_HAS_CGAL
    // ---- 15b. Tri-Dexel 平底刀铣三角 0.5mm：显示分块密集简化 ----
    {
        TriangleRingDemo demo = buildTriangleRingDemo(0.5, 12);
        TriDexelModel model = makeSolidStock(demo.spec, 0.5);
        const Aabb stockAabb = triDexelModelAabb(model);
        ChunkManager chunks(ChunkManagerConfig{Vec3{0, 0, 0}, 10.0, 1},
                            GeometryTolerance{});
        std::map<ChunkCoord, ChunkMesh> visible = buildStockChunkMeshes(
            makeBoxStockMesh(stockAabb), Vec3{0, 0, 0}, 10.0);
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
        // 三角形右下角 (65,21.34) 附近的 3D Chunk（z=1 槽壁/槽底与 z=2 顶面）。
        const ChunkCoord cornerChunks[] = {ChunkCoord{6, 2, 1}, ChunkCoord{6, 2, 2},
                                           ChunkCoord{6, 2, 0}};
        std::size_t cornerInputTris[3] = {0, 0, 0};
        for (int k = 0; k < 3; ++k) {
            const ChunkSnapshot snap = chunks.createSnapshot(model, cornerChunks[k]);
            ChunkMesh cm = chunks.rebuild(snap);
            cornerInputTris[k] = cm.indices.size() / 3u;
            visible[cornerChunks[k]] = std::move(cm);
        }
        ChunkSimplifyParams p;
        p.chunkSize = 10.0;
        p.dexelStepMm = 0.5;
        p.layoutBounds = stockAabb;
        p.twoPointFiveAxis = false;
        p.workerThreads = 1;
        const ChunkSimplifyResult r = simplifyDisplayChunksLocal(visible, p);
        CHECK(r.report.ok);
        CHECK(r.report.fallbackChunks == 0u);
        CHECK(r.report.simplifiedChunks > 0u);
        CHECK(r.report.maxDeviationOutToInMm <= r.report.toleranceUsedMm + 1e-5);
        CHECK(r.report.maxDeviationInToOutMm <= r.report.toleranceUsedMm + 1e-5);
        // 右下角两个含密集切削面的块必须确实被简化（不能回退保留原密集网格）。
        for (int k = 0; k < 2; ++k) {
            CHECK(cornerInputTris[k] > 4u);
            const ChunkMesh& outMesh = r.chunks.at(cornerChunks[k]);
            CHECK(outMesh.indices.size() / 3u < cornerInputTris[k]);
        }
        std::printf("triDexelTriangle05: %zu -> %zu tris chunks=%zu simplified=%zu unchanged=%zu fallback=%zu retried=%zu dev=%.4g/%.4g ms=%.0f\n",
                    r.report.inputTriangles, r.report.outputTriangles,
                    r.report.chunkCount, r.report.simplifiedChunks,
                    r.report.unchangedChunks, r.report.fallbackChunks,
                    r.report.retriedChunks, r.report.maxDeviationOutToInMm,
                    r.report.maxDeviationInToOutMm, r.report.elapsedMs);
        if (!r.report.warning.empty())
            std::printf("triDexelTriangle05 warning: %s\n", r.report.warning.c_str());
    }

    // ---- 15c. Z-MAP 深槽台阶：切削后上平面与竖直壁显示简化 ----
    {
        ZMapModel zmodel = makeBoxZMapStock(40.0, 20.0, 20.0, 1.0);
        for (int v = 0; v < zmodel.ny; ++v) {
            for (int u = 0; u < zmodel.nx; ++u) {
                if (zmodel.xMin + static_cast<double>(u) * zmodel.dx >= 10.0 - 1e-9)
                    zmodel.mutableHeight(u, v) = 10.0;
            }
        }
        ChunkManager chunks(ChunkManagerConfig{Vec3{0, 0, 0}, 10.0, 1},
                            GeometryTolerance{});
        std::map<ChunkCoord, ChunkMesh> visible;
        for (int x = 0; x <= 3; ++x) {
            for (int y = 0; y <= 1; ++y) {
                const ChunkCoord c{x, y, 0};
                const ChunkSnapshot snap = chunks.createSnapshot(zmodel, c);
                visible[c] = chunks.rebuild(snap);
            }
        }
        ChunkSimplifyParams p;
        p.chunkSize = 10.0;
        p.dexelStepMm = 1.0;
        p.layoutBounds = zmodel.bounds();
        p.twoPointFiveAxis = true;
        p.workerThreads = 1;
        const ChunkSimplifyResult r = simplifyDisplayChunksLocal(visible, p);
        CHECK(r.report.ok);
        CHECK(r.report.fallbackChunks == 0u);
        CHECK(r.report.maxDeviationOutToInMm <= r.report.toleranceUsedMm + 1e-5);
        CHECK(r.report.maxDeviationInToOutMm <= r.report.toleranceUsedMm + 1e-5);
        // 深槽纯切削面块：顶面/底面/竖直侧壁都应大幅简化（旧实现因壁面条带
        // 最长边>阈值被当稀疏而保留，顶面边界也被钉死，输出 42 三角形）。
        {
            const ChunkMesh& cm = r.chunks.at(ChunkCoord{1, 0, 0});
            int top = 0, bottom = 0, wall = 0;
            for (std::size_t k = 0; k + 2 < cm.indices.size(); k += 3) {
                const MeshVertex& a = cm.vertices[cm.indices[k]];
                if (a.nz > 0.9f) ++top;
                else if (a.nz < -0.9f) ++bottom;
                else ++wall;
            }
            CHECK(top <= 4);
            CHECK(bottom <= 4);
            CHECK(wall <= 4);
        }
        // 含台阶上平面+竖直壁的块同样应简化到少量三角形（旧实现输出约 120）。
        CHECK(r.chunks.at(ChunkCoord{0, 0, 0}).indices.size() / 3u <= 24u);
        CHECK(r.report.outputTriangles <= 100u); // 旧实现约 572
        std::printf("zMapDeepStep: %zu -> %zu tris chunks=%zu simplified=%zu unchanged=%zu fallback=%zu ms=%.0f\n",
                    r.report.inputTriangles, r.report.outputTriangles,
                    r.report.chunkCount, r.report.simplifiedChunks,
                    r.report.unchangedChunks, r.report.fallbackChunks,
                    r.report.elapsedMs);
    }

    // ---- 15d. 非网格对齐大件：平顶面块简化诊断 ----
    {
        const Aabb box{{0.0, 0.0, 0.0}, {81.3, 81.3, 20.0}};
        ZMapModel zm = makeBoxZMapStock(box, 1.0);
        for (double& h : zm.height) h = 10.0;
        ChunkManager chunks(ChunkManagerConfig{box.min, 20.0, 1}, GeometryTolerance{});
        std::map<ChunkCoord, ChunkMesh> vis;
        std::map<ChunkCoord, std::size_t> inT;
        for (int x = 0; x <= 4; ++x) {
            for (int y = 0; y <= 4; ++y) {
                const ChunkCoord c{x, y, 0};
                const ChunkSnapshot snap = chunks.createSnapshot(zm, c);
                ChunkMesh cm = chunks.rebuild(snap);
                inT[c] = cm.indices.size() / 3u;
                vis[c] = std::move(cm);
            }
        }
        ChunkSimplifyParams p;
        p.chunkSize = 20.0;
        p.dexelStepMm = 1.0;
        p.layoutBounds = zm.bounds();
        p.twoPointFiveAxis = true;
        p.workerThreads = 1;
        const ChunkSimplifyResult r = simplifyDisplayChunksLocal(vis, p);
        CHECK(r.report.ok);
        CHECK(r.report.fallbackChunks == 0u);
        // 网格与 Chunk 边界不对齐时也必须逐块裁剪为正方形：内部纯平面块仅剩
        // 顶/底各 2 三角形（旧质心归属产生锯齿边界，234~304 三角形/块）。
        for (int x : {1, 2, 3}) {
            const ChunkCoord c{x, 2, 0};
            CHECK(inT.at(c) > 500u);
            CHECK(r.chunks.at(c).indices.size() / 3u <= 8u);
        }
        for (const auto& kv : r.chunks) CHECK(countBottomFaces(kv.second) == 2);
        CHECK(r.report.outputTriangles <= 300u); // 旧实现 2616
        std::printf("unalignedFlat: %zu -> %zu fallback=%zu ms=%.0f\n",
                    r.report.inputTriangles, r.report.outputTriangles,
                    r.report.fallbackChunks, r.report.elapsedMs);
    }

    // ---- 15e. 非网格对齐大件局部切削：底面/回退诊断 ----
    {
        const Aabb box{{0.0, 0.0, 0.0}, {81.3, 81.3, 20.0}};
        ZMapModel zm = makeBoxZMapStock(box, 1.0);
        for (int v = 0; v < zm.ny; ++v) {
            for (int u = 0; u < zm.nx; ++u) {
                const double x = zm.xMin + static_cast<double>(u) * zm.dx;
                const double y = zm.yMin + static_cast<double>(v) * zm.dy;
                if (x < 40.0 && y < 40.0) zm.mutableHeight(u, v) = 10.0;
            }
        }
        ChunkManager chunks(ChunkManagerConfig{box.min, 20.0, 1}, GeometryTolerance{});
        std::map<ChunkCoord, ChunkMesh> vis;
        for (int x = 0; x <= 4; ++x) {
            for (int y = 0; y <= 4; ++y) {
                const ChunkCoord c{x, y, 0};
                const ChunkSnapshot snap = chunks.createSnapshot(zm, c);
                vis[c] = chunks.rebuild(snap);
            }
        }
        ChunkSimplifyParams p;
        p.chunkSize = 20.0;
        p.dexelStepMm = 1.0;
        p.layoutBounds = zm.bounds();
        p.twoPointFiveAxis = true;
        p.workerThreads = 1;
        const ChunkSimplifyResult r = simplifyDisplayChunksLocal(vis, p);
        CHECK(r.report.ok);
        CHECK(r.report.fallbackChunks == 0u);
        CHECK(r.report.outputTriangles < r.report.inputTriangles);
        for (const auto& kv : r.chunks) CHECK(countBottomFaces(kv.second) == 2);
        std::printf("unalignedStep: %zu -> %zu fallback=%zu simp=%zu unchanged=%zu ms=%.0f\n",
                    r.report.inputTriangles, r.report.outputTriangles,
                    r.report.fallbackChunks, r.report.simplifiedChunks,
                    r.report.unchangedChunks, r.report.elapsedMs);
    }

    // ---- 15f. 三轴综合 Z-MAP：显示分块简化回退诊断 ----
    {
        ThreeAxisCombinedDemo demo = buildThreeAxisCombinedDemo(1.0);
        ZMapModel& model = demo.stock;
        const Aabb stockAabb = model.bounds();
        ChunkManager chunks(ChunkManagerConfig{Vec3{0, 0, 0}, 10.0, 1},
                            GeometryTolerance{});
        std::map<ChunkCoord, ChunkMesh> visible = buildStockTileMeshes(
            makeBoxStockMesh(stockAabb), stockAabb, 10.0);
        ZMapSweepProcessor proc;
        std::uint64_t sid = 0;
        bool applied = true;
        for (const DemoOperation* op :
             {&demo.circleOp, &demo.squareOp, &demo.triangleOp, &demo.flatLineOp,
              &demo.ballLineOp, &demo.ballHoleOp}) {
            for (std::size_t i = 0; i + 1 < op->poses.size(); ++i) {
                const ZMapSweepResult sr =
                    proc.process(model, op->profile, op->poses[i], op->poses[i + 1],
                                 ++sid, &chunks);
                if (sr.status != ZMapSweepStatus::Applied) applied = false;
            }
        }
        CHECK(applied);
        for (;;) {
            const auto reqs = chunks.consumeDirtyChunks();
            if (reqs.empty()) break;
            for (const ChunkRebuildRequest& req : reqs) {
                const ChunkSnapshot snap = chunks.createSnapshot(model, req.coord);
                visible[req.coord] = chunks.rebuild(snap);
            }
        }
        ChunkSimplifyParams p;
        p.chunkSize = 10.0;
        p.dexelStepMm = 1.0;
        p.layoutBounds = stockAabb;
        p.twoPointFiveAxis = true;
        p.workerThreads = 1;
        const ChunkSimplifyResult r = simplifyDisplayChunksLocal(visible, p);
        CHECK(r.report.ok);
        // 曲面/台阶复杂块通过收紧偏差过滤重试成功，不再整块回退保留密集网格。
        CHECK(r.report.fallbackChunks == 0u);
        CHECK(r.report.outputTriangles < r.report.inputTriangles);
        // 所有块底面恒为 2 个三角形，不受顶面切削/简化影响。
        for (const auto& kv : visible) {
            const ChunkMesh& cm = r.chunks.at(kv.first);
            CHECK(countBottomFaces(cm) == 2);
        }
        std::printf("combinedZMap: %zu -> %zu chunks=%zu simp=%zu unch=%zu retried=%zu fallback=%zu ms=%.0f\n",
                    r.report.inputTriangles, r.report.outputTriangles,
                    r.report.chunkCount, r.report.simplifiedChunks,
                    r.report.unchangedChunks, r.report.retriedChunks,
                    r.report.fallbackChunks, r.report.elapsedMs);
    }

    // ---- 15g. 单个内部直壁 Chunk 简化诊断 ----
    {
        const Aabb box{{0.0, 0.0, 0.0}, {60.0, 60.0, 20.0}};
        ZMapModel zm = makeBoxZMapStock(box, 1.0);
        for (int v = 0; v < zm.ny; ++v) {
            for (int u = 0; u < zm.nx; ++u) {
                const double x = zm.xMin + static_cast<double>(u) * zm.dx;
                if (x >= 25.0 - 1e-9) zm.mutableHeight(u, v) = 10.0;
            }
        }
        ChunkManager chunks(ChunkManagerConfig{Vec3{0, 0, 0}, 10.0, 1},
                            GeometryTolerance{});
        std::map<ChunkCoord, ChunkMesh> vis;
        const ChunkCoord c{2, 2, 0};
        const ChunkSnapshot snap = chunks.createSnapshot(zm, c);
        vis[c] = chunks.rebuild(snap);
        CHECK(!vis[c].empty());
        const std::size_t inT = vis[c].indices.size() / 3u;
        ChunkSimplifyParams p;
        p.chunkSize = 10.0;
        p.dexelStepMm = 1.0;
        p.layoutBounds = zm.bounds();
        p.twoPointFiveAxis = true;
        p.workerThreads = 1;
        const ChunkSimplifyResult r = simplifyDisplayChunksLocal(vis, p);
        CHECK(r.report.ok);
        const ChunkMesh& cm = r.chunks.at(c);
        int top = 0, bottom = 0, wallPos = 0, wallNeg = 0, other = 0;
        for (std::size_t k = 0; k + 2 < cm.indices.size(); k += 3) {
            const MeshVertex& a = cm.vertices[cm.indices[k]];
            if (a.nz > 0.9f) ++top;
            else if (a.nz < -0.9f) ++bottom;
            else if (a.nx > 0.9f) ++wallPos;
            else if (a.nx < -0.9f) ++wallNeg;
            else ++other;
        }
        CHECK(r.report.fallbackChunks == 0u);
        CHECK(top <= 4);
        CHECK(bottom <= 2);
        CHECK(wallPos <= 2);
        CHECK(wallNeg == 0);
        std::printf("singleWall: %zu -> %zu tris (top=%d bottom=%d +x=%d -x=%d other=%d) fallback=%zu\n",
                    inT, cm.indices.size() / 3u, top, bottom, wallPos, wallNeg,
                    other, r.report.fallbackChunks);
    }

    // ---- 15h. 斜向直壁 Chunk 简化诊断 ----
    {
        const Aabb box{{0.0, 0.0, 0.0}, {60.0, 60.0, 20.0}};
        ZMapModel zm = makeBoxZMapStock(box, 1.0);
        for (int v = 0; v < zm.ny; ++v) {
            for (int u = 0; u < zm.nx; ++u) {
                const double x = zm.xMin + static_cast<double>(u) * zm.dx;
                const double y = zm.yMin + static_cast<double>(v) * zm.dy;
                if (y > 0.5 * x + 1e-9) zm.mutableHeight(u, v) = 10.0;
            }
        }
        ChunkManager chunks(ChunkManagerConfig{Vec3{0, 0, 0}, 10.0, 1},
                            GeometryTolerance{});
        std::map<ChunkCoord, ChunkMesh> vis;
        const ChunkCoord c{2, 1, 0};
        const ChunkSnapshot snap = chunks.createSnapshot(zm, c);
        vis[c] = chunks.rebuild(snap);
        const std::size_t inT = vis[c].indices.size() / 3u;
        ChunkSimplifyParams p;
        p.chunkSize = 10.0;
        p.dexelStepMm = 1.0;
        p.layoutBounds = zm.bounds();
        p.twoPointFiveAxis = true;
        p.workerThreads = 1;
        const ChunkSimplifyResult r = simplifyDisplayChunksLocal(vis, p);
        CHECK(r.report.ok);
        const ChunkMesh& cm = r.chunks.at(c);
        int top = 0, bottom = 0, wallX = 0, wallY = 0, other = 0;
        for (std::size_t k = 0; k + 2 < cm.indices.size(); k += 3) {
            const MeshVertex& a = cm.vertices[cm.indices[k]];
            if (a.nz > 0.9f) ++top;
            else if (a.nz < -0.9f) ++bottom;
            else if (std::fabs(a.nx) > 0.9f) ++wallX;
            else if (std::fabs(a.ny) > 0.9f) ++wallY;
            else ++other;
        }
        // 斜向直壁在 Z-Map 里是阶梯棱线；全局直线判定后压平为单平面：
        // 顶面(z20)+切削平面(z10) 各 2 三角形，竖直壁 2 三角形，底面 2。
        CHECK(r.report.fallbackChunks == 0u);
        CHECK(top <= 4);
        CHECK(bottom == 2);
        CHECK(wallX + wallY + other <= 2);
        CHECK(cm.indices.size() / 3u <= 10u);
        CHECK(r.report.maxDeviationOutToInMm <= 0.5 + 1e-5);
        CHECK(r.report.maxDeviationInToOutMm <= 0.5 + 1e-5);
        std::printf("diagonalWall: %zu -> %zu tris (top=%d bottom=%d wallX=%d wallY=%d other=%d) fallback=%zu dev=%.3g/%.3g\n",
                    inT, cm.indices.size() / 3u, top, bottom, wallX, wallY,
                    other, r.report.fallbackChunks,
                    r.report.maxDeviationOutToInMm,
                    r.report.maxDeviationInToOutMm);
    }

    // ---- 16. 纯平面密集块：直边共线边界点可移除，最简为 2 三角形 ----
    {
        std::map<ChunkCoord, ChunkMesh> chunks;
        chunks[ChunkCoord{0, 0, 0}] = makeDenseGridChunk(0.0, 0.0, 10, 1.0);
        ChunkSimplifyParams p;
        p.chunkSize = 10.0;
        p.toleranceMm = 0.01;
        p.workerThreads = 1;
        const ChunkSimplifyResult r = simplifyDisplayChunksLocal(chunks, p);
        CHECK(r.report.ok);
        if (!r.report.ok)
            std::printf("displayDenseGridBoundary error: %s\n", r.report.error.c_str());
        CHECK(r.report.simplifiedChunks == 1u);
        CHECK(r.report.fallbackChunks == 0u);
        CHECK(r.report.inputTriangles == 200u);
        CHECK(r.report.outputTriangles == 2u);
        const ChunkMesh& out = r.chunks.at(ChunkCoord{0, 0, 0});
        CHECK(out.vertices.size() == 4u);
        CHECK(chunkHasVertex(out, {0, 0, 0}));
        CHECK(chunkHasVertex(out, {10, 0, 0}));
        CHECK(chunkHasVertex(out, {10, 10, 0}));
        CHECK(chunkHasVertex(out, {0, 10, 0}));
        std::printf("displayDenseGridBoundary: %zu -> %zu tris, verts=%zu\n",
                    r.report.inputTriangles, r.report.outputTriangles,
                    out.vertices.size());
    }

    // ---- 17. Tri-Dexel 铣圆，顶面恰在 z=20 分块面，槽底在 z=16 ----
    {
        constexpr double step = 0.5;
        FlatCircleDemo demo = buildFlatCircleDemo(step, 48);
        TriDexelModel model = makeSolidStock(demo.spec, step);
        const auto bounds = triDexelModelAabb(model);
        ChunkManager chunks(ChunkManagerConfig{bounds.min, 10.0, 1}, GeometryTolerance{});
        auto visible = buildStockChunkMeshes(makeBoxStockMesh(bounds), bounds.min, 10.0);
        BatchOperation op;
        op.profile = demo.op.profile;
        op.tool = revolveProfileWithTolerance(op.profile, 0.005);
        op.poses = demo.op.poses;
        BatchSweepOptions options;
        options.tryWholePath = false;
        options.continuous = true;
        options.useGpu = false;
        TaskPool pool(2, 16);
        BatchSweepProcessor batch(GeometryTolerance{}, options);
        CHECK(batch.apply(model, {op}, pool, nullptr).ok);
        // 圆心 (50,30)，外半径 18 mm。
        for (int x = 3; x <= 6; ++x)
            for (int y = 1; y <= 4; ++y)
                for (int z = 0; z <= 2; ++z) {
                    const ChunkCoord key{x, y, z};
                    visible[key] = chunks.rebuild(chunks.createSnapshot(model, key));
                }
        ChunkSimplifyParams p;
        p.dexelStepMm = step;
        p.layoutBounds = bounds;
        const auto r = simplifyDisplayChunksLocal(visible, p);
        CHECK(r.report.ok);
        CHECK(r.report.fallbackChunks == 0u);
        CHECK(r.report.maxDeviationOutToInMm <= 0.01 + 1e-5);
        CHECK(r.report.maxDeviationInToOutMm <= 0.01 + 1e-5);
        const auto welded = weldExportMesh(r.exportMesh, MeshSimplifyParams{});
        CHECK(welded.ok);
        CHECK(welded.openEdges == 0u);
        CHECK(welded.nonManifoldEdges == 0u);
        std::size_t top = 0, floor = 0;
        for (const auto& t : r.exportMesh.triangles) {
            const double z = r.exportMesh.vertices[t[0]].z;
            if (r.exportMesh.vertices[t[1]].z != z || r.exportMesh.vertices[t[2]].z != z)
                continue;
            if (z == bounds.max.z) ++top;
            if (z == demo.layer2Z) ++floor;
        }
        // 逐块独立简化保留顶面 425 片、槽底 272 片；两处都应减少。
        CHECK(top > 0u && top < 380u);
        CHECK(floor > 0u && floor < 240u);
        std::printf("triDexelCircle: top=%zu floor=%zu total=%zu dev=%.6g/%.6g\n",
                    top, floor, r.report.outputTriangles,
                    r.report.maxDeviationOutToInMm, r.report.maxDeviationInToOutMm);
    }
    // ---- 18. 小步长圆台：上盖跨 Z 分块，按弦差合并并保持封闭 ----
    {
        std::map<ChunkCoord, ChunkMesh> chunks;
        auto& body = chunks[{0, 0, 0}];
        auto& cap = chunks[{0, 0, 1}];
        auto point = [](int i, double z) {
            const double angle = 6.283185307179586 * (i % 128) / 128;
            return Vec3{5 + 3 * std::cos(angle), 5 + 3 * std::sin(angle), z};
        };
        for (int i = 0; i < 128; ++i) {
            const auto a = point(i, 8), b = point(i + 1, 8);
            const auto c = point(i + 1, 10), d = point(i, 10);
            addFlatChunkTri(body, a, b, c);
            addFlatChunkTri(body, a, c, d);
            addFlatChunkTri(body, {5, 5, 8}, b, a);
            addFlatChunkTri(cap, {5, 5, 10}, d, c);
        }
        ChunkSimplifyParams p;
        p.dexelStepMm = 0.05;
        const auto r = simplifyDisplayChunksLocal(chunks, p);
        CHECK(r.report.ok && r.report.fallbackChunks == 0);
        CHECK(r.report.outputTriangles < 220);
        CHECK(r.report.maxDeviationInToOutMm <= 0.01001);
        CHECK(r.report.maxDeviationOutToInMm <= 0.01001);
        CHECK(weldExportMesh(r.exportMesh, MeshSimplifyParams{}).ok);
        p.toleranceMm = 0.001;
        const auto strict = simplifyDisplayChunksLocal(chunks, p);
        CHECK(strict.report.ok && strict.report.fallbackChunks == 0);
        CHECK(strict.report.outputTriangles > r.report.outputTriangles);
        CHECK(strict.report.maxDeviationInToOutMm <= 0.00101);
        CHECK(strict.report.maxDeviationOutToInMm <= 0.00101);
    }
    // ---- 19. 五轴 S 件：缓斜壁不能被拆成竖壁和窄台阶 ----
    {
        constexpr double h = 1.0;
        auto model = makeSolidStock({200, 80, 40}, h);
        const auto bounds = triDexelModelAabb(model);
        SurfaceReconstructionConfig surface;
        surface.extraction = SurfaceExtractionMode::SmoothBoundaryLoop;
        ChunkManager chunks(ChunkManagerConfig{bounds.min, 10.0, 1}, {}, surface);
        auto visible = buildStockChunkMeshes(makeBoxStockMesh(bounds), bounds.min, 10.0);
        BatchOperation op;
        op.profile = makeBallEndProfile(6, 20);
        op.tool = revolveProfileWithTolerance(op.profile, 0.005);
        for (int i = 0; i <= 60; ++i) {
            const double t = i / 60.0;
            const double angle = 6.283185307179586 * t;
            const double a = -0.35 * std::cos(angle), b = 0.35 * std::sin(angle);
            op.poses.push_back(makeToolPose({20 + 160 * t, 40 + 18 * std::sin(angle), 35},
                {std::sin(b) * std::cos(a), -std::sin(a), std::cos(a) * std::cos(b)}));
        }
        BatchSweepOptions opts;
        opts.tryWholePath = false;
        opts.continuous = true;
        opts.useGpu = false;
        opts.interpolation = adaptiveInterpolationForTool(3, h * 0.1, 1.5, 0.05);
        TaskPool pool(4, 16);
        BatchSweepProcessor batch({}, opts);
        CHECK(batch.apply(model, {op}, pool, &chunks).ok);
        for (const auto& req : chunks.consumeDirtyChunks())
            visible[req.coord] = chunks.rebuild(chunks.createSnapshot(model, req.coord));
        ChunkSimplifyParams p;
        p.dexelStepMm = h;
        p.layoutBounds = bounds;
        const auto result = simplifyDisplayChunksLocal(visible, p);
        CHECK(result.report.ok);
        CHECK(result.report.outputTriangles < result.report.inputTriangles);
        CHECK(result.report.maxDeviationOutToInMm <= 0.0202);
        CHECK(result.report.maxDeviationInToOutMm <= 0.0202);
        const auto welded = weldExportMesh(result.exportMesh, MeshSimplifyParams{});
        CHECK(welded.ok);
        CHECK(welded.openEdges == 0);
        CHECK(welded.nonManifoldEdges == 0);
    }
#endif

    // ---- 11. 任务入口取消（两构建） ----
    {
        std::atomic<bool> cancel{true};
        const ChunkSimplifyResult r = simplifyChunksLocal(
            makeGridBoxSoup(4, 20.0), ChunkSimplifyParams{}, &cancel);
        CHECK(r.report.cancelled);
        CHECK(!r.report.ok);
        CHECK(r.report.error == "已取消");
        CHECK(r.chunks.empty());
        CHECK(r.exportMesh.triangles.empty());
    }

    return camx::test::reportAndExit();
}
