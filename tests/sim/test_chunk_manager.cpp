// Phase 5 单元测试:Chunk Mesh Cache 与局部更新(技术方案 §10 / §11 / §13 / §15)。
//
// 覆盖 Phase 5 交付物:
//   1) Chunk Manager(标记/消费/发布/版本/状态机)
//   2) Dirty Tracker(重复标记合并为最大版本)
//   3) Dexel Ray → Chunk 映射(§10.5 一条射线沿深度穿过多个 chunk)
//   4) Halo Snapshot(子网格尺寸 + 全局 uMin 连续性)
//   5) 异步网格构建(重建为纯函数,版本校验在 publish 侧;这里用同步驱动验证语义)
//   6) CPU/GPU 双缓冲(front/back 交换;重建期间旧 front 保持)
//   8) 相机变化不触发重建(§11.4:ChunkManager 无相机输入)
//
// 基准形状的 Tri-Dexel 由解析区间直接构造(与 Phase 4 测试一致),便于对照闭式真值。

#include "Sim/Chunk/chunk.h"
#include "Sim/Chunk/chunk_coord.h"
#include "Sim/Chunk/chunk_manager.h"
#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Chunk/chunk_snapshot.h"
#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/changed_dexel_ray.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Dexel/tri_dexel_boolean.h"
#include "Sim/Surface/unified_boundary_surface.h"
#include "test_runner.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <set>
#include <vector>

namespace {

using camx::sim::Aabb;
using camx::sim::ChangedDexelRay;
using camx::sim::ChunkCoord;
using camx::sim::ChunkMesh;
using camx::sim::ChunkManager;
using camx::sim::ChunkManagerConfig;
using camx::sim::ChunkState;
using camx::sim::DexelAxis;
using camx::sim::DexelGrid;
using camx::sim::DexelInterval;
using camx::sim::DexelIntervals;
using camx::sim::GeometryTolerance;
using camx::sim::MeshVertex;
using camx::sim::PublishResult;
using camx::sim::TriDexelModel;
using camx::sim::Vec3;

std::vector<double> linspace(double lo, double hi, int n) {
    std::vector<double> s(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i)
        s[static_cast<std::size_t>(i)] = lo + (hi - lo) * static_cast<double>(i) / (n - 1.0);
    return s;
}

DexelGrid buildGrid(const std::vector<double>& su, const std::vector<double>& sv,
                    const std::function<DexelIntervals(double, double)>& f) {
    DexelGrid g;
    g.configure(static_cast<int>(su.size()), static_cast<int>(sv.size()), su.front(), sv.front(),
                su.size() > 1 ? su[1] - su[0] : 0.0, sv.size() > 1 ? sv[1] - sv[0] : 0.0);
    for (int j = 0; j < static_cast<int>(sv.size()); ++j)
        for (int i = 0; i < static_cast<int>(su.size()); ++i)
            g.mutableRay(i, j) = f(su[static_cast<std::size_t>(i)], sv[static_cast<std::size_t>(j)]);
    return g;
}

TriDexelModel makeModel(const std::vector<double>& sx, const std::vector<double>& sy,
                        const std::vector<double>& sz,
                        const std::function<DexelIntervals(double, double)>& zI,
                        const std::function<DexelIntervals(double, double)>& xI,
                        const std::function<DexelIntervals(double, double)>& yI) {
    TriDexelModel m;
    m.zGrid = buildGrid(sx, sy, zI);
    m.xGrid = buildGrid(sy, sz, xI);
    m.yGrid = buildGrid(sx, sz, yI);
    return m;
}

// 轴对齐立方体 [lo,hi]³。
TriDexelModel makeCube(double lo, double hi, int n) {
    const std::vector<double> s = linspace(lo, hi, n);
    const auto all = [lo, hi](double, double) { return DexelIntervals{{lo, hi}}; };
    return makeModel(s, s, s, all, all, all);
}

bool hasVertex(const ChunkMesh& m, const Vec3& p, double eps) {
    for (const auto& v : m.vertices) {
        if (std::fabs(static_cast<double>(v.px) - p.x) <= eps &&
            std::fabs(static_cast<double>(v.py) - p.y) <= eps &&
            std::fabs(static_cast<double>(v.pz) - p.z) <= eps)
            return true;
    }
    return false;
}

// ChunkMesh 使用索引网格(顶点已按 (位置, 法线) 去重,不再假设 3 顶点/三角形)。
bool allCentroidsIn(const ChunkMesh& m, const Aabb& b) {
    for (std::size_t t = 0; t + 2 < m.indices.size(); t += 3) {
        const MeshVertex& a = m.vertices[m.indices[t]];
        const MeshVertex& c = m.vertices[m.indices[t + 1]];
        const MeshVertex& d = m.vertices[m.indices[t + 2]];
        const double cx = (static_cast<double>(a.px) + static_cast<double>(c.px) +
                           static_cast<double>(d.px)) / 3.0;
        const double cy = (static_cast<double>(a.py) + static_cast<double>(c.py) +
                           static_cast<double>(d.py)) / 3.0;
        const double cz = (static_cast<double>(a.pz) + static_cast<double>(c.pz) +
                           static_cast<double>(d.pz)) / 3.0;
        if (!(cx >= b.min.x && cx < b.max.x && cy >= b.min.y && cy < b.max.y &&
              cz >= b.min.z && cz < b.max.z))
            return false;
    }
    return true;
}

} // namespace

int main() {
    using namespace camx::sim;

    const GeometryTolerance tol;
    // 局部材料变化后，复用远端单元，重建结果（含顶点顺序）必须等于完整重建。
    {
        ChunkManager chunks({{0, 0, 0}, 16.0, 1});
        auto model = makeCube(0, 16, 17);
        BoundaryCellCache cache;
        const auto before = chunks.rebuild(chunks.createSnapshot(model, {}), &cache);
        CHECK(!before.empty());
        for (int step = 0; step < 3; ++step) {
            const int x = 5 + step;
            for (int y = 5; y <= 8; ++y)
                model.zGrid.mutableRay(x, y) = {{0, 12.5}};
            for (int z = 13; z <= 16; ++z) {
                for (int y = 5; y <= 8; ++y)
                    model.xGrid.mutableRay(y, z) = {{0, 4.5}, {x + 0.5, 16}};
                model.yGrid.mutableRay(x, z) = {{0, 4.5}, {8.5, 16}};
            }
            ++model.version;
            const auto snap = chunks.createSnapshot(model, {});
            const auto full = chunks.rebuild(snap);
            const auto inc = chunks.rebuild(snap, &cache);
            CHECK(cache.reused > 0);
            CHECK(cache.reused < cache.cells.size());
            CHECK(inc.indices == full.indices);
            CHECK(inc.vertices.size() == full.vertices.size());
            for (std::size_t j = 0; j < std::min(inc.vertices.size(), full.vertices.size()); ++j) {
                const auto& a = inc.vertices[j];
                const auto& b = full.vertices[j];
                CHECK(a.px == b.px && a.py == b.py && a.pz == b.pz);
                CHECK(a.nx == b.nx && a.ny == b.ny && a.nz == b.nz);
            }
        }
    }
    const ChunkManagerConfig cfg{Vec3{0.0, 0.0, 0.0}, /*chunkSize*/ 2.0, /*haloCells*/ 1};

    // ================= 1) ChunkCoord / 哈希 / 序 =================
    {
        const ChunkCoord a{1, 2, 3}, b{1, 2, 3}, c{1, 2, 4};
        CHECK(a == b);
        CHECK(a != c);
        CHECK(a < c);
        ChunkCoordHash h;
        CHECK(h(a) == h(b));
    }

    // ================= 3) 世界→chunk 与 AABB→chunk 范围(纯映射) =================
    {
        const Vec3 o{0, 0, 0};
        const ChunkCoord c1 = worldToChunk(Vec3{0.5, 0.5, 0.5}, o, 1.0);
        CHECK(c1.x == 0 && c1.y == 0 && c1.z == 0);
        const ChunkCoord c2 = worldToChunk(Vec3{1.0, 1.5, 2.0}, o, 1.0);
        CHECK(c2.x == 1 && c2.y == 1 && c2.z == 2);
        const ChunkCoord c3 = worldToChunk(Vec3{-0.5, -0.5, -0.5}, o, 1.0);
        CHECK(c3.x == -1 && c3.y == -1 && c3.z == -1);

        const Aabb bb{{0.25, 0.25, 0.25}, {1.75, 1.75, 1.75}};
        const ChunkCoordRange r = aabbToChunkRange(bb, o, 1.0);
        CHECK(r.min.x == 0 && r.min.y == 0 && r.min.z == 0);
        CHECK(r.max.x == 1 && r.max.y == 1 && r.max.z == 1);
    }

    // 基准:立方体 [0,4]³,n=9(采样中心 0,0.5,...,4,单元格 0.5,8 单元格)。
    const TriDexelModel cube = makeCube(0.0, 4.0, 9);

    // 靠近块界的切削即使没有穿过界面，也会影响另一侧的共享单元。
    {
        ChunkManager mgr(ChunkManagerConfig{{0, 0, 0}, 2.0, 1, true});
        ChangedDexelRay ray{DexelAxis::Z, 5u, 2u};
        ray.changedBounds = Aabb{{2.5, 1, 0.9}, {2.5, 1, 1.1}};
        mgr.markDirty(cube, {ray}, 6u);
        const auto reqs = mgr.consumeDirtyChunks();
        CHECK(reqs.size() == 2);
        std::set<int> xs;
        for (const auto& req : reqs) xs.insert(req.coord.x);
        CHECK(xs.count(0) && xs.count(1));
    }

    // ================= 3) 变化射线 → world AABB(非空区间) =================
    {
        const ChangedDexelRay ray{DexelAxis::Z, 2u, 2u}; // (x,y)=(1.0,1.0)
        const Aabb aff = changedRayWorldAabb(ray, cube.zGrid);
        CHECK_NEAR(aff.min.x, 0.5, 1e-12);
        CHECK_NEAR(aff.max.x, 1.5, 1e-12);
        CHECK_NEAR(aff.min.y, 0.5, 1e-12);
        CHECK_NEAR(aff.max.y, 1.5, 1e-12);
        CHECK_NEAR(aff.min.z, 0.0, 1e-12);
        CHECK_NEAR(aff.max.z, 4.0, 1e-12);
    }

    // ================= 3) Dexel Ray → Chunk 映射:一条射线沿深度穿过多个 chunk =================
    {
        ChunkManager mgr(cfg);
        const ChangedDexelRay ray{DexelAxis::Z, 2u, 2u};
        mgr.markDirty(cube, {ray}, 5u);

        const auto reqs = mgr.consumeDirtyChunks();
        CHECK(reqs.size() == 3); // x∈{0}, y∈{0}, z∈{0,1,2}(射线沿 Z 穿过 3 个 chunk)

        std::set<ChunkCoord> coords;
        for (const auto& r : reqs) coords.insert(r.coord);
        CHECK(coords.count(ChunkCoord{0, 0, 0}) == 1);
        CHECK(coords.count(ChunkCoord{0, 0, 1}) == 1);
        CHECK(coords.count(ChunkCoord{0, 0, 2}) == 1);
        CHECK(reqs[0].requestedVersion == 5u);
    }

    // ================= 3/6) 候选 AABB 粗标记(§10.4) =================
    {
        ChunkManager mgr(cfg);
        mgr.markDirtyRegion(Aabb{{0.5, 0.5, 0.5}, {2.5, 2.5, 2.5}}, 1u);
        const auto reqs = mgr.consumeDirtyChunks();
        CHECK(reqs.size() == 8); // x,y,z ∈ {0,1} → 2³
    }

    // ================= 2/6/7/8/9) 版本语义 + 双缓冲 + 失败保留旧 front =================
    {
        ChunkManager mgr({Vec3{0, 0, 0}, 1.0, 1});

        // 重复 dirty 合并为最大版本。
        mgr.markDirtyRegion(Aabb{{0.1, 0.1, 0.1}, {0.4, 0.4, 0.4}}, 3u);
        mgr.markDirtyRegion(Aabb{{0.1, 0.1, 0.1}, {0.4, 0.4, 0.4}}, 7u);
        auto reqs = mgr.consumeDirtyChunks();
        CHECK(reqs.size() == 1);
        CHECK(reqs[0].coord.x == 0 && reqs[0].coord.y == 0 && reqs[0].coord.z == 0);
        CHECK(reqs[0].requestedVersion == 7u);
        CHECK(mgr.state(ChunkCoord{0, 0, 0}) == ChunkState::Building);

        // 旧 front 在重建期间保持不变:首次发布 v7 网格。
        ChunkMesh m7;
        m7.sourceTriDexelVersion = 7u;
        m7.vertices = {{0, 0, 0, 0, 0, 1}, {1, 0, 0, 0, 0, 1}, {0, 1, 0, 0, 0, 1}};
        m7.indices = {0, 1, 2};
        CHECK(mgr.publish(ChunkCoord{0, 0, 0}, m7, 7u) == PublishResult::Accepted);
        CHECK(mgr.state(ChunkCoord{0, 0, 0}) == ChunkState::ReadyToUpload);

        // 版本过期结果丢弃并重排(§13.2)。
        mgr.markDirtyRegion(Aabb{{0.1, 0.1, 0.1}, {0.4, 0.4, 0.4}}, 8u);
        reqs = mgr.consumeDirtyChunks();
        CHECK(reqs.size() == 1);
        CHECK(reqs[0].requestedVersion == 8u);
        // 重建期间旧 front(v7)仍可显示(§11.3)。
        const Chunk* ch = mgr.find(ChunkCoord{0, 0, 0});
        CHECK(ch != nullptr && ch->frontCpuMesh.vertices.size() == 3);

        // 用旧版本 v7 发布 → 过期,丢弃,退回 Dirty。
        CHECK(mgr.publish(ChunkCoord{0, 0, 0}, m7, 7u) == PublishResult::Stale);
        CHECK(mgr.state(ChunkCoord{0, 0, 0}) == ChunkState::Dirty);

        // 重新消费后,用正确版本 v8 发布 → 接受,front 换成 v8。
        reqs = mgr.consumeDirtyChunks();
        CHECK(reqs.size() == 1);
        ChunkMesh m8;
        m8.sourceTriDexelVersion = 8u;
        m8.vertices = {{2, 0, 0, 0, 0, 1}, {3, 0, 0, 0, 0, 1}, {2, 1, 0, 0, 0, 1}};
        m8.indices = {0, 1, 2};
        CHECK(mgr.publish(ChunkCoord{0, 0, 0}, m8, 8u) == PublishResult::Accepted);
        ch = mgr.find(ChunkCoord{0, 0, 0});
        CHECK(ch != nullptr && ch->frontCpuMesh.sourceTriDexelVersion == 8u);

        // 上传完成回填 → Clean(§15.3:uploadedVersion == requestedVersion 才 Clean)。
        mgr.markUploaded(ChunkCoord{0, 0, 0}, 8u);
        CHECK(mgr.state(ChunkCoord{0, 0, 0}) == ChunkState::Clean);
        CHECK(mgr.dirtyCount() == 0);
    }

    // ================= 9) 失败保留旧 front =================
    {
        ChunkManager mgr({Vec3{0, 0, 0}, 1.0, 1});
        mgr.markDirtyRegion(Aabb{{0.1, 0.1, 0.1}, {0.4, 0.4, 0.4}}, 1u);
        mgr.consumeDirtyChunks();
        ChunkMesh m;
        m.vertices = {{0, 0, 0, 0, 0, 1}, {1, 0, 0, 0, 0, 1}, {0, 1, 0, 0, 0, 1}};
        m.indices = {0, 1, 2};
        CHECK(mgr.publish(ChunkCoord{0, 0, 0}, m, 1u) == PublishResult::Accepted);
        CHECK(mgr.state(ChunkCoord{0, 0, 0}) == ChunkState::ReadyToUpload);
        mgr.markUploaded(ChunkCoord{0, 0, 0}, 1u);
        CHECK(mgr.state(ChunkCoord{0, 0, 0}) == ChunkState::Clean);

        // 再次变化 → 重建失败,保留旧 front。
        mgr.markDirtyRegion(Aabb{{0.1, 0.1, 0.1}, {0.4, 0.4, 0.4}}, 2u);
        mgr.consumeDirtyChunks();
        mgr.markFailed(ChunkCoord{0, 0, 0});
        CHECK(mgr.state(ChunkCoord{0, 0, 0}) == ChunkState::Failed);
        const Chunk* ch = mgr.find(ChunkCoord{0, 0, 0});
        CHECK(ch != nullptr && ch->frontCpuMesh.vertices.size() == 3); // 旧 front 未动

        // Failed 可被重新消费重试。
        const auto reqs = mgr.consumeDirtyChunks();
        CHECK(reqs.size() == 1);
        CHECK(reqs[0].coord.x == 0 && reqs[0].coord.y == 0 && reqs[0].coord.z == 0);
    }

    // ================= 4) Halo 快照:子网格尺寸 + 全局 uMin 连续 =================
    {
        TriDexelModel m = cube;
        m.version = 5u;
        ChunkManager mgr(cfg);
        const ChunkSnapshot snap = mgr.createSnapshot(m, ChunkCoord{0, 0, 0});
        CHECK(snap.sourceVersion == 5u);
        CHECK(snap.coord.x == 0 && snap.coord.y == 0 && snap.coord.z == 0);
        CHECK_NEAR(snap.chunkWorldBounds.min.x, 0.0, 1e-12);
        CHECK_NEAR(snap.chunkWorldBounds.max.x, 2.0, 1e-12);

        // Z 向子网格:chunk [0,2) 对应 4 单元格,halo=1 外扩 → 6 个采样(索引 0..5 半开)。
        const ChunkSnapshot::AxisRange& zr = snap.ranges[static_cast<int>(DexelAxis::Z)];
        CHECK(zr.uBegin == 0);
        CHECK(zr.vBegin == 0);
        CHECK(zr.uCount == 6);
        CHECK(zr.vCount == 6);
        // 子网格保留全局 uMin(不是局部重累加),保证边界无裂缝(§10.6)。
        CHECK_NEAR(snap.model.zGrid.uMin, 0.0, 1e-12);
        CHECK_NEAR(snap.model.zGrid.du, 0.5, 1e-12);
    }

    // ================= 5/6) 重建 + 裁剪:质心都在 chunk AABB 内 =================
    {
        TriDexelModel m = cube;
        ChunkManager mgr(cfg);
        const ChunkSnapshot snap = mgr.createSnapshot(m, ChunkCoord{0, 0, 0});
        const ChunkMesh mesh = mgr.rebuild(snap);
        CHECK(!mesh.empty());
        CHECK(mesh.sourceTriDexelVersion == 0u); // cube.version 未设置
        CHECK(allCentroidsIn(mesh, snap.chunkWorldBounds));
        // 顶点按 (位置, 法线) 去重:平面区域共享顶点,顶点数小于 3×三角形数。
        CHECK(mesh.vertices.size() < mesh.indices.size());
        for (std::uint32_t idx : mesh.indices) CHECK(idx < mesh.vertices.size());
    }

    // ================= 6) 边界无裂缝:相邻 chunk 共享边界顶点坐标一致 =================
    {
        TriDexelModel m = cube;
        ChunkManager mgr(cfg);
        // 顶面 z=4 由 Z 向投影重建;半开裁剪 [min,max) 把 z=4 质心归入 z=2 层 chunk。
        // 顶面在 x=2 处跨左右两 chunk (0,0,2)/(1,0,2),共享顶点 (2,1,4) 坐标应一致。
        const ChunkMesh left = mgr.rebuild(mgr.createSnapshot(m, ChunkCoord{0, 0, 2}));
        const ChunkMesh right = mgr.rebuild(mgr.createSnapshot(m, ChunkCoord{1, 0, 2}));
        CHECK(hasVertex(left, Vec3{2.0, 1.0, 4.0}, 1e-4));
        CHECK(hasVertex(right, Vec3{2.0, 1.0, 4.0}, 1e-4));
    }

    // ================= 7/10) 空区间射线保守回退 + 全量重建 =================
    {
        // 空区间射线(被完全切穿)深度范围保守取全材料深度。
        DexelGrid g = cube.zGrid;
        g.mutableRay(4, 4) = DexelIntervals{}; // (x=2,y=2) 射线切穿
        const ChangedDexelRay er{DexelAxis::Z, 4u, 4u};
        const Aabb ea = changedRayWorldAabb(er, g);
        CHECK_NEAR(ea.min.z, 0.0, 1e-12);
        CHECK_NEAR(ea.max.z, 4.0, 1e-12);
    }

    // ================= 10) 全量重建:所有 chunk Clean,材料 chunk 非空 =================
    {
        TriDexelModel m = cube;
        ChunkManager mgr(cfg);
        mgr.rebuildAll(m);
        CHECK(mgr.dirtyCount() == 0);       // 全部 Clean
        CHECK(mgr.chunkCount() >= 8);       // 覆盖 bounding chunk 范围
        const Chunk* c = mgr.find(ChunkCoord{0, 0, 0});
        CHECK(c != nullptr && !c->frontCpuMesh.empty());
        CHECK(c->state == ChunkState::Clean);
    }

    // ================= 8) 相机变化不触发重建(§11.4) =================
    {
        TriDexelModel m = cube;
        ChunkManager mgr(cfg);
        mgr.rebuildAll(m);
        const std::size_t before = mgr.chunkCount();
        CHECK(mgr.dirtyCount() == 0);

        // ChunkManager 无任何相机输入:相机旋转/缩放/平移只更新 view matrix,不触碰 Chunk
        // 状态(§11.4「不触发 Boundary Extraction 或 Mesh Reconstruction」)。模拟一帧:
        // 无新增 dirty,状态不变。
        CHECK(mgr.consumeDirtyChunks().empty());
        CHECK(mgr.dirtyCount() == 0);
        CHECK(mgr.chunkCount() == before);
    }

    // ================= 11) Chunk 尺寸调优测量(§10.3 / Phase 6) =================
    {
        TriDexelModel m = cube;
        const ChunkMeasureStats statsFine = ChunkManager(cfg).measureStats(m); // chunkSize 2
        const ChunkMeasureStats statsCoarse =
            ChunkManager(ChunkManagerConfig{Vec3{0, 0, 0}, 4.0, 1}).measureStats(m); // chunkSize 4

        CHECK(statsFine.nonEmptyChunks > 0);
        CHECK(statsFine.totalTriangles > 0);
        CHECK(statsCoarse.nonEmptyChunks > 0);
        // 更粗的 chunk → 覆盖 AABB 的 chunk 数减少,单 chunk 三角形更多。
        CHECK(statsCoarse.chunkCount < statsFine.chunkCount);
        CHECK(statsCoarse.maxTriangles >= statsFine.maxTriangles);
        // 表面三角形总数与 chunk 尺寸近似无关(同一曲面,仅分区不同)。
        CHECK(statsFine.totalTriangles >= statsCoarse.totalTriangles * 0.8);
        CHECK(statsFine.totalTriangles <= statsCoarse.totalTriangles * 1.2);
    }

    // ================= 12) 发布版本 >= 请求版本(设计 §11 评审决定) =================
    {
        ChunkManager mgr({Vec3{0, 0, 0}, 1.0, 1});
        mgr.markDirtyRegion(Aabb{{0.1, 0.1, 0.1}, {0.4, 0.4, 0.4}}, 5u);
        const auto reqs = mgr.consumeDirtyChunks();
        CHECK(reqs.size() == 1);
        CHECK(reqs[0].requestedVersion == 5u);

        ChunkMesh m7;
        m7.sourceTriDexelVersion = 7u;
        m7.vertices = {{0, 0, 0, 0, 0, 1}, {1, 0, 0, 0, 0, 1}, {0, 1, 0, 0, 0, 1}};
        m7.indices = {0, 1, 2};
        // 快照基于更新的真值构建(7 > 5):接受并提升 requestedVersion。
        CHECK(mgr.publish(ChunkCoord{0, 0, 0}, m7, 7u) == PublishResult::Accepted);
        const Chunk* ch = mgr.find(ChunkCoord{0, 0, 0});
        CHECK(ch != nullptr && ch->requestedVersion == 7u);
        mgr.markUploaded(ChunkCoord{0, 0, 0}, 7u);
        CHECK(mgr.state(ChunkCoord{0, 0, 0}) == ChunkState::Clean);
    }

    // ================= 13) 角部切除:移除材料所在 Chunk 必须被标记(C1 回归) =================
    {
        TriDexelModel m = cube; // [0,4]³, step 0.5
        DexelGrid sweep;
        sweep.configure(m.zGrid.uCount, m.zGrid.vCount, m.zGrid.uMin, m.zGrid.vMin,
                        m.zGrid.du, m.zGrid.dv);
        for (int j = 0; j < m.zGrid.vCount; ++j) {
            for (int i = 0; i < m.zGrid.uCount; ++i) {
                const double x = m.zGrid.uMin + static_cast<double>(i) * m.zGrid.du;
                const double y = m.zGrid.vMin + static_cast<double>(j) * m.zGrid.dv;
                if (x >= 2.0 && y >= 2.0)
                    sweep.mutableRay(i, j) = DexelIntervals{{2.0, 4.0}};
            }
        }

        TriDexelBoolean boolean;
        const BooleanUpdateResult br =
            boolean.subtractAxis(DexelAxis::Z, m.zGrid, sweep);
        CHECK(br.ok);
        CHECK(!br.changedRays.empty());

        // chunkSize=1:旧逻辑用剩余区间 [0,2] 只会标到 z≤2,漏掉被切除的 (3,3,3)。
        ChunkManager mgr(ChunkManagerConfig{Vec3{0, 0, 0}, 1.0, 1}, tol);
        mgr.markDirty(m, br.changedRays, 1u);
        const auto reqs = mgr.consumeDirtyChunks();
        bool corner = false;
        for (const auto& req : reqs) {
            if (req.coord == ChunkCoord{3, 3, 3}) corner = true;
        }
        CHECK(corner);
    }

    return camx::test::reportAndExit();
}
