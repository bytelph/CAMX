// Z-MAP 高度场内核：模型、刀具下表面、三轴扫掠事务、2.5D 分块快照/重建。

#include "Sim/Chunk/chunk_manager.h"
#include "Sim/Chunk/chunk_snapshot.h"
#include "Sim/Chunk/segment_rebuild_pipeline.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Common/task_pool.h"
#include "Sim/Render/stock_display_mesh.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/ZMap/zmap_model.h"
#include "Sim/ZMap/zmap_surface.h"
#include "Sim/ZMap/zmap_sweep.h"
#include "Sim/Common/simulation_mode.h"
#include "Sim/ZMap/zmap_tool_envelope.h"
#include "test_runner.h"

#include <cmath>
#include <map>
#include <vector>

namespace {
using namespace camx::sim;

struct Probe {
    bool hit = false;
    double h = 0.0;
};

Probe probe(const ZMapModel& m, double x, double y) {
    double h = 0.0;
    if (!m.sampleHeight(x, y, h)) return {};
    return {true, h};
}
} // namespace

int main() {
    using namespace camx::sim;

    // ---- 1. 长方体毛坯初始化 ----
    {
        const Aabb box{{0.0, 0.0, 0.0}, {10.0, 8.0, 5.0}};
        const ZMapModel m = makeBoxZMapStock(box, 1.0);
        CHECK(m.valid());
        CHECK(m.nx == 11);
        CHECK(m.ny == 9);
        CHECK_NEAR(m.dx, 1.0, 1e-12);
        CHECK_NEAR(m.dy, 1.0, 1e-12);
        CHECK_NEAR(m.zBase, 0.0, 1e-12);
        CHECK_NEAR(m.stockTop, 5.0, 1e-12);
        CHECK(m.height.size() == 11u * 9u);
        const Probe p = probe(m, 5.0, 4.0);
        CHECK(p.hit);
        CHECK_NEAR(p.h, 5.0, 1e-12);
        const Aabb b = m.bounds();
        CHECK_NEAR(b.min.x, 0.0, 1e-12);
        CHECK_NEAR(b.max.x, 10.0, 1e-12);
        CHECK_NEAR(b.max.y, 8.0, 1e-12);
    }

    // ---- 2. 刀具下表面函数：平底 / 球头 ----
    {
        const ZMapToolEnvelope flat(makeFlatEndProfile(6.0, 20.0));
        CHECK(flat.valid());
        CHECK_NEAR(flat.maxRadius(), 3.0, 1e-9);
        CHECK_NEAR(flat.lowerZ(0.0), 0.0, 1e-9);
        CHECK_NEAR(flat.lowerZ(2.5), 0.0, 1e-9);
        CHECK_NEAR(flat.lowerZ(3.0), 0.0, 1e-9);
        CHECK(!std::isfinite(flat.lowerZ(3.1)));

        const ZMapToolEnvelope ball(makeBallEndProfile(6.0, 20.0));
        CHECK_NEAR(ball.maxRadius(), 3.0, 1e-9);
        CHECK_NEAR(ball.lowerZ(0.0), 0.0, 1e-9);
        CHECK_NEAR(ball.lowerZ(1.5), 3.0 - std::sqrt(9.0 - 2.25), 1e-6);
        CHECK_NEAR(ball.lowerZ(3.0), 3.0, 1e-6);
    }

    // ---- 3. 平底刀直线扫掠：槽底 z=3、槽宽=刀径、槽外不变 ----
    {
        ZMapModel m = makeBoxZMapStock(Aabb{{0.0, 0.0, 0.0}, {20.0, 12.0, 5.0}}, 0.5);
        const ToolProfile profile = makeFlatEndProfile(6.0, 20.0);
        ZMapSweepProcessor proc;
        const ZMapSweepResult r = proc.process(
            m, profile, makeToolPose({5.0, 6.0, 3.0}, {0, 0, 1}),
            makeToolPose({15.0, 6.0, 3.0}, {0, 0, 1}), 1);
        CHECK(r.status == ZMapSweepStatus::Applied);
        CHECK(r.changedCells > 0);
        CHECK(m.version == 1);
        CHECK_NEAR(probe(m, 10.0, 6.0).h, 3.0, 1e-9);
        CHECK_NEAR(probe(m, 10.0, 8.5).h, 3.0, 1e-9);
        CHECK_NEAR(probe(m, 10.0, 9.5).h, 5.0, 1e-9);
        CHECK_NEAR(probe(m, 1.5, 6.0).h, 5.0, 1e-9);
        CHECK(!r.changedRegion.empty());
    }

    // ---- 4. 非 +Z 刀轴被拒绝（四轴/3+2/五轴必须走 Tri-Dexel）----
    {
        ZMapModel m = makeBoxZMapStock(Aabb{{0.0, 0.0, 0.0}, {20.0, 12.0, 5.0}}, 1.0);
        const ToolProfile profile = makeFlatEndProfile(6.0, 20.0);
        const ToolPose tilted = makeToolPose({10.0, 6.0, 3.0}, {0.0, 0.2, 1.0});
        ZMapSweepProcessor proc;
        const ZMapSweepResult r = proc.process(m, profile, tilted, tilted, 1);
        CHECK(r.status == ZMapSweepStatus::Rejected);
        CHECK(m.version == 0);
        CHECK_NEAR(probe(m, 10.0, 6.0).h, 5.0, 1e-12);
        CHECK(!ZMapSweepProcessor::isThreeAxisZ(tilted));
    }

    // ---- 5. Z-MAP 2.5D 分块：脏 tile 重建后与高度场一致 ----
    {
        ZMapModel m = makeBoxZMapStock(Aabb{{0.0, 0.0, 0.0}, {20.0, 20.0, 10.0}}, 0.5);
        const ToolProfile profile = makeFlatEndProfile(6.0, 20.0);
        ChunkManager chunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, 5.0, 1},
                            GeometryTolerance{});
        ZMapSweepProcessor proc;
        const ZMapSweepResult r = proc.process(
            m, profile, makeToolPose({4.0, 10.0, 6.0}, {0, 0, 1}),
            makeToolPose({16.0, 10.0, 6.0}, {0, 0, 1}), 1, &chunks);
        CHECK(r.status == ZMapSweepStatus::Applied);
        // 传入 ChunkManager 时扫掠必须自动把变化区域标记为 dirty tile。
        CHECK(chunks.pendingDirtyCount() > 0 || chunks.dirtyCount() > 0);
        std::map<ChunkCoord, ChunkMesh> visible;
        TaskPool pool(2);
        SegmentRebuildPipeline pipe(
            pool, [&chunks](const ChunkSnapshot& s) { return chunks.rebuild(s); }, 8);
        const std::vector<RebuiltChunk> changed = pipe.settleDirty(m, chunks, visible);
        CHECK(!changed.empty());
        CHECK(chunks.dirtyCount() == 0);
        std::size_t tris = 0;
        for (const auto& kv : visible) {
            CHECK(kv.first.z == 0); // 2.5D tile 键
            tris += kv.second.indices.size() / 3;
            CHECK(!kv.second.empty());
        }
        CHECK(tris > 0);
        // 合并后的可见网格应有低于毛坯顶面的切削面。
        bool hasCut = false;
        for (const auto& kv : visible) {
            for (const MeshVertex& v : kv.second.vertices) {
                if (v.pz < 9.9f) hasCut = true;
            }
        }
        CHECK(hasCut);
    }

    // ---- 6. 表面网格覆盖切削节点高度 ----
    {
        ZMapModel m = makeBoxZMapStock(Aabb{{0.0, 0.0, 0.0}, {10.0, 10.0, 5.0}}, 1.0);
        const ToolProfile profile = makeBallEndProfile(4.0, 12.0);
        ZMapSweepProcessor proc;
        const ZMapSweepResult r = proc.process(
            m, profile, makeToolPose({5.0, 5.0, 3.0}, {0, 0, 1}),
            makeToolPose({5.0, 5.0, 3.0}, {0, 0, 1}), 1);
        CHECK(r.status == ZMapSweepStatus::Applied);
        const TriMesh mesh = buildZMapSurfaceMesh(m);
        CHECK(!mesh.triangles.empty());
        bool foundCutVertex = false;
        for (const Vec3& v : mesh.vertices) {
            if (std::fabs(v.x - 5.0) < 1e-6 && std::fabs(v.y - 5.0) < 1e-6 &&
                std::fabs(v.z - 3.0) < 1e-6) {
                foundCutVertex = true;
            }
        }
        CHECK(foundCutVertex);
    }

    // ---- 6b. 毛坯 XY tile 直显：恰好整数倍尺寸不产生毛坯外空 tile ----
    {
        const Aabb box{{0.0, 0.0, 0.0}, {10.0, 10.0, 5.0}};
        const std::map<ChunkCoord, ChunkMesh> tiles =
            buildStockTileMeshes(makeBoxStockMesh(box), box, 5.0);
        CHECK(tiles.size() == 4u);
        for (const auto& kv : tiles) {
            CHECK(kv.first.z == 0);
            CHECK(kv.first.x >= 0 && kv.first.x <= 1);
            CHECK(kv.first.y >= 0 && kv.first.y <= 1);
            CHECK(!kv.second.empty());
        }
    }

    // ---- 7. 模型选择规则：三轴 -> Z-MAP；四轴/3+2/五轴 -> Tri-Dexel ----
    {
        CHECK(simulationModelFor(MachiningMode::ThreeAxis) == SimulationModelKind::ZMap);
        CHECK(simulationModelFor(MachiningMode::FourAxis) == SimulationModelKind::TriDexel);
        CHECK(simulationModelFor(MachiningMode::ThreePlusTwo) == SimulationModelKind::TriDexel);
        CHECK(simulationModelFor(MachiningMode::FiveAxisLinked) == SimulationModelKind::TriDexel);
    }

    return camx::test::reportAndExit();
}
