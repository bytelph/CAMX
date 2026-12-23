// 逐段 Chunk 重建流水线：与串行重建结果一致；同一 Chunk 连续变化后收尾为最新版本。

#include "Sim/Chunk/chunk_manager.h"
#include "Sim/Chunk/segment_rebuild_pipeline.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Common/task_pool.h"
#include "Sim/Demo/three_axis_demo.h"
#include "Sim/Pipeline/motion_segment_processor.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"
#include "test_runner.h"

#include <algorithm>
#include <map>
#include <vector>

namespace {
using namespace camx::sim;

void rebuildSerial(const TriDexelModel& model, ChunkManager& chunks,
                   std::map<ChunkCoord, ChunkMesh>& visible) {
    for (const ChunkRebuildRequest& req : chunks.consumeDirtyChunks()) {
        const ChunkSnapshot snap = chunks.createSnapshot(model, req.coord);
        const ChunkMesh mesh = chunks.rebuild(snap);
        const PublishResult pr = chunks.publish(req.coord, mesh, snap.sourceVersion);
        if (pr == PublishResult::Accepted) visible[req.coord] = mesh;
        chunks.markUploaded(req.coord, snap.sourceVersion);
    }
}

void drain(SegmentRebuildPipeline& pipeline, const TriDexelModel& model,
           ChunkManager& chunks, std::map<ChunkCoord, ChunkMesh>& visible) {
    for (;;) {
        pipeline.submitDirty(model, chunks);
        pipeline.waitAll();
        pipeline.collect(chunks, visible);
        if (pipeline.idle() && chunks.dirtyCount() == 0) break;
    }
}

void expectSameVisible(const std::map<ChunkCoord, ChunkMesh>& a,
                       const std::map<ChunkCoord, ChunkMesh>& b) {
    CHECK(a.size() == b.size());
    for (const auto& kv : a) {
        const auto it = b.find(kv.first);
        CHECK(it != b.end());
        if (it == b.end()) continue;
        CHECK(kv.second.vertices.size() == it->second.vertices.size());
        CHECK(kv.second.indices.size() == it->second.indices.size());
        const std::size_t nv = std::min(kv.second.vertices.size(), it->second.vertices.size());
        for (std::size_t i = 0; i < nv; ++i) {
            CHECK(kv.second.vertices[i].px == it->second.vertices[i].px);
            CHECK(kv.second.vertices[i].py == it->second.vertices[i].py);
            CHECK(kv.second.vertices[i].pz == it->second.vertices[i].pz);
        }
        const std::size_t ni = std::min(kv.second.indices.size(), it->second.indices.size());
        for (std::size_t i = 0; i < ni; ++i)
            CHECK(kv.second.indices[i] == it->second.indices[i]);
    }
}

std::vector<ToolPose> linePoses(double x0, double x1, double y, double z, int segments) {
    std::vector<ToolPose> poses;
    for (int i = 0; i <= segments; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(segments);
        poses.push_back(makeToolPose({x0 + (x1 - x0) * t, y, z}, {0, 0, 1}));
    }
    return poses;
}

} // namespace

int main() {
    using namespace camx::sim;
    const GeometryTolerance tol;
    const RectangularStockSpec spec{40, 30, 10};

    MotionSegmentOptions opts;
    opts.useGpu = false;
    opts.sweepGeometry = SweepGeometry::Discrete;
    opts.roiFastPath = true;
    opts.interpolation.maxLinearStep = 100.0;

    const ToolProfile profile = makeFlatEndProfile(6.0, 20.0);
    const ToolMesh tool = revolveProfile(profile, 32, 8);
    const std::vector<ToolPose> poses1 = linePoses(5.0, 25.0, 15.0, 9.0, 4);
    const std::vector<ToolPose> poses2 = linePoses(25.0, 5.0, 15.0, 9.0, 4); // 回切同一区域

    // ---- 串行参考 ----
    TriDexelModel refModel = makeSolidStock(spec, 1.0);
    ChunkManager refChunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, 10.0, 1}, tol);
    std::map<ChunkCoord, ChunkMesh> refVisible;
    refChunks.markDirtyRegion(triDexelModelAabb(refModel), refModel.version);
    rebuildSerial(refModel, refChunks, refVisible);

    MotionSegmentProcessor refProc(tol, opts);
    std::uint64_t sid = 0;
    for (std::size_t i = 0; i + 1 < poses1.size(); ++i) {
        refProc.process(refModel, profile, tool, poses1[i], poses1[i + 1], ++sid, &refChunks);
        rebuildSerial(refModel, refChunks, refVisible);
    }
    for (std::size_t i = 0; i + 1 < poses2.size(); ++i) {
        refProc.process(refModel, profile, tool, poses2[i], poses2[i + 1], ++sid, &refChunks);
        rebuildSerial(refModel, refChunks, refVisible);
    }

    // ---- 流水线 ----
    TriDexelModel pipeModel = makeSolidStock(spec, 1.0);
    ChunkManager pipeChunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, 10.0, 1}, tol);
    std::map<ChunkCoord, ChunkMesh> pipeVisible;

    TaskPool pool(4);
    SegmentRebuildPipeline pipeline(
        pool,
        [&pipeChunks](const ChunkSnapshot& snap) { return pipeChunks.rebuild(snap); },
        32);
    pipeChunks.markDirtyRegion(triDexelModelAabb(pipeModel), pipeModel.version);
    drain(pipeline, pipeModel, pipeChunks, pipeVisible);

    MotionSegmentProcessor pipeProc(tol, opts);
    std::uint64_t psid = 0;
    for (std::size_t i = 0; i + 1 < poses1.size(); ++i) {
        pipeProc.process(pipeModel, profile, tool, poses1[i], poses1[i + 1], ++psid,
                         &pipeChunks);
        pipeline.submitDirty(pipeModel, pipeChunks);
        pipeline.collect(pipeChunks, pipeVisible);
    }
    for (std::size_t i = 0; i + 1 < poses2.size(); ++i) {
        pipeProc.process(pipeModel, profile, tool, poses2[i], poses2[i + 1], ++psid,
                         &pipeChunks);
        pipeline.submitDirty(pipeModel, pipeChunks);
        pipeline.collect(pipeChunks, pipeVisible);
    }
    drain(pipeline, pipeModel, pipeChunks, pipeVisible);

    CHECK(pipeline.pending() == 0);
    CHECK(pipeline.idle());
    expectSameVisible(refVisible, pipeVisible);

    // ---- 逐段同步：settleDirty 返回后该帧可见网格必须与串行重建一致 ----
    // 动画帧与刀具位姿绑定显示，每段结束时不允许还有未完成的 Chunk 重建。
    {
        TriDexelModel syncRefModel = makeSolidStock(spec, 1.0);
        ChunkManager syncRefChunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, 10.0, 1}, tol);
        std::map<ChunkCoord, ChunkMesh> syncRefVisible;
        syncRefChunks.markDirtyRegion(triDexelModelAabb(syncRefModel),
                                      syncRefModel.version);
        rebuildSerial(syncRefModel, syncRefChunks, syncRefVisible);

        TriDexelModel syncModel = makeSolidStock(spec, 1.0);
        ChunkManager syncChunks(ChunkManagerConfig{Vec3{0.0, 0.0, 0.0}, 10.0, 1}, tol);
        std::map<ChunkCoord, ChunkMesh> syncVisible;
        TaskPool syncPool(4);
        SegmentRebuildPipeline syncPipe(
            syncPool,
            [&syncChunks](const ChunkSnapshot& snap) { return syncChunks.rebuild(snap); },
            32);
        syncChunks.markDirtyRegion(triDexelModelAabb(syncModel), syncModel.version);
        const std::vector<RebuiltChunk> initChanges =
            syncPipe.settleDirty(syncModel, syncChunks, syncVisible);
        CHECK(!initChanges.empty());
        CHECK(syncChunks.dirtyCount() == 0);
        CHECK(syncPipe.pending() == 0);
        expectSameVisible(syncRefVisible, syncVisible);

        MotionSegmentProcessor syncRefProc(tol, opts);
        MotionSegmentProcessor syncProc(tol, opts);
        std::uint64_t refSid = 0;
        std::uint64_t sid = 0;
        auto runStep = [&](const std::vector<ToolPose>& poses) {
            for (std::size_t i = 0; i + 1 < poses.size(); ++i) {
                syncRefProc.process(syncRefModel, profile, tool, poses[i], poses[i + 1],
                                    ++refSid, &syncRefChunks);
                rebuildSerial(syncRefModel, syncRefChunks, syncRefVisible);

                CHECK(syncProc.process(syncModel, profile, tool, poses[i], poses[i + 1],
                                       ++sid, &syncChunks)
                          .status == MotionSegmentStatus::Applied);
                const std::vector<RebuiltChunk> changes =
                    syncPipe.settleDirty(syncModel, syncChunks, syncVisible);
                CHECK(syncChunks.dirtyCount() == 0);
                CHECK(syncPipe.pending() == 0);
                for (const RebuiltChunk& rc : changes) {
                    CHECK(syncVisible.find(rc.coord) != syncVisible.end());
                }
                expectSameVisible(syncRefVisible, syncVisible);
            }
        };
        runStep(poses1);
        runStep(poses2);
    }

    // ---- stop 不挂起 ----
    {
        TaskPool stopPool(2);
        SegmentRebuildPipeline stopPipe(
            stopPool,
            [&pipeChunks](const ChunkSnapshot& snap) { return pipeChunks.rebuild(snap); },
            8);
        pipeChunks.markDirtyRegion(triDexelModelAabb(pipeModel), pipeModel.version);
        stopPipe.submitDirty(pipeModel, pipeChunks);
        stopPipe.stop();
    }

    return camx::test::reportAndExit();
}
