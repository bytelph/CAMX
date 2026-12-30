#include "Sim/Chunk/segment_rebuild_pipeline.h"

#include "Sim/Chunk/chunk_manager.h"
#include "Sim/Common/task_pool.h"
#include "Sim/Dexel/dexel_grid.h"

#include <exception>
#include <utility>

namespace camx::sim {

SegmentRebuildPipeline::SegmentRebuildPipeline(TaskPool& pool, RebuildFn rebuildFn,
                                               std::size_t maxPending)
    : pool_(pool),
      rebuildFn_(std::move(rebuildFn)),
      maxPending_(maxPending == 0 ? 1 : maxPending) {}

SegmentRebuildPipeline::~SegmentRebuildPipeline() { stop(); }

void SegmentRebuildPipeline::submitDirty(const TriDexelModel& model,
                                         ChunkManager& chunks) {
    submitDirtyImpl(model, chunks);
}

void SegmentRebuildPipeline::submitDirty(const ZMapModel& model,
                                         ChunkManager& chunks) {
    submitDirtyImpl(model, chunks);
}

template <typename Model>
void SegmentRebuildPipeline::submitDirtyImpl(const Model& model,
                                             ChunkManager& chunks) {
    if (stopping_.load()) return;
    const std::vector<ChunkRebuildRequest> reqs = chunks.consumeDirtyChunks();
    if (reqs.empty()) return;
    const auto snapshot = chunks.snapshotBatch(model);

    // consumeDirtyChunks 已把请求移出 tracker；若中途退出，必须把未提交的请求
    // 重新标脏，否则这些 chunk 会一直停在非 Clean 状态。
    auto remarkFrom = [&](std::size_t begin) {
        std::vector<ChunkCoord> coords;
        coords.reserve(reqs.size() - begin);
        for (std::size_t i = begin; i < reqs.size(); ++i) coords.push_back(reqs[i].coord);
        if (!coords.empty()) chunks.markDirtyCoords(coords, model.version);
    };

    for (std::size_t i = 0; i < reqs.size(); ++i) {
        const ChunkRebuildRequest& req = reqs[i];
        if (stopping_.load()) {
            remarkFrom(i);
            return;
        }

        // 有界在途：避免快照内存随 chunk 数线性膨胀。
        {
            std::unique_lock<std::mutex> lock(mu_);
            cvDone_.wait(lock, [this] {
                return stopping_.load() || pending_.load() < maxPending_;
            });
            if (stopping_.load()) {
                remarkFrom(i);
                return;
            }
        }

        ChunkSnapshot snap = snapshot(req.coord);
        pending_.fetch_add(1);
        const bool ok = pool_.submitLow(
            [this, snap = std::move(snap)]() mutable {
                ChunkBuildOutput out;
                out.coord = snap.coord;
                out.sourceVersion = snap.sourceVersion;
                try {
                    out.mesh = rebuildFn_(snap);
                    out.ok = true;
                } catch (const std::exception& e) {
                    out.ok = false;
                    out.error = e.what();
                } catch (...) {
                    out.ok = false;
                    out.error = "unknown exception in chunk rebuild";
                }
                {
                    // 在锁内递减并通知：waitAll() 拿到锁时，本 worker 已不再访问
                    // mutex/CV，避免析构竞态。
                    std::lock_guard<std::mutex> lock(mu_);
                    results_.push_back(std::move(out));
                    pending_.fetch_sub(1);
                    cvResult_.notify_all();
                    cvDone_.notify_all();
                }
            });
        if (!ok) {
            pending_.fetch_sub(1);
            cvDone_.notify_all();
            remarkFrom(i);
            return;
        }
    }
}

std::vector<RebuiltChunk> SegmentRebuildPipeline::collect(
    ChunkManager& chunks, std::map<ChunkCoord, ChunkMesh>& visible) {
    std::deque<ChunkBuildOutput> done;
    {
        std::lock_guard<std::mutex> lock(mu_);
        done.swap(results_);
    }

    std::vector<RebuiltChunk> accepted;
    for (ChunkBuildOutput& out : done) {
        if (!out.ok) {
            chunks.markFailed(out.coord);
            continue;
        }
        const PublishResult pr = chunks.publish(out.coord, out.mesh, out.sourceVersion);
        if (pr == PublishResult::Accepted) {
            visible[out.coord] = std::move(out.mesh);
            accepted.push_back({out.coord, out.sourceVersion});
        }
        // Failed 表示状态机异常，不能把 uploadedVersion 当成完成；Stale 仍需
        // 回填版本以便下次重排。
        if (pr != PublishResult::Failed)
            chunks.markUploaded(out.coord, out.sourceVersion);
    }
    return accepted;
}

std::vector<RebuiltChunk> SegmentRebuildPipeline::settleDirty(
    const TriDexelModel& model, ChunkManager& chunks,
    std::map<ChunkCoord, ChunkMesh>& visible) {
    return settleDirtyImpl(model, chunks, visible);
}

std::vector<RebuiltChunk> SegmentRebuildPipeline::settleDirty(
    const ZMapModel& model, ChunkManager& chunks,
    std::map<ChunkCoord, ChunkMesh>& visible) {
    return settleDirtyImpl(model, chunks, visible);
}

template <typename Model>
std::vector<RebuiltChunk> SegmentRebuildPipeline::settleDirtyImpl(
    const Model& model, ChunkManager& chunks,
    std::map<ChunkCoord, ChunkMesh>& visible) {
    std::map<ChunkCoord, RebuiltChunk> changed;
    for (;;) {
        submitDirty(model, chunks);
        waitAll();
        for (const RebuiltChunk& rc : collect(chunks, visible))
            changed[rc.coord] = rc;
        if (idle() && chunks.dirtyCount() == 0) break;
    }
    std::vector<RebuiltChunk> out;
    out.reserve(changed.size());
    for (const auto& kv : changed) out.push_back(kv.second);
    return out;
}

template void SegmentRebuildPipeline::submitDirtyImpl<TriDexelModel>(
    const TriDexelModel&, ChunkManager&);
template void SegmentRebuildPipeline::submitDirtyImpl<ZMapModel>(
    const ZMapModel&, ChunkManager&);
template std::vector<RebuiltChunk> SegmentRebuildPipeline::settleDirtyImpl<TriDexelModel>(
    const TriDexelModel&, ChunkManager&, std::map<ChunkCoord, ChunkMesh>&);
template std::vector<RebuiltChunk> SegmentRebuildPipeline::settleDirtyImpl<ZMapModel>(
    const ZMapModel&, ChunkManager&, std::map<ChunkCoord, ChunkMesh>&);

void SegmentRebuildPipeline::waitAll() {
    std::unique_lock<std::mutex> lock(mu_);
    cvDone_.wait(lock, [this] { return pending_.load() == 0; });
}

void SegmentRebuildPipeline::stop() {
    {
        std::lock_guard<std::mutex> lock(mu_);
        stopping_.store(true);
        cvResult_.notify_all();
        cvDone_.notify_all();
    }
    waitAll();
}

} // namespace camx::sim
