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
    if (stopping_.load()) return;
    const std::vector<ChunkRebuildRequest> reqs = chunks.consumeDirtyChunks();
    for (const ChunkRebuildRequest& req : reqs) {
        if (stopping_.load()) return;

        // 有界在途：避免快照内存随 chunk 数线性膨胀。
        {
            std::unique_lock<std::mutex> lock(mu_);
            cvDone_.wait(lock, [this] {
                return stopping_.load() || pending_.load() < maxPending_;
            });
            if (stopping_.load()) return;
        }

        ChunkSnapshot snap = chunks.createSnapshot(model, req.coord);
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
                    std::lock_guard<std::mutex> lock(mu_);
                    results_.push_back(std::move(out));
                    pending_.fetch_sub(1);
                }
                cvResult_.notify_all();
                cvDone_.notify_all();
            });
        if (!ok) {
            pending_.fetch_sub(1);
            cvDone_.notify_all();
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
        chunks.markUploaded(out.coord, out.sourceVersion);
    }
    return accepted;
}

void SegmentRebuildPipeline::waitAll() {
    std::unique_lock<std::mutex> lock(mu_);
    cvDone_.wait(lock, [this] { return pending_.load() == 0; });
}

void SegmentRebuildPipeline::stop() {
    if (stopping_.exchange(true)) {
        waitAll();
        return;
    }
    cvResult_.notify_all();
    cvDone_.notify_all();
    waitAll();
}

} // namespace camx::sim
