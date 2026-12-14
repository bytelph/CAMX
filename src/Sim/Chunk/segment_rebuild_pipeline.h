#pragma once

// 逐段 Chunk 重建流水线（AnimatedPipeline）。
// 仿真线程：submitDirty 生成快照并提交 TaskPool Low；collect 发布已完成结果。
// 重建任务在扫掠等待时填满空闲核；发布始终在仿真线程串行。

#include "Sim/Chunk/async_chunk_builder.h"
#include "Sim/Chunk/chunk.h"
#include "Sim/Chunk/chunk_coord.h"
#include "Sim/Chunk/chunk_snapshot.h"

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <vector>

namespace camx::sim {

class ChunkManager;
class TaskPool;
struct TriDexelModel;

struct RebuiltChunk {
    ChunkCoord coord;
    std::uint64_t sourceVersion = 0;
};

class SegmentRebuildPipeline {
public:
    using RebuildFn = std::function<ChunkMesh(const ChunkSnapshot&)>;

    SegmentRebuildPipeline(TaskPool& pool, RebuildFn rebuildFn,
                           std::size_t maxPending = 64);
    ~SegmentRebuildPipeline();

    SegmentRebuildPipeline(const SegmentRebuildPipeline&) = delete;
    SegmentRebuildPipeline& operator=(const SegmentRebuildPipeline&) = delete;

    // 仿真线程：consumeDirtyChunks + createSnapshot + submitLow。
    void submitDirty(const TriDexelModel& model, ChunkManager& chunks);

    // 仿真线程：取回已完成结果，publish/markUploaded，更新 visible。
    std::vector<RebuiltChunk> collect(ChunkManager& chunks,
                                      std::map<ChunkCoord, ChunkMesh>& visible);

    std::size_t pending() const { return pending_.load(); }
    bool idle() const { return pending_.load() == 0; }
    void waitAll();
    void stop();

private:
    TaskPool& pool_;
    RebuildFn rebuildFn_;
    std::size_t maxPending_;

    mutable std::mutex mu_;
    std::condition_variable cvResult_;
    std::condition_variable cvDone_;
    std::deque<ChunkBuildOutput> results_;
    std::atomic<std::size_t> pending_{0};
    std::atomic<bool> stopping_{false};
};

} // namespace camx::sim
