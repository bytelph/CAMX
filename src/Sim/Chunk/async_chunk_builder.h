#pragma once

// 异步 Chunk 网格重建 worker 池(设计 §11 / 方案 Phase 5「异步网格构建」)。
//
// 线程模型:
//   Sim 线程:consumeDirtyChunks → createSnapshot → submit(snapshot)
//   Worker  :只调用 rebuildFn(snapshot)(只读快照,不触碰 ChunkManager 可变状态)
//   Sim 线程:tryCollect/waitCollect → publish / markFailed
//
// submit 在队列满时阻塞等待空位;stop 幂等,析构自动调用。

#include "Sim/Chunk/chunk.h"
#include "Sim/Chunk/chunk_coord.h"
#include "Sim/Chunk/chunk_snapshot.h"

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace camx::sim {

struct ChunkBuildOutput {
    ChunkCoord coord;
    ChunkMesh mesh;
    std::uint64_t sourceVersion = 0;
    bool ok = true;
    std::string error;
};

struct AsyncChunkConfig {
    int workerCount = 2;
    std::size_t maxPending = 1024;
};

class AsyncChunkBuilder {
public:
    explicit AsyncChunkBuilder(std::function<ChunkMesh(const ChunkSnapshot&)> rebuildFn,
                               const AsyncChunkConfig& cfg = {});
    ~AsyncChunkBuilder();

    AsyncChunkBuilder(const AsyncChunkBuilder&) = delete;
    AsyncChunkBuilder& operator=(const AsyncChunkBuilder&) = delete;

    // 队列满时阻塞直到有空位;已停止返回 false。
    bool submit(ChunkSnapshot snapshot);

    // 非阻塞取走当前已完成结果。
    std::vector<ChunkBuildOutput> tryCollect();

    // 等待至少一个结果或超时;超时返回空。
    std::vector<ChunkBuildOutput> waitCollect(std::uint64_t timeoutMs);

    // 等待队列清空且所有任务完成。
    void waitIdle();

    // 队列中 + 执行中的任务数。
    std::size_t pending() const;

    // 幂等;析构自动调用。
    void stop();

private:
    void workerLoop();

    std::function<ChunkMesh(const ChunkSnapshot&)> rebuildFn_;
    AsyncChunkConfig cfg_;

    mutable std::mutex mu_;
    std::condition_variable cvTask_;
    std::condition_variable cvResult_;
    std::condition_variable cvSlot_;
    std::deque<ChunkSnapshot> queue_;
    std::vector<ChunkBuildOutput> results_;
    std::vector<std::thread> workers_;
    std::size_t inFlight_ = 0;
    bool stopping_ = false;
};

} // namespace camx::sim
