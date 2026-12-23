#include "Sim/Chunk/async_chunk_builder.h"

#include <algorithm>
#include <exception>
#include <utility>

namespace camx::sim {

AsyncChunkBuilder::AsyncChunkBuilder(
    std::function<ChunkMesh(const ChunkSnapshot&)> rebuildFn, const AsyncChunkConfig& cfg)
    : rebuildFn_(std::move(rebuildFn)), cfg_(cfg) {
    if (cfg_.maxPending == 0) cfg_.maxPending = 1;
    const int n = std::max(1, cfg_.workerCount);
    workers_.reserve(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) {
        workers_.emplace_back([this]() { workerLoop(); });
    }
}

AsyncChunkBuilder::~AsyncChunkBuilder() { stop(); }

bool AsyncChunkBuilder::submit(ChunkSnapshot snapshot) {
    if (!rebuildFn_) return false;
    std::unique_lock<std::mutex> lock(mu_);
    cvSlot_.wait(lock, [this]() {
        return stopping_ || queue_.size() < cfg_.maxPending;
    });
    if (stopping_) return false;
    queue_.push_back(std::move(snapshot));
    cvTask_.notify_one();
    return true;
}

std::vector<ChunkBuildOutput> AsyncChunkBuilder::tryCollect() {
    std::lock_guard<std::mutex> lock(mu_);
    std::vector<ChunkBuildOutput> out = std::move(results_);
    results_.clear();
    return out;
}

std::vector<ChunkBuildOutput> AsyncChunkBuilder::waitCollect(std::uint64_t timeoutMs) {
    std::unique_lock<std::mutex> lock(mu_);
    const bool has = cvResult_.wait_for(
        lock, std::chrono::milliseconds(timeoutMs), [this]() {
            return !results_.empty() ||
                   (stopping_ && queue_.empty() && inFlight_ == 0);
        });
    std::vector<ChunkBuildOutput> out = std::move(results_);
    results_.clear();
    (void)has;
    return out;
}

void AsyncChunkBuilder::waitIdle() {
    std::unique_lock<std::mutex> lock(mu_);
    cvResult_.wait(lock, [this]() { return queue_.empty() && inFlight_ == 0; });
}

std::size_t AsyncChunkBuilder::pending() const {
    std::lock_guard<std::mutex> lock(mu_);
    return queue_.size() + inFlight_;
}

void AsyncChunkBuilder::stop() {
    {
        std::lock_guard<std::mutex> lock(mu_);
        stopping_ = true;
    }
    cvTask_.notify_all();
    cvSlot_.notify_all();
    for (std::thread& t : workers_) {
        if (t.joinable()) t.join();
    }
    workers_.clear();
    cvResult_.notify_all();
}

void AsyncChunkBuilder::workerLoop() {
    for (;;) {
        ChunkSnapshot snap;
        {
            std::unique_lock<std::mutex> lock(mu_);
            cvTask_.wait(lock, [this]() { return stopping_ || !queue_.empty(); });
            if (stopping_ && queue_.empty()) return;
            snap = std::move(queue_.front());
            queue_.pop_front();
            ++inFlight_;
            cvSlot_.notify_one();
        }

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
            --inFlight_;
        }
        cvResult_.notify_all();
        cvSlot_.notify_all();
    }
}

} // namespace camx::sim
