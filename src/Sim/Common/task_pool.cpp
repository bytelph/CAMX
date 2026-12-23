#include "Sim/Common/task_pool.h"

#include <algorithm>
#include <exception>
#include <memory>
#include <utility>

namespace camx::sim {
namespace {

struct ParallelJob {
    std::atomic<int> remaining{0};
    std::mutex mu;
    std::condition_variable cv;
    std::exception_ptr error;
    bool done = false;
};

} // namespace

TaskPool::TaskPool(unsigned workerCount, std::size_t maxLowPending,
                   unsigned highReserve)
    : workerCount_(std::max(1u, workerCount)),
      maxLowPending_(std::max<std::size_t>(1, maxLowPending)),
      highReserve_(std::min(highReserve, workerCount_ > 0 ? workerCount_ - 1 : 0)) {
    workers_.reserve(workerCount_);
    for (unsigned i = 0; i < workerCount_; ++i)
        workers_.emplace_back([this, i] { workerLoop(i); });
}

TaskPool::~TaskPool() { stop(); }

void TaskPool::enqueueHigh(std::function<void()> fn) {
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (!stopping_.load()) {
            high_.push_back(std::move(fn));
            ++highPending_;
            cvWork_.notify_one();
            return;
        }
    }
    // 池已停止:调用线程直接执行,保证任务不丢。
    fn();
}

void TaskPool::parallelFor(int begin, int end,
                           const std::function<void(int, int)>& rangeFn) {
    if (end <= begin) return;

    const int n = end - begin;
    const int parts = std::min<int>(n, static_cast<int>(workerCount_));
    if (parts <= 1 || stopping_.load()) {
        rangeFn(begin, end);
        return;
    }

    auto job = std::make_shared<ParallelJob>();
    job->remaining.store(parts);

    auto runRange = [job, &rangeFn](int b, int e) {
        try {
            rangeFn(b, e);
        } catch (...) {
            std::lock_guard<std::mutex> lock(job->mu);
            if (!job->error) job->error = std::current_exception();
        }
        if (job->remaining.fetch_sub(1) == 1) {
            std::lock_guard<std::mutex> lock(job->mu);
            job->done = true;
            job->cv.notify_all();
        }
    };

    for (int p = 0; p + 1 < parts; ++p) {
        const int b = begin + static_cast<int>(
                                  (static_cast<long long>(n) * p) / parts);
        const int e = begin + static_cast<int>(
                                  (static_cast<long long>(n) * (p + 1)) / parts);
        enqueueHigh([runRange, b, e] { runRange(b, e); });
    }

    const int lastBegin =
        begin + static_cast<int>((static_cast<long long>(n) * (parts - 1)) / parts);
    runRange(lastBegin, end);

    std::unique_lock<std::mutex> lock(job->mu);
    job->cv.wait(lock, [&job] { return job->done; });
    if (job->error) std::rethrow_exception(job->error);
}

bool TaskPool::submitLow(std::function<void()> fn) {
    std::unique_lock<std::mutex> lock(mu_);
    cvSlot_.wait(lock, [this] {
        return stopping_.load() || lowPending_ < maxLowPending_;
    });
    if (stopping_.load()) return false;
    low_.push_back(std::move(fn));
    ++lowPending_;
    lock.unlock();
    cvWork_.notify_one();
    return true;
}

std::size_t TaskPool::highPending() const {
    std::lock_guard<std::mutex> lock(mu_);
    return highPending_;
}

std::size_t TaskPool::lowPending() const {
    std::lock_guard<std::mutex> lock(mu_);
    return lowPending_;
}

void TaskPool::waitLowIdle() {
    std::unique_lock<std::mutex> lock(mu_);
    cvLowIdle_.wait(lock, [this] { return lowPending_ == 0; });
}

void TaskPool::stop() {
    {
        // 与等待谓词使用同一把锁修改变量，避免 worker 在 predicate 检查后、
        // wait 前错过通知。
        std::lock_guard<std::mutex> lock(mu_);
        stopping_.store(true);
        cvWork_.notify_all();
        cvSlot_.notify_all();
        cvLowIdle_.notify_all();
    }
    for (std::thread& t : workers_) {
        if (t.joinable()) t.join();
    }
    workers_.clear();
}

void TaskPool::workerLoop(unsigned index) {
    const bool mayTakeLow = index >= highReserve_;
    for (;;) {
        std::function<void()> task;
        bool isLow = false;
        {
            std::unique_lock<std::mutex> lock(mu_);
            cvWork_.wait(lock, [this, mayTakeLow] {
                return stopping_.load() || !high_.empty() ||
                       (mayTakeLow && !low_.empty());
            });
            if (high_.empty() && (!mayTakeLow || low_.empty())) {
                if (stopping_.load()) return;
                continue;
            }
            if (!high_.empty()) {
                task = std::move(high_.front());
                high_.pop_front();
                --highPending_;
            } else {
                task = std::move(low_.front());
                low_.pop_front();
                isLow = true;
            }
        }

        try {
            task();
        } catch (...) {
            // Low/High 任务内部自行记录错误;这里吞掉,保持 worker 存活。
        }

        if (isLow) {
            {
                std::lock_guard<std::mutex> lock(mu_);
                if (lowPending_ > 0) --lowPending_;
            }
            cvSlot_.notify_all();
            cvLowIdle_.notify_all();
        }
    }
}

} // namespace camx::sim
