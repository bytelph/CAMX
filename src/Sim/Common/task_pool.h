#pragma once

// 统一优先级线程池。
//   High: 扫掠/校验/布尔同步区间任务(parallelFor)。
//   Low : Chunk 重建后台任务(submitLow),队列有界。
// worker 先取 High 再取 Low;Low 填满 High 等待时的空闲核。
// 禁止在 parallelFor 的 rangeFn 内再次调用 parallelFor(会阻塞 worker)。

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace camx::sim {

class TaskPool {
public:
    // highReserve: 前 N 个 worker 只取 High 任务，保证扫掠/布尔不被 Low 重建占满。
    explicit TaskPool(unsigned workerCount = std::thread::hardware_concurrency(),
                      std::size_t maxLowPending = 64, unsigned highReserve = 0);
    ~TaskPool();

    TaskPool(const TaskPool&) = delete;
    TaskPool& operator=(const TaskPool&) = delete;

    unsigned workerCount() const { return workerCount_; }

    // [begin,end) 切成至多 workerCount 段;调用线程执行一段;全部完成后返回;
    // 任一段抛异常则等待全部结束后重抛第一个异常。
    void parallelFor(int begin, int end, const std::function<void(int, int)>& rangeFn);

    // 后台 Low 任务;队列满时阻塞;已停止返回 false。
    bool submitLow(std::function<void()> fn);

    std::size_t highPending() const;
    std::size_t lowPending() const;

    void waitLowIdle();
    void stop();

private:
    void workerLoop(unsigned index);
    void enqueueHigh(std::function<void()> fn);

    unsigned workerCount_ = 1;
    std::size_t maxLowPending_ = 64;
    unsigned highReserve_ = 0;

    mutable std::mutex mu_;
    std::condition_variable cvWork_;
    std::condition_variable cvSlot_;
    std::condition_variable cvLowIdle_;
    std::deque<std::function<void()>> high_;
    std::deque<std::function<void()>> low_;
    std::size_t highPending_ = 0;
    std::size_t lowPending_ = 0; // 排队 + 执行中
    std::atomic<bool> stopping_{false};

    std::vector<std::thread> workers_;
};

} // namespace camx::sim
