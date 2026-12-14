#pragma once

// 进程 CPU 利用率度量(Windows GetProcessTimes):用于性能验收。
// U = Δ(内核+用户时间) / (Δ墙钟 × logicalProcessorCount)。

#include <chrono>
#include <cstdint>

namespace camx::sim {

class ProcessCpuMeter {
public:
    // 记录起点;重复调用会重置起点。
    void start();

    // 自 start() 起的平均利用率;未 start 或平台不支持返回 0。
    double utilization() const;

    static unsigned logicalProcessorCount();
    static unsigned physicalCoreCount();

private:
    std::uint64_t startKernel100ns_ = 0;
    std::uint64_t startUser100ns_ = 0;
    std::chrono::steady_clock::time_point startWall_{};
    bool started_ = false;
};

} // namespace camx::sim
