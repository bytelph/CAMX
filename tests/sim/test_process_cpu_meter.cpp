// 进程 CPU 利用率度量测试：启动后自旋应产生非零利用率，未启动为 0。

#include "Sim/Common/process_cpu_meter.h"
#include "test_runner.h"

#include <chrono>

int main() {
    using namespace camx::sim;

    CHECK(ProcessCpuMeter::logicalProcessorCount() >= 1u);
    CHECK(ProcessCpuMeter::physicalCoreCount() >= 1u);
    CHECK(ProcessCpuMeter::physicalCoreCount() <=
          ProcessCpuMeter::logicalProcessorCount());

    ProcessCpuMeter meter;
    CHECK(meter.utilization() == 0.0);

    meter.start();
    const auto t0 = std::chrono::steady_clock::now();
    volatile double x = 0.0;
    while (std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(30)) {
        x += 1.0;
    }

    const double u = meter.utilization();
    CHECK(u > 0.0);
    CHECK(u <= 1.5 * static_cast<double>(ProcessCpuMeter::logicalProcessorCount()));

    return camx::test::reportAndExit();
}
