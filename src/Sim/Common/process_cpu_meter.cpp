#include "Sim/Common/process_cpu_meter.h"

#include <thread>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

namespace camx::sim {
namespace {

bool processTimes100ns(std::uint64_t& kernel, std::uint64_t& user) {
#ifdef _WIN32
    FILETIME creation{}, exit{}, kernelFt{}, userFt{};
    if (!GetProcessTimes(GetCurrentProcess(), &creation, &exit, &kernelFt, &userFt)) {
        return false;
    }
    ULARGE_INTEGER k, u;
    k.LowPart = kernelFt.dwLowDateTime;
    k.HighPart = kernelFt.dwHighDateTime;
    u.LowPart = userFt.dwLowDateTime;
    u.HighPart = userFt.dwHighDateTime;
    kernel = k.QuadPart;
    user = u.QuadPart;
    return true;
#else
    (void)kernel;
    (void)user;
    return false;
#endif
}

} // namespace

void ProcessCpuMeter::start() {
    started_ = processTimes100ns(startKernel100ns_, startUser100ns_);
    startWall_ = std::chrono::steady_clock::now();
}

double ProcessCpuMeter::utilization() const {
    if (!started_) return 0.0;

    std::uint64_t kernel = 0;
    std::uint64_t user = 0;
    if (!processTimes100ns(kernel, user)) return 0.0;
    if (kernel < startKernel100ns_ || user < startUser100ns_) return 0.0;

    const double cpuSeconds =
        static_cast<double>((kernel - startKernel100ns_) + (user - startUser100ns_)) / 1e7;
    const double wallSeconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - startWall_).count();
    if (wallSeconds <= 0.0) return 0.0;

    const double logical = static_cast<double>(logicalProcessorCount());
    return cpuSeconds / (wallSeconds * logical);
}

unsigned ProcessCpuMeter::logicalProcessorCount() {
    const unsigned n = std::thread::hardware_concurrency();
    return n == 0 ? 1u : n;
}

unsigned ProcessCpuMeter::physicalCoreCount() {
#ifdef _WIN32
    DWORD bytes = 0;
    GetLogicalProcessorInformation(nullptr, &bytes);
    if (bytes == 0) return logicalProcessorCount();
    std::vector<unsigned char> buffer(bytes);
    auto* info =
        reinterpret_cast<PSYSTEM_LOGICAL_PROCESSOR_INFORMATION>(buffer.data());
    if (!GetLogicalProcessorInformation(info, &bytes)) return logicalProcessorCount();
    const std::size_t count = bytes / sizeof(SYSTEM_LOGICAL_PROCESSOR_INFORMATION);
    unsigned cores = 0;
    for (std::size_t i = 0; i < count; ++i) {
        if (info[i].Relationship == RelationProcessorCore) ++cores;
    }
    return cores == 0 ? logicalProcessorCount() : cores;
#else
    return logicalProcessorCount();
#endif
}

} // namespace camx::sim
