// 打印 WGL 上下文实际落到的 OpenGL 适配器（诊断用；无 GL 时优雅跳过）。

#include "Sim/Sweep/gl_wgl.h"
#include "test_runner.h"

#include <cstdio>

int main() {
    const camx::sim::GpuAdapterInfo info = camx::sim::queryGpuAdapterInfo();
    if (!info.available) {
        std::printf("GPU adapter: unavailable (%s)\n", info.error.c_str());
        return camx::test::reportAndExit();
    }
    std::printf("GPU VENDOR  = %s\n", info.vendor.c_str());
    std::printf("GPU RENDERER= %s\n", info.renderer.c_str());
    std::printf("GPU VERSION = %s\n", info.version.c_str());
    CHECK(!info.renderer.empty());
    return camx::test::reportAndExit();
}
