#pragma once

// TriDexel GPU 路线 —— OpenGL 实例化渲染采样 host 端(论文 4.2.1)。
// 补齐 sweep_shaders.h 缺失的 GL 宿主代码:隐藏窗口 + WGL 4.3 核心上下文,
// 编译扫掠体顶点/片元着色器,建 RG32F FBO,逐位姿实例化绘制刀具表面三角网格,
// 深度测试取 min/max 得到每个 dexel 射线的扫掠体最近/最远深度,回传 CPU。
//
// 与 tri_dexel_sweep.h 的 CPU 参考 sampleSweptDepthCpu 语义一致(同为「面片深度」,
// 未矫正;M5.2 的解析矫正由 generatrix_correct 提供)。二者都用同一三角化
// generateToolSurfaceMesh + 同一位姿集 prepareSweepSample,故结果在 float 容差内一致。
//
// 无 GL 上下文 / 驱动不支持 4.3 核心上下文时 available()==false,调用方回退 CPU
// sampleSweptDepthCpu(生产路径不变)。Qt-free / 无 OCCT;仅链接 opengl32 + user32 + gdi32。

#include "Sim/tri_dexel_sweep.h"  // SweptDepth / Dir / Posture / Tool / TriDexelModel

#include <memory>

namespace camx::sim::gpu {

// 一次采样在 GPU 端的两趟渲染(min/max 深度)全部封装;backend 绑定调用线程的 GL 上下文。
class SweepGpuBackend {
public:
    SweepGpuBackend();
    ~SweepGpuBackend();
    SweepGpuBackend(const SweepGpuBackend&) = delete;
    SweepGpuBackend& operator=(const SweepGpuBackend&) = delete;
    SweepGpuBackend(SweepGpuBackend&&) noexcept;
    SweepGpuBackend& operator=(SweepGpuBackend&&) noexcept;

    // 是否成功创建 GL 4.3 核心上下文并编译扫掠体着色器程序。
    bool available() const;

    // GPU 采样一次扫掠体(两 pass:min/max);失败返回 depth 为空(等价 range.w<=0)的 SweptDepth。
    SweptDepth sampleSweptDepth(const Tool& tool, const Posture& last,
                                const Posture& target, const TriDexelModel& model,
                                Dir dir, double k);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// 便捷入口:构造一次后端并采样。GPU 不可用时返回空 SweptDepth(range.w<=0)。
SweptDepth sampleSweptDepthGpu(const Tool& tool, const Posture& last,
                               const Posture& target, const TriDexelModel& model,
                               Dir dir, double k);

} // namespace camx::sim::gpu
