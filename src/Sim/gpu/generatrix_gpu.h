#pragma once

// TriDexel GPU 路线 —— 回转母线参数解析矫正 host 端(论文 4.2.2,M5.2)。
// 补齐 generatrix_shaders.h 缺失的 GL 宿主代码:隐藏窗口 + WGL 4.3 核心上下文,
// 编译计算着色器,SSBO 上传逆位姿矩阵 + 回转母线线段,glDispatchCompute 每个
// Dexel 射线一个工作项并行解析求交,回传最近/最远理想深度(已矫正)。
//
// 与 CPU 参考 sampleSweptDepthAnalytic 语义一致(同为解析矫正,非面片采样)。
// 无 GL 上下文 / 驱动不支持 4.3 核心上下文时 available()==false,调用方回退 CPU
// sampleSweptDepthAnalytic(生产路径不变)。Qt-free / 无 OCCT;仅链接 opengl32 + user32 + gdi32。

#include "Sim/tri_dexel_sweep.h"  // SweptDepth / Dir / Posture / Tool / TriDexelModel

#include <memory>

namespace camx::sim::gpu {

// 一次 GPU 解析采样全流程封装;backend 绑定调用线程的 GL 上下文。
class GeneratrixGpuBackend {
public:
    GeneratrixGpuBackend();
    ~GeneratrixGpuBackend();
    GeneratrixGpuBackend(const GeneratrixGpuBackend&) = delete;
    GeneratrixGpuBackend& operator=(const GeneratrixGpuBackend&) = delete;
    GeneratrixGpuBackend(GeneratrixGpuBackend&&) noexcept;
    GeneratrixGpuBackend& operator=(GeneratrixGpuBackend&&) noexcept;

    // 是否成功创建 GL 4.3 核心上下文并编译计算着色器程序。
    bool available() const;

    // GPU 解析采样一次扫掠体(每射线一工作项);失败返回 depth 为空(等价 range.w<=0)的 SweptDepth。
    SweptDepth sampleSweptDepth(const Tool& tool, const Posture& last,
                                const Posture& target, const TriDexelModel& model,
                                Dir dir, double k);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// 便捷入口:构造一次后端并采样。GPU 不可用时返回空 SweptDepth(range.w<=0)。
SweptDepth sampleSweptDepthAnalyticGpu(const Tool& tool, const Posture& last,
                                       const Posture& target, const TriDexelModel& model,
                                       Dir dir, double k);

} // namespace camx::sim::gpu
