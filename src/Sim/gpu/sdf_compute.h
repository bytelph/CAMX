#pragma once

// GPU 精确距离场后端(论文 §3.3.2.1 步骤 3/4,计算着色器)。
// 对一批待计算点,用 OpenGL 计算着色器并行求「点到三角网格所有面片的最短无向距离」
// (式 3-9~3-13),Qt-free、OCCT-free,仅链接 OpenGL(Windows 上经隐藏窗口 + WGL 无头上下文)。
//
// 无可用 GL 上下文 / 驱动不支持计算着色器 / 编译失败时 available()==false,
// 调用方回退 CPU BVH(TriangleBvh::nearestDistance),二者语义一致(无向最短距离)。
// 注意:GPU 以 float 计算,CPU BVH 以 double 计算,量值存在 ~1e-6 相对误差,不保证逐位一致。

#include "Sim/sim_types.h"

#include <memory>
#include <vector>

namespace camx::sim::gpu {

class SdfComputeBackend {
public:
    SdfComputeBackend();
    ~SdfComputeBackend();
    SdfComputeBackend(const SdfComputeBackend&) = delete;
    SdfComputeBackend& operator=(const SdfComputeBackend&) = delete;
    SdfComputeBackend(SdfComputeBackend&&) noexcept;
    SdfComputeBackend& operator=(SdfComputeBackend&&) noexcept;

    // 是否成功创建 GL 上下文并编译计算着色器。
    bool available() const;

    // 计算每个点到网格所有三角面片的最短无向距离;失败/不可用返回空 vector。
    // points: 待计算点(任意数量);triangles: 每三角形 3 个顶点,size 为 3 的倍数。
    std::vector<float> computeDistances(const std::vector<Vec3>& points,
                                        const std::vector<Vec3>& triangles);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace camx::sim::gpu
