#pragma once

// GPU 扫掠深度采样(技术方案 §6.5 / 论文 §4.2.1,Phase 2)。
// 与 CPU 参考采样器 SweepDepthSampler 使用同一份离散刀具网格 / 位姿 / ROI,输出相同
// 布局的 SweepDepthResult,便于逐像素对照(§17.2 GPU-vs-CPU 基准)。
//
// 结果中空射线集合表示该像素无覆盖;kNoDepth 仅作为 GPU 内部 float 纹理哨兵。
// 本路径按设计 §7 只用于已证明单区间的输入:每个覆盖像素至多产生一个区间。
//
// 实现:CPU 把每个位姿的刀具顶点预变换到世界坐标(双精度→float),合并为单一 VBO/IBO,
// 单次绘制 + 投影着色器(功能上等价于论文的 instanced rendering,instancing 留作 Phase 6
// 吞吐优化)。X/Y/Z 正交投影通过轴置换 uniform 实现;深度区间 [Bottom,Top] 用两次
// 深度测试(Bottom 取最小、Top 取负深度取最大)写入 GL_RG32F 颜色纹理的 R/G 通道。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Sweep/sweep_depth_result.h"
#include "Sim/Sweep/sweep_roi.h"
#include "Sim/Tool/tool_mesh.h"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace camx::sim {

// 异步扫掠提交结果:metadata + 区间缓冲 + PBO 槽位(§6.8 / Phase 6)。
// 提交后 GPU 异步回读到 PBO;complete() 等待 fence 并把读回的深度配对成区间。
struct SweepAsync {
    SweepDepthResult result;
    int pboSlot = -1;
};

// 性能统计(§16.3 / Phase 6)。
struct SweepGpuStats {
    std::size_t fboCreateCount = 0;  // FBO 池实际创建次数
    std::size_t fboAcquireCount = 0; // FBO 池 acquire 次数(复用率 = 1 - create/acquire)
    std::size_t fboCurrentBytes = 0; // FBO 池当前显存估算
    std::size_t submitCount = 0;     // 提交次数(每次上传 VBO/IBO,复用同一 GLuint/VAO)
};

class SweepGpuSampler {
public:
    // tol 用于把读回的 [bottom, top] 判定为有效区间(minIntervalLength)。
    // 创建 WGL 3.3 core 上下文;失败时 available()==false。
    explicit SweepGpuSampler(const GeometryTolerance& tol = {});
    ~SweepGpuSampler();

    SweepGpuSampler(const SweepGpuSampler&) = delete;
    SweepGpuSampler& operator=(const SweepGpuSampler&) = delete;

    // GPU 是否可用(上下文 + GL 3.3 函数均加载成功)。
    bool available() const;
    // 上下文/着色器失败原因(可用作诊断)。
    const std::string& error() const;

    // 与 SweepDepthSampler::sample 相同签名;GPU 不可用时返回空射线(无覆盖)结果。
    // 同步版本 = submit + complete(阻塞等待)。
    SweepDepthResult sample(DexelAxis axis, const DexelGrid& modelGrid, const Aabb& sweptAabb,
                            const ToolMesh& tool, const std::vector<ToolPose>& poses);

    // 异步提交:绘制 + PBO 回读 + fence,立即返回(§6.8 / 多运动段批处理)。
    // 返回的 result.rays 此时为空,complete() 后填充真实区间。
    SweepAsync submit(DexelAxis axis, const DexelGrid& modelGrid, const Aabb& sweptAabb,
                      const ToolMesh& tool, const std::vector<ToolPose>& poses);

    // 等待并取回异步结果;返回 false 表示超时 / 失败(此时 rays 保持为空)。
    bool complete(SweepAsync& async, std::uint64_t timeoutNanos = ~0ull);

    // 性能统计(§16.3)。
    SweepGpuStats stats() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace camx::sim
