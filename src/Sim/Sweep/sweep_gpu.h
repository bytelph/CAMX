#pragma once

// GPU 扫掠深度采样(技术方案 §6.5 / 论文 §4.2.1,Phase 2)。
// 与 CPU 参考采样器 SweepDepthSampler 使用同一份离散刀具网格 / 位姿 / ROI,输出相同
// 布局的 SweepDepthResult,便于逐像素对照(§17.2 GPU-vs-CPU 基准)。
//
// 结果中空射线集合表示该像素无覆盖;kNoDepth 仅作为 GPU 内部 float 纹理哨兵。
// 本路径按设计 §7 只用于已证明单区间的输入:每个覆盖像素至多产生一个区间。
//
// 实现:刀具模板网格(ToolLocal)只上传一次;位姿矩阵按实例上传——GL 4.3+ 用 SSBO
// (Tool Pose SSBO),GL 3.3 用 instanced 顶点属性——并用 glDrawElementsInstanced 一次
// 绘制全部离散姿态(Phase 6 / 审计 #2、#8)。X/Y/Z 正交投影通过轴置换 uniform 实现;
// 深度区间 [Bottom,Top] 用两次深度测试(Bottom 取最小、Top 取负深度取最大)写入
// GL_RG32F 颜色纹理的 R/G 通道。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Sweep/sweep_depth_result.h"
#include "Sim/Sweep/sweep_roi.h"
#include "Sim/Tool/tool_mesh.h"

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace camx::sim {

// 提交元数据(设计 §7):随结果携带,供下游按运动段 / TriDexel 版本追踪与过期判定。
struct SweepSubmitInfo {
    std::uint64_t motionSegmentId = 0;
    std::uint64_t triDexelBaseVersion = 0;
};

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
    std::size_t submitCount = 0;     // 提交次数
    // Instanced rendering(Phase 6 / 审计 #2):模板顶点字节数与位姿数无关。
    std::size_t templateVertexBytes = 0; // 最近一次提交的模板顶点数据字节数
    std::size_t instanceCount = 0;       // 最近一次提交的实例数(= 位姿数)
    std::size_t drawCalls = 0;           // 最近一次提交的 draw call 数(Bottom/Top 两 pass)
    bool instanced = false;              // 是否走 instanced 路径
    bool ssboPath = false;               // 位姿缓冲是否使用 SSBO(4.3+);否则 instanced 属性
    std::string lastError;               // 最近一次 submit 失败原因(诊断)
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
                            const ToolMesh& tool, const std::vector<ToolPose>& poses,
                            const SweepSubmitInfo& info = {});

    // 异步提交:绘制 + PBO 回读 + fence,立即返回(§6.8 / 多运动段批处理)。
    // 返回的 result.rays 此时为空,complete() 后填充真实区间。
    SweepAsync submit(DexelAxis axis, const DexelGrid& modelGrid, const Aabb& sweptAabb,
                      const ToolMesh& tool, const std::vector<ToolPose>& poses,
                      const SweepSubmitInfo& info = {});

    // 等待并取回异步结果;返回 false 表示超时 / 失败(此时 rays 保持为空)。
    // 传入 currentTriDexelVersion 时做过期判定:与 result.triDexelBaseVersion 不一致则
    // 丢弃读回(rays 清空为 npix 个空列表)、追加 warning 并返回 false(设计 §7)。
    bool complete(SweepAsync& async, std::uint64_t timeoutNanos = ~0ull,
                  std::optional<std::uint64_t> currentTriDexelVersion = std::nullopt);

    // 性能统计(§16.3)。
    SweepGpuStats stats() const;

    // 批量上下文：窗口内只 makeCurrent 一次，连续 submit/complete 后 endBatch。
    // 非批量模式 submit/complete 仍各自 makeCurrent/doneCurrent。
    bool beginBatch();
    void endBatch();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace camx::sim
