#pragma once

// 多运动段批处理(设计 §13 / 审计 #8)。
//
// 仅当相邻段「首尾相接 + 刀轴一致 + 刀尖路径共线」时合并:把这些段的离散位姿拼成
// 一个位姿集,用一次采样 + 一次事务布尔 + 一次 version 自增完成。减材是并集运算,
// 逐段应用与并集一次应用对最终 Tri-Dexel 等价(version 允许不同)。

#include "Sim/Dexel/dexel_grid.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Pipeline/motion_segment_processor.h"
#include "Sim/Pipeline/motion_segment_types.h"
#include "Sim/Tool/revolved_profile.h"
#include "Sim/Tool/tool_mesh.h"

#include <cstdint>
#include <string>
#include <vector>

namespace camx::sim {

struct SweepBatchSegment {
    ToolPose start;
    ToolPose end;
};

struct SweepBatchResult {
    bool merged = false;
    MotionSegmentResult result;
    std::string reason; // 未合并原因
};

class SweepBatch {
public:
    // 相邻段可合并条件:end→next start 位置差 ≤ joinEps、刀轴夹角 ≤ angleEps、
    // 两段刀尖位移方向夹角 ≤ angleEps(零位移段视为可合并)。
    static bool canMerge(const SweepBatchSegment& a, const SweepBatchSegment& b,
                         double joinEps = 1e-6, double angleEps = 1e-6);

    // 全部相邻段可合并时:逐段插值 → 去重接缝首点 → processPoses 一次。
    // 不满足则返回 merged=false(调用方逐段 process)。
    SweepBatchResult process(MotionSegmentProcessor& proc, TriDexelModel& model,
                             const ToolProfile& profile, const ToolMesh& tool,
                             const std::vector<SweepBatchSegment>& segments,
                             std::uint64_t firstSegmentId,
                             ChunkManager* chunks = nullptr);
};

} // namespace camx::sim
