#pragma once

// 机床逆运动学 / RTCP 闭式求解(Qt-free / 无第三方依赖)。
// 入口:
//   solveRtcpBlock    —— 已知旋转轴指令 + 工件坐标目标刀尖,解线性轴(RTCP)
//   solveWorkpiecePose —— 已知工件坐标刀尖与刀轴,解旋转轴 + 线性轴
// 所有候选解均用 evaluateKinematics 正向验证后再返回。

#include "Sim/Machine/kinematics.h"

#include <string>
#include <vector>

namespace camx::sim {

struct WorkpiecePose {
    Vec3 tip;                          // 工件坐标刀尖
    Vec3 toolAxis{0, 0, 1};            // 工件坐标单位刀轴(从刀尖指向刀柄,同 ToolPose)
    bool hasHint = false;
    AxisValues rotationHint;           // 可选:显式转轴提示(如 C)
};

struct SolveOptions {
    double toolLength = 0.0;
    Vec3 workpieceOffset{0, 0, 0};
    AxisValues previous;               // 分支选择/奇异保持
    bool checkLimits = true;
};

struct SolveResult {
    bool ok = false;
    std::string error;
    std::vector<std::string> warnings;
    AxisValues axes;
};

SolveResult solveRtcpBlock(const MachineDefinition& def, const AxisValues& commandedRotary,
                           const Vec3& targetTipWp, const SolveOptions& opts);
// 已知旋转轴指令(模态轴值) + 工件坐标目标刀尖,解线性轴;支持全部铣削拓扑
// (Xyz/XyzC/XyzAC/XyzBC),用于普通 G 代码的工件坐标解释(不要求 G43.4)。
SolveResult solveLinearForTip(const MachineDefinition& def, const AxisValues& commandedRotary,
                              const Vec3& targetTipWp, const SolveOptions& opts);
SolveResult solveWorkpiecePose(const MachineDefinition& def, const WorkpiecePose& pose,
                               const SolveOptions& opts);

// 收集 axes 中超出机床配置限位的轴警告(不夹限制、不修改 axes)。
void appendAxisLimitWarnings(const MachineDefinition& def, const AxisValues& axes,
                             std::vector<std::string>& warnings);

} // namespace camx::sim
