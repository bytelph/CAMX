#pragma once

// 刀具位姿离散插值(技术方案 §5.2、§5.3)。
// 位置线性插值 + 姿态 SLERP(方案明确要求 SLERP,而非论文 B 的方向向量普通线性插值),
// 步数 N 由线性步长与角步长自适应决定。

#include "Sim/NC/tool_pose.h"

#include <vector>

namespace camx::sim {

struct InterpolationConfig {
    double maxLinearStep = 0.5;  // 最大线性步长(mm)
    double maxAngularStep = 0.03; // 最大角步长(弧度,约 1.7°)
};

// 按刀具最大半径与弦高容差选择线性/角度步长：
//   maxLinearStep = min(cap, sqrt(8·R·tol))，maxAngularStep = min(cap, tol/R)。
// 用于 5 轴/大刀具：长直线少插点、转角/姿态变化按弦高保证精度。
InterpolationConfig adaptiveInterpolationForTool(double maxToolRadius,
                                                 double chordTolerance,
                                                 double maxLinearCap = 8.0,
                                                 double maxAngularCap = 0.05);

// 离散位姿集合:含 N+1 个位姿(首尾均包含,对应离散参数 t = n/N)。
struct ToolPoseSet {
    std::vector<ToolPose> poses;
    int steps = 0; // N
};

class ToolPoseInterpolator {
public:
    static ToolPoseSet interpolate(const ToolPose& from, const ToolPose& to,
                                   const InterpolationConfig& cfg = {});
};

} // namespace camx::sim
