#pragma once

// 机床轨迹构建(NC 模式):把 MachineNcProgram 的轴词块按轴坐标/RTCP 模态
// 解释并采样为轴值序列。Qt-free / 无第三方依赖。
//
// 约定:
//   - samples[0] 始终为初始样本(initialAxisValues(def), sourceBlock=0, progress=0);
//   - sourceBlock 为 program.blocks 中 1-based 块序号(不是源文件行号);
//   - 轴坐标模式:block.machineCoords(G53)或 !block.rtcp;
//   - RTCP 模式:block.rtcp && !block.machineCoords(首期支持 G17 圆弧,工件坐标离散);
//   - G53 不改变 inRtcp/tipModalWp 模态。

#include "Sim/Machine/kinematics.h"
#include "Sim/Machine/machine_definition.h"
#include "Sim/Machine/machine_nc.h"
#include "Sim/NC/nc_program.h"
#include "Sim/NC/tool_pose.h"

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace camx::sim {

struct MachineTrajectoryOptions {
    double maxLinearStepMm = 2.0;
    double maxAngularStepDeg = 1.0;
    ArcFlattenOptions arc;          // 来自 Sim/NC/nc_program.h
    double toolLength = 0.0;
    Vec3 workpieceOffset{0, 0, 0};
    bool checkLimits = true;
    std::map<int, double> assemblyLengths;
};

struct MachineTrajectorySample {
    AxisValues axes;
    std::uint32_t sourceBlock = 0;   // 1-based 块序号(0=初始样本)
    double segmentProgress = 0.0;
    bool cutting = true;
    int tool = 1;
    std::uint32_t line = 0;    // 块内进度, 1.0 表示块终点
};

struct MachineTrajectory {
    bool ok = false;
    std::string error;
    MachineTopology topology = MachineTopology::Unsupported;
    std::vector<MachineTrajectorySample> samples;
    std::vector<std::string> warnings;
};

MachineTrajectory buildTrajectoryFromNc(const MachineDefinition& def,
                                        const MachineNcProgram& program,
                                        const MachineTrajectoryOptions& opts);

// 位姿流入口:工件坐标刀尖 + 刀轴序列(如 CAM 刀路输出),按 opts 步长离散并逆解为轴值。
struct ToolpathPoseSample {
    ToolPose pose;                 // 工件坐标刀尖 + 刀轴
    bool hasAxisHint = false;
    AxisValues axisHint;           // 可选:显式转轴值(如 XYZ-C 的 C / 奇异点)
};

MachineTrajectory buildTrajectoryFromPoses(const MachineDefinition& def,
                                           const std::vector<ToolpathPoseSample>& poses,
                                           const MachineTrajectoryOptions& opts);

// 内置五轴示例刀路位姿(segments+1 个样本),适配 XYZ-AC 与 XYZ-BC。
std::vector<ToolpathPoseSample> makeDemoToolpathPoses(int segments = 60);

// 既有「五轴 S 件」演示刀路位姿(与 SimulationController 中的 S 件中心线一致)。
std::vector<ToolPose> makeFiveAxisSPoses(int segments = 60);

} // namespace camx::sim
