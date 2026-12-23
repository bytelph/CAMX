#include "Cam/Kinematics/three_axis.h"

#include <cmath>

namespace camx::cam {

ThreeAxisKinematics::ThreeAxisKinematics(MachineDefinition machine)
    : m_machine(std::move(machine)) {}

ToolPose ThreeAxisKinematics::forward(const MachineAxisPosition& axes) const {
    ToolPose pose;
    pose.tcpPosition = {axes.get("X", 0.0), axes.get("Y", 0.0), axes.get("Z", 0.0)};
    pose.toolAxis = {0, 0, 1};
    pose.orientation = Quat::identity();
    return pose;
}

IKResult ThreeAxisKinematics::inverse(const ToolPose& target,
                                      const MachineAxisPosition& seed) const {
    IKResult result;

    // 三轴机床无法改变刀轴方向；超出容差直接判不可达。
    const Vec3 axis = target.toolAxis.normalized();
    if (axis.z < 0.9999) {
        result.diagnostics.push_back("三轴机床要求刀轴平行于工件 +Z");
        return result;
    }
    if (!target.tcpPosition.isFinite()) {
        result.diagnostics.push_back("目标刀位含非法坐标");
        return result;
    }

    MachineAxisPosition pos;
    pos.set("X", target.tcpPosition.x);
    pos.set("Y", target.tcpPosition.y);
    pos.set("Z", target.tcpPosition.z);

    std::string diag;
    if (!axisValuesWithinLimits(m_machine, pos, &diag)) {
        result.diagnostics.push_back(diag);
        return result;
    }

    (void)seed;
    result.reachable = true;
    result.candidates.push_back(pos);
    return result;
}

} // namespace camx::cam
