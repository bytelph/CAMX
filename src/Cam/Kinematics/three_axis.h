#pragma once

// 三轴（XYZ）解析正逆解：刀轴恒为工件 +Z，IK 为单位映射 + 限位检查。
// 后处理与刀路验证的默认运动学。

#include "Cam/Kinematics/machine.h"

namespace camx::cam {

class ThreeAxisKinematics final : public IKinematicsSolver {
public:
    explicit ThreeAxisKinematics(MachineDefinition machine =
                                     MachineDefinition::threeAxisMill());

    ToolPose forward(const MachineAxisPosition& axes) const override;
    IKResult inverse(const ToolPose& target,
                     const MachineAxisPosition& seed) const override;

    const MachineDefinition& machine() const override { return m_machine; }

private:
    MachineDefinition m_machine;
};

} // namespace camx::cam
