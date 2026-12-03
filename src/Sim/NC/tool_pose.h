#pragma once

// 刀具位姿(技术方案 §5.1)。
// ToolLocal 约定:刀尖在原点,刀轴为 +Z(技术方案 §6.1);toolToWorld 把 ToolLocal 点
// 变换到工件局部坐标。由于刀具为回转体,绕刀轴自转角度不影响扫掠体,故位姿仅由
// 刀尖位置 + 刀轴方向确定。

#include "Sim/Common/mat4.h"

namespace camx::sim {

struct ToolPose {
    Vec3 tipPosition;   // 刀尖(ToolLocal 原点)在工件局部坐标
    Vec3 toolAxis;      // 单位刀轴方向(工件局部坐标)
    Mat4 toolToWorld;   // ToolLocal → 工件局部(先旋转 +Z→toolAxis,再平移到刀尖)
};

inline ToolPose makeToolPose(const Vec3& tip, const Vec3& toolAxis) {
    ToolPose p;
    p.tipPosition = tip;
    p.toolAxis = toolAxis.normalized();
    p.toolToWorld = Mat4::translation(tip) *
                    Mat4::rotation(Quat::fromTwoVectors({0, 0, 1}, p.toolAxis));
    return p;
}

} // namespace camx::sim
