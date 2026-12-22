#pragma once

// 机床正运动学与拓扑识别(Qt-free / 无第三方依赖)。
// 约定见 docs/superpowers/specs/2026-12-22-machine-simulation-design.md §3/§6.3-6.4:
//   W(comp) = W(parent) * T(Position) * R(Rotation I,J,K) * M_axis(q)
//   R = Rz(K) * Ry(J) * Rx(I) (度)
//   线性轴: T(axisDir * q);旋转轴: rotation(axisDir, q 度)
//   刀轴 +Z 从刀尖指向主轴/刀柄;刀尖 = toolFrame * (0,0,-toolLength)

#include "Sim/Common/mat4.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Machine/machine_definition.h"

#include <string>
#include <vector>

namespace camx::sim {

enum class MachineTopology { Xyz, XyzC, XyzAC, XyzBC, Unsupported };

struct AxisValues {
    double x = 0, y = 0, z = 0, a = 0, b = 0, c = 0;
    double& operator[](AxisRegister r);
    double operator[](AxisRegister r) const;
};

// 各 Register 取其部件 Link.InitValue(首个匹配部件)。
AxisValues initialAxisValues(const MachineDefinition& def);

// 由 Rotation I/J/K(度)构造旋转矩阵:R = Rz(K) * Ry(J) * Rx(I)。
Mat4 rotationFromIJK(const Vec3& deg);

struct KinematicsOptions {
    double toolLength = 0.0;
    Vec3 workpieceOffset{0, 0, 0};
};

struct KinematicsState {
    std::vector<Mat4> componentWorld; // 与 components 同序
    Mat4 toolFrame;                   // W(spindle) 或回退
    Vec3 toolTip;                     // toolFrame*(0,0,-toolLength)
    Vec3 toolAxis;                    // +Z(toolFrame) 单位向量
    Mat4 workpieceWorld;              // W(attach)*T(offset)
    Mat4 worldToWorkpiece() const;    // workpieceWorld.inverseRigid()
};

KinematicsState evaluateKinematics(const MachineDefinition& def, const AxisValues& axes,
                                   const KinematicsOptions& opts = {});

MachineTopology classifyTopology(const MachineDefinition& def);
std::string toString(MachineTopology t);

} // namespace camx::sim
