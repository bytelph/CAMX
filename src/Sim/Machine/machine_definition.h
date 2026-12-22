#pragma once

// 机床定义数据模型(Qt-free / 无第三方依赖)。
// 承载 .qmch 导入或内置拓扑预设生成的部件树、轴链接、校验与查询。

#include "Sim/Common/mat4.h"
#include "Sim/Common/sim_types.h"

#include <string>
#include <vector>

namespace camx::sim {

enum class MachineComponentType {
    Base,
    Linear,
    Rotary,
    Spindle,
    Tool,
    Workpiece,
    Attach,
    GangToolPost,
    Enclosure,
    Door,
    Other
};

enum class AxisRegister { None, X, Y, Z, A, B, C };

enum class DrawStyle { Shaded, Translucent };

struct MachineColor {
    float r = 0.7f;
    float g = 0.7f;
    float b = 0.7f;
};

struct AxisLink {
    char axisLetter = 0;          // 'X'/'Y'/'Z'（去符号）
    int axisSign = 1;
    Vec3 axisDir{0, 0, 1};        // 单位方向 = 基向量 * axisSign
    AxisRegister reg = AxisRegister::None;
    double minValue = -1e7;
    double maxValue = 1e7;
    double initValue = 0.0;
    double maxVelocity = 0.0;

    // |min| 或 |max| 不是 1e7 级哨兵值
    bool finiteLimits() const;
};

struct MachineMesh {
    std::string relativePath;
    Mat4 modelMatrix;
    bool visible = true;
    TriMesh mesh;
};

struct MachineComponent {
    std::string name;
    std::string subsystem;
    MachineComponentType type = MachineComponentType::Other;
    int parent = -1;
    Vec3 position{0, 0, 0};
    Vec3 rotationDeg{0, 0, 0};
    DrawStyle draw = DrawStyle::Shaded;
    AxisLink link;
    MachineColor appearance;
    std::vector<MachineMesh> meshes;
};

struct MachineIssue {
    bool isError = false;
    std::string message;
};

struct MachineValidation {
    std::vector<MachineIssue> issues;

    bool ok() const;        // 无 error
    bool hasErrors() const;
};

struct MachineDefinition {
    std::string name;
    std::string machineType;
    std::string sourcePath;
    std::vector<MachineComponent> components;

    // 未找到 -1，多个取首个
    int findByRegister(AxisRegister r) const;
    // attach 类型部件；否则转台链末端；否则根
    int findWorkpieceAttach() const;

    static MachineDefinition presetXyz();
    static MachineDefinition presetXyzC();
    static MachineDefinition presetXyzAC();
    static MachineDefinition presetXyzBC();
};

MachineValidation validateMachine(const MachineDefinition& def);

AxisRegister parseAxisRegister(const std::string& s);  // "X".."C"，空/未知→None
std::string axisRegisterName(AxisRegister r);
bool isRotaryRegister(AxisRegister r);

bool parseAxisLink(const std::string& axis, const std::string& registerName,
                   AxisLink& out, std::string* error = nullptr);

MachineComponentType parseComponentType(const std::string& qmchType);  // "base/linear/..."→枚举,未知→Other

} // namespace camx::sim
