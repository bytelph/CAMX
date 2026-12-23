#pragma once

// 机床模型与正逆运动学接口（方案 §10）。
//
// 运动学是 CL（工件坐标 TCP/刀轴）与机床轴坐标之间的唯一转换层：
// 策略/后处理不得把机床轴坐标当作通用 CL 刀位，也不得把工件 CL 点直接写成 NC XYZABC。

#include "Cam/Core/cam_types.h"
#include "Cam/Toolpath/toolpath.h"

#include <string>
#include <unordered_map>
#include <vector>

namespace camx::cam {

enum class AxisKind { Linear, Rotary };

struct MachineAxis {
    std::string name;                 // "X" / "A" ...
    AxisKind kind = AxisKind::Linear;

    Vec3 axisDirection{0, 0, 1};
    Vec3 pivotPoint{0, 0, 0};

    double minimum = -1e9;
    double maximum = 1e9;
    double maxVelocity = 0.0;
    double maxAcceleration = 0.0;
};

// 机床结构类型。当前完整实现 3 轴；其余类型保留接口与模型，逆解逐步接入。
enum class MachineType {
    ThreeAxis,
    FourAxis,          // XYZ + 单旋转轴
    TableTableAC,      // XYZ + A/C 双转台
    TableTableBC,      // XYZ + B/C 双转台
    HeadTable,         // 摆头 + 转台
    Custom
};

inline const char* machineTypeName(MachineType t) {
    switch (t) {
    case MachineType::ThreeAxis: return "three_axis";
    case MachineType::FourAxis: return "four_axis";
    case MachineType::TableTableAC: return "table_table_ac";
    case MachineType::TableTableBC: return "table_table_bc";
    case MachineType::HeadTable: return "head_table";
    case MachineType::Custom: return "custom";
    }
    return "custom";
}

struct MachineDefinition {
    MachineId id;
    std::string name;
    MachineType type = MachineType::ThreeAxis;
    std::vector<MachineAxis> axes;

    // 机床零点 / 工件安装偏置（工件坐标系到机床坐标系的固定变换）。
    Frame workOffset;

    // 旋转轴组合的枢轴点（双转台共用）。
    Vec3 rotaryPivot;

    // 快速移动速度（mm/min），用于后处理与刀路时间估算。
    double rapidFeed = 10000.0;

    const MachineAxis* axis(const std::string& name) const {
        for (const auto& a : axes)
            if (a.name == name)
                return &a;
        return nullptr;
    }

    static MachineDefinition threeAxisMill();
};

struct MachineAxisPosition {
    std::unordered_map<std::string, double> values;

    double get(const std::string& name, double fallback = 0.0) const {
        const auto it = values.find(name);
        return it != values.end() ? it->second : fallback;
    }
    void set(const std::string& name, double value) { values[name] = value; }
};

struct IKResult {
    bool reachable = false;
    std::vector<MachineAxisPosition> candidates;
    std::vector<std::string> diagnostics;
};

class IKinematicsSolver {
public:
    virtual ~IKinematicsSolver() = default;

    virtual ToolPose forward(const MachineAxisPosition& axes) const = 0;

    // 逆解只负责「计算候选解」；连续可执行解的选择见 selectContinuousSolution。
    virtual IKResult inverse(const ToolPose& target,
                             const MachineAxisPosition& seed) const = 0;

    virtual const MachineDefinition& machine() const = 0;
};

// 候选解选择（方案 §10.2）：轴限位、与上一解连续性、旋转轴回绕、运动代价。
struct SolutionSelectionOptions {
    double continuityWeight = 1.0;
    double rotaryWrapPenalty = 100.0;
    double travelWeight = 0.01;
};

struct SolutionSelection {
    bool valid = false;
    MachineAxisPosition position;
    double cost = 0.0;
    std::string reason;
};

SolutionSelection selectContinuousSolution(const MachineDefinition& machine,
                                           const IKResult& ik,
                                           const MachineAxisPosition& previous,
                                           const SolutionSelectionOptions& options = {});

bool axisValuesWithinLimits(const MachineDefinition& machine, const MachineAxisPosition& pos,
                            std::string* diagnostic = nullptr);

} // namespace camx::cam
