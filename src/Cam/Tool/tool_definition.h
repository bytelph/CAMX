#pragma once

// 刀具与切削参数（方案 §4）。
//
// 刀具定义（ToolDefinition）保存几何/切削属性；装配（ToolAssemblyInfo）描述刀具号、
// 夹持长度与刀柄装配。真正的刀具库领域模型在 src/ToolLib，CAM 通过
// Cam/Tool/tool_bridge.h 显式映射，避免复制两套刀具数据。

#include "Cam/Core/cam_error.h"
#include "Cam/Core/cam_types.h"

#include <string>

namespace camx::cam {

enum class ToolType {
    FlatEndMill,
    BallEndMill,
    BullNoseEndMill,
    TaperedEndMill,
    LollipopCutter,
    BarrelCutter,
    TSlotCutter,
    ChamferTool,
    Drill,
    DeepHoleDrill,
    Reamer,
    BoringTool,
    Tap,
    ThreadMill,
    BackChamferTool,
    CustomTool
};

inline const char* toolTypeName(ToolType t) {
    switch (t) {
    case ToolType::FlatEndMill: return "flat_end_mill";
    case ToolType::BallEndMill: return "ball_end_mill";
    case ToolType::BullNoseEndMill: return "bull_nose_end_mill";
    case ToolType::TaperedEndMill: return "tapered_end_mill";
    case ToolType::LollipopCutter: return "lollipop_cutter";
    case ToolType::BarrelCutter: return "barrel_cutter";
    case ToolType::TSlotCutter: return "t_slot_cutter";
    case ToolType::ChamferTool: return "chamfer_tool";
    case ToolType::Drill: return "drill";
    case ToolType::DeepHoleDrill: return "deep_hole_drill";
    case ToolType::Reamer: return "reamer";
    case ToolType::BoringTool: return "boring_tool";
    case ToolType::Tap: return "tap";
    case ToolType::ThreadMill: return "thread_mill";
    case ToolType::BackChamferTool: return "back_chamfer_tool";
    case ToolType::CustomTool: return "custom_tool";
    }
    return "custom_tool";
}

inline ToolType toolTypeFromName(const std::string& name, ToolType fallback = ToolType::FlatEndMill) {
    if (name == "flat_end_mill") return ToolType::FlatEndMill;
    if (name == "ball_end_mill") return ToolType::BallEndMill;
    if (name == "bull_nose_end_mill") return ToolType::BullNoseEndMill;
    if (name == "tapered_end_mill") return ToolType::TaperedEndMill;
    if (name == "lollipop_cutter") return ToolType::LollipopCutter;
    if (name == "barrel_cutter") return ToolType::BarrelCutter;
    if (name == "t_slot_cutter") return ToolType::TSlotCutter;
    if (name == "chamfer_tool") return ToolType::ChamferTool;
    if (name == "drill") return ToolType::Drill;
    if (name == "deep_hole_drill") return ToolType::DeepHoleDrill;
    if (name == "reamer") return ToolType::Reamer;
    if (name == "boring_tool") return ToolType::BoringTool;
    if (name == "tap") return ToolType::Tap;
    if (name == "thread_mill") return ToolType::ThreadMill;
    if (name == "back_chamfer_tool") return ToolType::BackChamferTool;
    if (name == "custom_tool") return ToolType::CustomTool;
    return fallback;
}

struct ToolDefinition {
    ToolId id;
    std::string name;
    ToolType type = ToolType::FlatEndMill;

    double diameter = 0.0;        // mm
    double cornerRadius = 0.0;    // 牛鼻/圆角刀
    double taperAngle = 0.0;      // rad

    double cuttingLength = 0.0;   // mm
    double fluteLength = 0.0;     // mm
    double overallLength = 0.0;   // mm
    double shankDiameter = 0.0;   // mm
    int fluteCount = 0;

    double maxSpindleSpeed = 0.0; // rpm

    double radius() const { return 0.5 * diameter; }
    double effectiveRadius() const {
        return 0.5 * (diameter > 0.0 ? diameter : shankDiameter);
    }
    bool isDrillingTool() const {
        return type == ToolType::Drill || type == ToolType::DeepHoleDrill ||
               type == ToolType::Reamer || type == ToolType::BoringTool ||
               type == ToolType::Tap || type == ToolType::ThreadMill ||
               type == ToolType::BackChamferTool;
    }
    bool isMillingTool() const { return !isDrillingTool(); }
};

inline ValidationResult validateTool(const ToolDefinition& tool) {
    ValidationResult r;
    if (tool.diameter <= 0.0)
        r.error(ErrorCode::ToolInvalid, "刀具直径必须大于 0");
    if (tool.type == ToolType::BullNoseEndMill &&
        (tool.cornerRadius < 0.0 || tool.cornerRadius > 0.5 * tool.diameter + 1e-9))
        r.error(ErrorCode::ToolInvalid, "牛鼻刀圆角半径必须在 [0, D/2] 内");
    if (tool.type == ToolType::BallEndMill && tool.cornerRadius <= 0.0)
        r.warning("球头刀未设置圆角半径，按 D/2 处理");
    if (tool.fluteCount < 0)
        r.error(ErrorCode::ToolInvalid, "刀齿数不能为负");
    if (tool.cuttingLength < 0.0 || tool.overallLength < 0.0)
        r.error(ErrorCode::ToolInvalid, "刀具长度不能为负");
    return r;
}

struct ToolAssemblyInfo {
    ToolId toolId;
    double gaugeLength = 0.0;   // 量规长度（刀尖到夹持面）
    double totalLength = 0.0;
    std::string holderKind;     // 与 ToolLib 的 holderKind 对应
};

// 公共切削参数（方案 §4.2）。
struct CuttingParameters {
    double cuttingSpeed = 0.0;      // m/min
    double spindleSpeed = 0.0;      // rpm
    double feedRate = 0.0;          // mm/min
    double feedPerTooth = 0.0;      // mm/tooth

    double axialDepth = 0.0;        // mm
    double radialWidth = 0.0;       // mm

    double stockAllowanceXY = 0.0;  // mm
    double stockAllowanceZ = 0.0;   // mm
    double tolerance = 0.01;        // mm
    double safeDistance = 5.0;      // mm

    bool climbMilling = true;
};

struct PocketParameters {
    CuttingParameters cutting;
    double stepover = 0.0;
    double maximumStepDown = 0.0;
    bool useHelicalEntry = true;
    bool useAdaptiveClearing = false;
};

// 常用派生量：若用户只给了切削速度/每齿进给，补全转速和进给。
inline void completeFeeds(ToolDefinition& tool, CuttingParameters& cutting) {
    if (cutting.spindleSpeed <= 0.0 && cutting.cuttingSpeed > 0.0 && tool.diameter > 0.0)
        cutting.spindleSpeed = cutting.cuttingSpeed * 1000.0 / (kPi * tool.diameter);
    if (cutting.feedRate <= 0.0 && cutting.spindleSpeed > 0.0 && cutting.feedPerTooth > 0.0 &&
        tool.fluteCount > 0) {
        cutting.feedRate = cutting.feedPerTooth * cutting.spindleSpeed * tool.fluteCount;
    }
    if (cutting.feedRate <= 0.0)
        cutting.feedRate = 300.0;   // 兜底，保证刀路可执行
    if (cutting.spindleSpeed <= 0.0)
        cutting.spindleSpeed = 3000.0;
    if (tool.maxSpindleSpeed > 0.0 && cutting.spindleSpeed > tool.maxSpindleSpeed)
        cutting.spindleSpeed = tool.maxSpindleSpeed;
}

} // namespace camx::cam
