#include "Cam/Tool/tool_bridge.h"

#include <algorithm>

namespace camx::cam {

ToolType toolTypeFromLibraryKind(const std::string& kind, const std::string& label) {
    if (kind == "ball" || label == "球头刀")
        return ToolType::BallEndMill;
    if (kind == "bull" || kind == "bullnose" || label == "牛鼻刀" || label == "圆鼻刀")
        return ToolType::BullNoseEndMill;
    if (kind == "drill" || label == "钻头")
        return ToolType::Drill;
    if (kind == "deepdrill" || kind == "deep_drill" || label == "深孔钻")
        return ToolType::DeepHoleDrill;
    if (kind == "tap" || label == "丝锥")
        return ToolType::Tap;
    if (kind == "threadmill" || kind == "thread_mill" || label == "螺纹铣刀")
        return ToolType::ThreadMill;
    if (kind == "taper" || kind == "tapered" || label == "锥度刀")
        return ToolType::TaperedEndMill;
    if (kind == "chamfer" || label == "倒角刀")
        return ToolType::ChamferTool;
    if (kind == "tslot" || kind == "t_slot" || label == "T 型刀")
        return ToolType::TSlotCutter;
    if (kind == "barrel" || label == "鼓形刀")
        return ToolType::BarrelCutter;
    if (kind == "lollipop" || label == "棒棒糖刀")
        return ToolType::LollipopCutter;
    return ToolType::FlatEndMill;
}

ToolDefinition toolDefinitionFromLibrary(const camx::toollib::ToolParams& p,
                                         const std::string& kind,
                                         const std::string& fallbackId) {
    ToolDefinition t;
    t.id = !p.id.empty() ? p.id : fallbackId;
    t.name = !p.name.empty() ? p.name : (p.spec.empty() ? "刀具" : p.spec);
    t.type = toolTypeFromLibraryKind(kind, p.name);
    t.diameter = std::max(0.0, p.D);
    t.cornerRadius = std::max(0.0, p.R);
    t.taperAngle = p.B * 0.5 * kPi / 180.0;   // ToolLib 的 B 为全锥角（度）
    t.cuttingLength = std::max(0.0, p.LC);
    t.fluteLength = std::max(0.0, p.LC);
    t.overallLength = std::max(0.0, p.LT);
    t.shankDiameter = p.DB > 0.0 ? p.DB : p.D;
    t.fluteCount = std::max(0, p.flutes);
    return t;
}

CuttingParameters cuttingParametersFromLibrary(const camx::toollib::ToolParams& p,
                                               const ToolDefinition& tool) {
    CuttingParameters c;
    c.spindleSpeed = std::max(0.0, p.speed);
    c.feedRate = std::max(0.0, p.feed);
    if (c.feedRate > 0.0 && c.spindleSpeed > 0.0 && tool.fluteCount > 0)
        c.feedPerTooth = c.feedRate / (c.spindleSpeed * tool.fluteCount);
    if (c.spindleSpeed > 0.0 && tool.diameter > 0.0)
        c.cuttingSpeed = kPi * tool.diameter * c.spindleSpeed / 1000.0;
    return c;
}

} // namespace camx::cam
