#pragma once

// 刀具库（ToolLib）→ CAM 刀具定义的显式映射。
// 方案禁止策略直接依赖 UI 参数对象；ToolLib 是项目刀具库的领域模型，
// CAM 在这里做唯一一次转换，后续策略只认 ToolDefinition / CuttingParameters。

#include "Cam/Tool/tool_definition.h"
#include "ToolLib/tool_library.h"

#include <string>

namespace camx::cam {

ToolType toolTypeFromLibraryKind(const std::string& kind, const std::string& label);

ToolDefinition toolDefinitionFromLibrary(const camx::toollib::ToolParams& params,
                                         const std::string& kind,
                                         const std::string& fallbackId = {});

CuttingParameters cuttingParametersFromLibrary(const camx::toollib::ToolParams& params,
                                               const ToolDefinition& tool);

} // namespace camx::cam
