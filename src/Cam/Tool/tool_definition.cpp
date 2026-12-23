#include "Cam/Tool/tool_definition.h"

// 预留实现文件：ToolDefinition / CuttingParameters 目前以 inline 工具函数为主，
// 后续若加入刀具几何（轮廓母线、接触点计算）在这里扩展。
namespace camx::cam {

double toolCuttingDiameter(const ToolDefinition& tool) {
    return tool.diameter;
}

} // namespace camx::cam
