#pragma once

// 工序类型目录（方案 §6.1：按 NX 类别分组）。
// 真正的策略工厂在 OCCT 层 Cam/Strategies/strategy.h 的 StrategyRegistry；
// 这里只维护与几何无关的类型元数据，供 UI、项目序列化和测试共用。

#include "Cam/Operation/operation.h"

#include <string>
#include <vector>

namespace camx::cam {

struct OperationTypeInfo {
    OperationType type;
    const char* name;
    const char* family;     // mill_planar / mill_contour / hole_making / mill_rotary / ...
    const char* displayName;
    bool requiresSolid = true;
};

const std::vector<OperationTypeInfo>& operationCatalogue();

const OperationTypeInfo* findOperationType(OperationType type);
const OperationTypeInfo* findOperationType(const std::string& name);

// 当前 M1/M2 已实现的策略（UI 应据此置灰未实现项）。
bool isOperationImplemented(OperationType type);

} // namespace camx::cam
