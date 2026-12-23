#pragma once

// 工序调度：按 OperationType 选择策略并生成 CL 刀路（方案 §6.1）。
//
// OperationManager 属于 OCCT 几何层（策略需要几何服务），核心数据模型仍在
// camx_cam_core 中。

#include "Cam/Strategies/strategy.h"

#include <memory>
#include <string>
#include <vector>

namespace camx::cam {

class OperationManager {
public:
    OperationManager();

    bool supports(OperationType type) const;
    std::vector<OperationType> supportedTypes() const;
    std::vector<std::string> strategyNames() const;

    StrategyResult generate(const Operation& operation, const CadModel& model,
                            const StrategyOptions& options = {}) const;

private:
    std::vector<std::unique_ptr<IOperationStrategy>> m_strategies;
};

} // namespace camx::cam
