#pragma once

// 孔加工：钻孔 / 深孔钻（方案 §7.5）。
//
// P1 支持竖直孔、G81/G82/G83/G84 固定循环；刀路中同时保留循环占位段，
// 便于视口显示与后处理选择是否输出固定循环。

#include "Cam/Strategies/strategy.h"

namespace camx::cam {

class HoleMakingStrategy final : public IOperationStrategy {
public:
    bool supports(OperationType type) const override;
    const char* name() const override { return "hole_making"; }

    StrategyResult generate(const Operation& operation, const CadModel& model,
                            const StrategyOptions& options) const override;
};

} // namespace camx::cam
