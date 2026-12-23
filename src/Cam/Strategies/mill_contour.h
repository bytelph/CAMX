#pragma once

// 等高加工：型腔铣粗加工 / 等高精加工（方案 §7.3）。
//
// 对模型按 Z 层求截面，偏置刀具半径后生成轮廓刀路。

#include "Cam/Strategies/strategy.h"

namespace camx::cam {

class MillContourStrategy final : public IOperationStrategy {
public:
    bool supports(OperationType type) const override;
    const char* name() const override { return "mill_contour"; }

    StrategyResult generate(const Operation& operation, const CadModel& model,
                            const StrategyOptions& options) const override;
};

} // namespace camx::cam
