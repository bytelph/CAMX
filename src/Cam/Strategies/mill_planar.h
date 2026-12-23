#pragma once

// 平面类工序：面铣（往复/单向/中间）、2D 轮廓、腔铣（方案 §7.2）。
//
// 面铣使用扫描线；腔铣使用轮廓平行（BRepOffsetAPI_MakeOffset 逐圈向内）；
// 2D 轮廓使用边界偏置，支持多 Z 分层。

#include "Cam/Strategies/strategy.h"

namespace camx::cam {

class MillPlanarStrategy final : public IOperationStrategy {
public:
    bool supports(OperationType type) const override;
    const char* name() const override { return "mill_planar"; }

    StrategyResult generate(const Operation& operation, const CadModel& model,
                            const StrategyOptions& options) const override;
};

} // namespace camx::cam
