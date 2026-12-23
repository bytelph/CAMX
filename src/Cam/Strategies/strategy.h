#pragma once

// 工序策略接口（方案 §6.1）。
//
// 策略只负责「工序参数 + 模型 → CL 刀路」，不依赖 Qt、不直接产生 NC；
// 机床轴映射与后处理在 Kinematics/Postprocessor 中完成。

#include "Cam/CadAdapter/cad_model.h"
#include "Cam/Core/cam_error.h"
#include "Cam/Operation/operation.h"
#include "Cam/Toolpath/toolpath.h"

#include <string>

namespace camx::cam {

struct StrategyOptions {
    SamplingOptions sampling;
    double rapidFeed = 10000.0;   // mm/min
    double maxStep = 0.1;         // 轮廓离散最大步长 mm
};

struct StrategyResult {
    ValidationResult validation;
    ToolpathGroup group;

    bool ok() const { return validation.ok() && group.generated; }
};

class IOperationStrategy {
public:
    virtual ~IOperationStrategy() = default;

    virtual bool supports(OperationType type) const = 0;
    virtual const char* name() const = 0;

    virtual StrategyResult generate(const Operation& operation, const CadModel& model,
                                    const StrategyOptions& options) const = 0;
};

} // namespace camx::cam
