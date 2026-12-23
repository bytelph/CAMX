#include "Cam/Operation/operation_manager.h"

#include "Cam/Strategies/hole_making.h"
#include "Cam/Strategies/mill_contour.h"
#include "Cam/Strategies/mill_planar.h"

#include <algorithm>

namespace camx::cam {

OperationManager::OperationManager() {
    m_strategies.emplace_back(std::make_unique<MillPlanarStrategy>());
    m_strategies.emplace_back(std::make_unique<MillContourStrategy>());
    m_strategies.emplace_back(std::make_unique<HoleMakingStrategy>());
}

bool OperationManager::supports(OperationType type) const {
    for (const auto& strategy : m_strategies)
        if (strategy->supports(type))
            return true;
    return false;
}

std::vector<OperationType> OperationManager::supportedTypes() const {
    std::vector<OperationType> types;
    for (const auto& strategy : m_strategies) {
        const OperationType all[] = {
            OperationType::FaceMillingZigzag,  OperationType::FaceMillingOneWay,
            OperationType::FaceMillingCenter,  OperationType::PlanarProfile,
            OperationType::Pocket,             OperationType::ZLevelRoughing,
            OperationType::ZLevelFinishing,    OperationType::Drilling,
            OperationType::DeepDrilling,       OperationType::Custom};
        for (OperationType type : all)
            if (strategy->supports(type) &&
                std::find(types.begin(), types.end(), type) == types.end())
                types.push_back(type);
    }
    return types;
}

std::vector<std::string> OperationManager::strategyNames() const {
    std::vector<std::string> names;
    for (const auto& strategy : m_strategies)
        names.push_back(strategy->name());
    return names;
}

StrategyResult OperationManager::generate(const Operation& operation, const CadModel& model,
                                          const StrategyOptions& options) const {
    StrategyResult result;
    const IOperationStrategy* chosen = nullptr;
    for (const auto& strategy : m_strategies) {
        if (strategy->supports(operation.type)) {
            chosen = strategy.get();
            break;
        }
    }
    if (!chosen) {
        result.validation.error(
            ErrorCode::NotSupported,
            std::string("没有可用的工序策略：") + operationTypeName(operation.type));
        return result;
    }

    result = chosen->generate(operation, model, options);

    // 通用输入校验（刀具参数）放在策略结果之前，便于 UI 一次显示全部问题。
    const ValidationResult toolValidation = validateTool(operation.tool);
    if (!toolValidation.messages.empty())
        result.validation.messages.insert(result.validation.messages.begin(),
                                          toolValidation.messages.begin(),
                                          toolValidation.messages.end());
    return result;
}

} // namespace camx::cam
