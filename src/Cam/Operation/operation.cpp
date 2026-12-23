#include "Cam/Operation/operation.h"

#include <atomic>

namespace camx::cam {

std::string makeOperationId() {
    static std::atomic<std::uint64_t> counter{1};
    return "OP" + std::to_string(counter.fetch_add(1, std::memory_order_relaxed));
}

OperationParameters defaultOperationParameters(OperationType type) {
    OperationParameters p;
    p.stepdown = 1.0;
    p.safeZ = 10.0;
    p.clearanceZ = 20.0;
    switch (type) {
    case OperationType::FaceMillingZigzag:
        p.pattern = MillingPattern::Zigzag;
        p.stepdown = 1.0;
        break;
    case OperationType::FaceMillingOneWay:
        p.pattern = MillingPattern::OneWay;
        p.stepdown = 1.0;
        break;
    case OperationType::FaceMillingCenter:
        p.pattern = MillingPattern::Zigzag;
        p.stepdown = 1.0;
        break;
    case OperationType::PlanarProfile:
        p.pattern = MillingPattern::ContourParallel;
        p.stepdown = 2.0;
        p.includeHoles = true;
        break;
    case OperationType::Pocket:
        p.pattern = MillingPattern::ContourParallel;
        p.stepdown = 1.0;
        p.includeHoles = true;
        break;
    case OperationType::ZLevelRoughing:
        p.pattern = MillingPattern::ContourParallel;
        p.stepdown = 2.0;
        break;
    case OperationType::ZLevelFinishing:
        p.stepdown = 1.0;
        p.zTolerance = 0.01;
        break;
    case OperationType::Drilling:
        p.useCannedCycle = true;
        p.peckDepth = 0.0;
        break;
    case OperationType::DeepDrilling:
        p.useCannedCycle = true;
        p.peckDepth = 3.0;
        break;
    case OperationType::Custom:
        break;
    }
    return p;
}

} // namespace camx::cam
