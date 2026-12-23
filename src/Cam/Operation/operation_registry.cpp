#include "Cam/Operation/operation_registry.h"

namespace camx::cam {

const std::vector<OperationTypeInfo>& operationCatalogue() {
    static const std::vector<OperationTypeInfo> catalogue = {
        {OperationType::FaceMillingZigzag, "mill_planar.face_zigzag", "mill_planar", "面铣-往复", true},
        {OperationType::FaceMillingOneWay, "mill_planar.face_oneway", "mill_planar", "面铣-单向", true},
        {OperationType::FaceMillingCenter, "mill_planar.face_center", "mill_planar", "面铣-中间刀路", true},
        {OperationType::PlanarProfile, "mill_planar.profile", "mill_planar", "2D 平面轮廓", true},
        {OperationType::Pocket, "mill_planar.pocket", "mill_planar", "腔铣", true},
        {OperationType::ZLevelRoughing, "mill_contour.zlevel_roughing", "mill_contour", "型腔铣", true},
        {OperationType::ZLevelFinishing, "mill_contour.zlevel_finishing", "mill_contour", "等高精加工", true},
        {OperationType::Drilling, "hole_making.drill", "hole_making", "钻孔", true},
        {OperationType::DeepDrilling, "hole_making.deep_drill", "hole_making", "深孔钻", true},
        {OperationType::Custom, "custom", "custom", "自定义工序", false},
    };
    return catalogue;
}

const OperationTypeInfo* findOperationType(OperationType type) {
    for (const auto& info : operationCatalogue())
        if (info.type == type)
            return &info;
    return nullptr;
}

const OperationTypeInfo* findOperationType(const std::string& name) {
    for (const auto& info : operationCatalogue())
        if (name == info.name)
            return &info;
    return nullptr;
}

bool isOperationImplemented(OperationType type) {
    switch (type) {
    case OperationType::FaceMillingZigzag:
    case OperationType::FaceMillingOneWay:
    case OperationType::FaceMillingCenter:
    case OperationType::PlanarProfile:
    case OperationType::Pocket:
    case OperationType::ZLevelRoughing:
    case OperationType::ZLevelFinishing:
    case OperationType::Drilling:
    case OperationType::DeepDrilling:
        return true;
    case OperationType::Custom:
        return false;
    }
    return false;
}

} // namespace camx::cam
