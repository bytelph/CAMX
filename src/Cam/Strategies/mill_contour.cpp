#include "Cam/Strategies/mill_contour.h"

#include "Cam/CadAdapter/topology.h"
#include "Cam/Geometry/planar_ops.h"
#include "Cam/Geometry/zlevel.h"
#include "Cam/Strategies/contour_emit.h"
#include "Cam/Strategies/path_writer.h"

#include <algorithm>
#include <cmath>

namespace camx::cam {

namespace {

Frame zFrame(double z) {
    Frame frame;
    frame.origin = {0.0, 0.0, z};
    frame.xAxis = {1.0, 0.0, 0.0};
    frame.yAxis = {0.0, 1.0, 0.0};
    frame.zAxis = {0.0, 0.0, 1.0};
    return frame;
}

} // namespace

bool MillContourStrategy::supports(OperationType type) const {
    return type == OperationType::ZLevelRoughing || type == OperationType::ZLevelFinishing;
}

StrategyResult MillContourStrategy::generate(const Operation& operation, const CadModel& model,
                                             const StrategyOptions& options) const {
    StrategyResult result;
    ValidationResult validation;
    if (model.empty()) {
        validation.error(ErrorCode::EmptyGeometry, "模型为空");
        result.validation = validation;
        return result;
    }
    if (operation.tool.diameter <= 0.0) {
        validation.error(ErrorCode::ToolInvalid, "刀具直径必须大于 0");
        result.validation = validation;
        return result;
    }

    Vec3 lo, hi;
    if (!topology::shapeBounds(model.shape, lo, hi)) {
        validation.error(ErrorCode::EmptyGeometry, "模型包围盒为空");
        result.validation = validation;
        return result;
    }

    double topZ = hi.z;
    double bottomZ = lo.z;
    if (operation.params.topZ != 0.0 || operation.params.bottomZ != 0.0) {
        if (operation.params.topZ != 0.0)
            topZ = operation.params.topZ;
        if (operation.params.bottomZ != 0.0)
            bottomZ = operation.params.bottomZ;
    }
    if (!operation.regions.empty() && operation.params.useRegionLevels) {
        const MachiningRegion& machining = operation.regions.front();
        if (machining.topLevel > machining.bottomLevel + 1e-6) {
            topZ = machining.topLevel;
            bottomZ = machining.bottomLevel;
        }
    }
    if (!(topZ > bottomZ)) {
        validation.error(ErrorCode::ParameterInvalid, "等高加工顶面必须高于底面");
        result.validation = validation;
        return result;
    }

    const double stepdown = operation.params.stepdown > 1e-9 ? operation.params.stepdown : 1.0;
    const std::vector<double> levels = zLevels(topZ, bottomZ, stepdown);
    if (levels.empty()) {
        validation.error(ErrorCode::ParameterInvalid, "无法生成 Z 层");
        result.validation = validation;
        return result;
    }

    const double safeZ = std::max(operation.params.safeZ, topZ + 5.0);
    const double clearanceZ = std::max(operation.params.clearanceZ, safeZ + 5.0);
    const double delta = operation.tool.effectiveRadius() +
                         operation.params.stockAllowanceXY;

    PathWriter writer(operation, options);
    writer.rapidTo({0.0, 0.0, clearanceZ});

    bool produced = false;
    int emptyLevels = 0;
    for (double z : levels) {
        std::vector<std::vector<Vec2>> sectionLoops;
        if (!sectionAtZ(model.shape, z, sectionLoops, options.maxStep)) {
            ++emptyLevels;
            continue;
        }
        const Frame frame = zFrame(z);

        std::vector<std::vector<Vec2>> toolLoops;
        if (!growLoops(frame, sectionLoops, delta, toolLoops, options.maxStep)) {
            // 截面不是可闭合偏置的环（开放边界等）：退化为原始截面。
            toolLoops = sectionLoops;
            validation.warning("Z=" + std::to_string(z) +
                               " 截面偏置失败，按原始截面生成（未补偿刀具半径）");
        }
        emitContourPass(writer, frame, toolLoops, z, safeZ);
        produced = true;
    }

    if (!produced) {
        validation.error(ErrorCode::PathEmpty, "所有 Z 层都没有截面或无法生成刀路");
        result.validation = validation;
        return result;
    }
    if (emptyLevels > 0)
        validation.warning("有 " + std::to_string(emptyLevels) + " 个 Z 层没有截面");

    writer.retractTo({writer.current().x, writer.current().y, clearanceZ});
    return finalizeToolpath(operation, options, writer, validation);
}

} // namespace camx::cam
