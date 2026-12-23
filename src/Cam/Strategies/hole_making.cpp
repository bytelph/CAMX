#include "Cam/Strategies/hole_making.h"

#include "Cam/CadAdapter/persistent_naming.h"
#include "Cam/CadAdapter/topology.h"
#include "Cam/Geometry/hole_detection.h"
#include "Cam/Strategies/path_writer.h"

#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>

#include <algorithm>
#include <cmath>
#include <limits>

namespace camx::cam {

namespace {

std::vector<TopoDS_Face> selectedFaces(const Operation& operation, const CadModel& model) {
    std::vector<TopoDS_Face> faces;
    if (operation.regions.empty())
        return faces;
    const MachiningRegion& region = operation.regions.front();
    const GeometrySelection* selections[3] = {&region.floors, &region.walls,
                                              &region.boundaries};
    for (const GeometrySelection* selection : selections) {
        for (const auto& ref : selection->selected) {
            if (ref.type != SubShapeType::Face)
                continue;
            const int index = resolveReference(model, ref);
            if (index >= 0 && index < static_cast<int>(model.faces.size()))
                faces.push_back(TopoDS::Face(model.faces[static_cast<std::size_t>(index)]));
        }
    }
    return faces;
}

std::vector<HoleFeature> orderNearest(std::vector<HoleFeature> holes) {
    std::vector<HoleFeature> ordered;
    ordered.reserve(holes.size());
    Vec2 current{0.0, 0.0};
    while (!holes.empty()) {
        std::size_t best = 0;
        double bestDistance = std::numeric_limits<double>::max();
        for (std::size_t i = 0; i < holes.size(); ++i) {
            const double dx = holes[i].centerAtTop.x - current.x;
            const double dy = holes[i].centerAtTop.y - current.y;
            const double d = dx * dx + dy * dy;
            if (d < bestDistance) {
                bestDistance = d;
                best = i;
            }
        }
        current = {holes[best].centerAtTop.x, holes[best].centerAtTop.y};
        ordered.push_back(holes[best]);
        holes.erase(holes.begin() + static_cast<std::ptrdiff_t>(best));
    }
    return ordered;
}

} // namespace

bool HoleMakingStrategy::supports(OperationType type) const {
    return type == OperationType::Drilling || type == OperationType::DeepDrilling;
}

StrategyResult HoleMakingStrategy::generate(const Operation& operation, const CadModel& model,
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

    std::vector<HoleFeature> holes;
    const std::vector<TopoDS_Face> faces = selectedFaces(operation, model);
    if (!faces.empty())
        holes = detectHolesInFaces(faces);
    if (holes.empty())
        holes = detectHoles(model.shape);
    if (holes.empty()) {
        validation.error(ErrorCode::GeometryNotFound, "没有识别到可加工的竖直孔");
        result.validation = validation;
        return result;
    }

    // 刀具直径与孔径不匹配只警告，由用户决定（P1 不做自动选刀）。
    bool diameterMismatch = false;
    for (const auto& hole : holes) {
        if (std::abs(hole.diameter - operation.tool.diameter) >
            std::max(0.2, 0.05 * hole.diameter))
            diameterMismatch = true;
    }
    if (diameterMismatch)
        validation.warning("部分孔的直径与刀具直径不匹配，请检查刀具选择");

    holes = orderNearest(std::move(holes));

    const double feed = operation.cutting.feedRate > 0.0 ? operation.cutting.feedRate : 200.0;
    const double peck = operation.params.peckDepth;
    const bool canned = operation.params.useCannedCycle;
    const DrillCycleType cycleType =
        (operation.type == OperationType::DeepDrilling || peck > 1e-9)
            ? DrillCycleType::Peck
            : (operation.params.dwell > 1e-9 ? DrillCycleType::Dwell : DrillCycleType::Drill);

    double firstTopZ = holes.front().topZ;
    const double safeZ = std::max(operation.params.safeZ, firstTopZ + 5.0);
    const double clearanceZ = std::max(operation.params.clearanceZ, safeZ + 5.0);

    PathWriter writer(operation, options);
    writer.rapidTo({holes.front().centerAtTop.x, holes.front().centerAtTop.y, clearanceZ});

    for (const auto& hole : holes) {
        const double x = hole.centerAtTop.x;
        const double y = hole.centerAtTop.y;
        const double rPlane = std::max(hole.topZ + 1.0, operation.params.safeZ);
        double depth = hole.bottomZ;
        if (operation.params.bottomZ < hole.topZ - 1e-6 &&
            operation.params.bottomZ >= hole.bottomZ - 1e-6)
            depth = operation.params.bottomZ;
        if (depth >= hole.topZ - 1e-6)
            depth = hole.topZ - std::max(1.0, operation.tool.diameter * 0.5);

        writer.rapidTo({x, y, clearanceZ});
        writer.rapidTo({x, y, rPlane});

        if (canned) {
            DrillCycle cycle;
            cycle.type = cycleType;
            cycle.position = {x, y, hole.topZ};
            cycle.axis = {0.0, 0.0, -1.0};
            cycle.rPlane = rPlane;
            cycle.depth = depth;
            cycle.peck = peck;
            cycle.dwell = operation.params.dwell;
            cycle.feed = feed;
            const int cycleIndex = writer.builder().addCycle(cycle);
            writer.builder().addCycleSegment(cycleIndex, {x, y, rPlane}, {x, y, depth},
                                             MotionType::Cutting, feed);
            writer.forcePosition({x, y, rPlane});
        } else if (peck > 1e-9) {
            double z = rPlane;
            while (z > depth + 1e-6) {
                z = std::max(depth, z - peck);
                writer.cutTo({x, y, z});
                if (z > depth + 1e-6) {
                    writer.retractTo({x, y, rPlane});
                }
            }
        } else {
            writer.cutTo({x, y, depth});
        }

        writer.retractTo({x, y, rPlane});
        writer.rapidTo({x, y, clearanceZ});
    }

    writer.retractTo({holes.back().centerAtTop.x, holes.back().centerAtTop.y, clearanceZ});
    return finalizeToolpath(operation, options, writer, validation);
}

} // namespace camx::cam
