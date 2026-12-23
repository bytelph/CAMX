#include "Cam/Strategies/region_resolver.h"

#include "Cam/CadAdapter/persistent_naming.h"
#include "Cam/CadAdapter/topology.h"

#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>

#include <algorithm>
#include <cmath>

namespace camx::cam {

namespace {

TopoDS_Face faceFromReference(const CadModel& model, const GeometryReference& reference) {
    if (reference.type != SubShapeType::Face)
        return {};
    const int index = resolveReference(model, reference);
    if (index < 0 || index >= static_cast<int>(model.faces.size()))
        return {};
    return TopoDS::Face(model.faces[static_cast<std::size_t>(index)]);
}

} // namespace

std::vector<PlanarRegion> planarRegionsFromSelection(const GeometrySelection& selection,
                                                     const CadModel& model, double maxStep,
                                                     std::string* diagnostic) {
    std::vector<PlanarRegion> out;
    bool sawFace = false;
    for (const auto& ref : selection.selected) {
        const TopoDS_Face face = faceFromReference(model, ref);
        if (face.IsNull())
            continue;
        sawFace = true;
        PlanarRegion region;
        if (extractPlanarRegion(face, region, maxStep))
            out.push_back(std::move(region));
    }
    if (!sawFace && diagnostic)
        *diagnostic = "选择中的几何引用无法解析（模型可能已变化）";
    else if (out.empty() && diagnostic)
        *diagnostic = "选择的几何不是可加工的平面";
    return out;
}

std::vector<PlanarRegion> horizontalPlanarRegions(const CadModel& model, double maxStep) {
    std::vector<PlanarRegion> out;
    for (const auto& faceShape : model.faces) {
        const TopoDS_Face face = TopoDS::Face(faceShape);
        if (!topology::horizontalFace(face))
            continue;
        PlanarRegion region;
        if (extractPlanarRegion(face, region, maxStep))
            out.push_back(std::move(region));
    }
    std::sort(out.begin(), out.end(), [](const PlanarRegion& a, const PlanarRegion& b) {
        if (std::abs(a.area - b.area) > 1e-3)
            return a.area > b.area;
        return a.frame.origin.z > b.frame.origin.z;
    });
    return out;
}

ResolvedRegions resolveOperationRegion(const Operation& operation, const CadModel& model,
                                       double maxStep) {
    ResolvedRegions resolved;
    if (!operation.regions.empty()) {
        const MachiningRegion& machining = operation.regions.front();
        std::string diagnostic;
        resolved.planar = planarRegionsFromSelection(machining.floors, model, maxStep,
                                                     &diagnostic);
        if (resolved.planar.empty())
            resolved.planar = planarRegionsFromSelection(machining.boundaries, model, maxStep,
                                                         &diagnostic);
        if (resolved.planar.empty())
            resolved.planar = planarRegionsFromSelection(machining.walls, model, maxStep,
                                                         &diagnostic);
        resolved.fromSelection = !resolved.planar.empty();
        if (!resolved.planar.empty())
            return resolved;
        if (!diagnostic.empty())
            resolved.diagnostic = diagnostic;
    }

    resolved.planar = horizontalPlanarRegions(model, maxStep);
    resolved.fallback = true;
    if (!resolved.planar.empty()) {
        // horizontalPlanarRegions 默认按面积降序。未选择加工面时，不同工序应落在不同的
        // 默认平面上，否则面铣会去加工面积最大的底面（工件底部），完全不是用户预期：
        //   面铣 → 工件顶面（Z 最高的水平面）
        //   腔铣 → 型腔底面（低于顶面的最高水平面）
        const auto highest = std::max_element(
            resolved.planar.begin(), resolved.planar.end(),
            [](const PlanarRegion& a, const PlanarRegion& b) {
                return a.frame.origin.z < b.frame.origin.z;
            });
        if (operation.type == OperationType::FaceMillingZigzag ||
            operation.type == OperationType::FaceMillingOneWay ||
            operation.type == OperationType::FaceMillingCenter) {
            if (highest != resolved.planar.begin())
                std::rotate(resolved.planar.begin(), highest, highest + 1);
        } else if (operation.type == OperationType::Pocket) {
            const double topZ = highest->frame.origin.z;
            auto below = resolved.planar.end();
            for (auto it = resolved.planar.begin(); it != resolved.planar.end(); ++it) {
                if (it->frame.origin.z < topZ - 1e-6 &&
                    (below == resolved.planar.end() ||
                     it->frame.origin.z > below->frame.origin.z)) {
                    below = it;
                }
            }
            if (below != resolved.planar.end() && below != resolved.planar.begin())
                std::rotate(resolved.planar.begin(), below, below + 1);
        }
    }
    if (resolved.planar.empty()) {
        resolved.diagnostic +=
            resolved.diagnostic.empty() ? "模型中没有可加工的水平平面" : "；且没有可加工的水平平面";
    } else if (resolved.diagnostic.empty()) {
        switch (operation.type) {
        case OperationType::FaceMillingZigzag:
        case OperationType::FaceMillingOneWay:
        case OperationType::FaceMillingCenter:
            resolved.diagnostic = "未选择加工区域，使用工件顶面（最高水平面）";
            break;
        case OperationType::Pocket:
            resolved.diagnostic = "未选择加工区域，使用型腔底面（低于顶面的最高水平面）";
            break;
        default:
            resolved.diagnostic = "未选择加工区域，使用模型中最大的水平面";
            break;
        }
    }
    return resolved;
}

} // namespace camx::cam
