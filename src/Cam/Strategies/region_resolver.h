#pragma once

// 加工区域解析：GeometryReference → 运行期 OCCT 面 → 平面区域（方案 §3.3）。
//
// 选择优先级：floors → boundaries → walls；都没有时回退到模型最大的水平面。
// 之后策略再根据工序类型决定加工语义。

#include "Cam/CadAdapter/cad_model.h"
#include "Cam/Core/cam_types.h"
#include "Cam/Geometry/planar_region.h"
#include "Cam/Operation/operation.h"

#include <vector>

namespace camx::cam {

struct ResolvedRegions {
    std::vector<PlanarRegion> planar;
    bool fromSelection = false;
    bool fallback = false;
    std::string diagnostic;
};

// 解析工序的区域（当前取 operation.regions[0]）。
ResolvedRegions resolveOperationRegion(const Operation& operation, const CadModel& model,
                                       double maxStep = 0.1);

// 选择模型中最适合平面加工的水平面（按面积降序，优先 Z 较高的面）。
std::vector<PlanarRegion> horizontalPlanarRegions(const CadModel& model, double maxStep = 0.1);

// 仅从选择集合解析平面区域（不回落）。
std::vector<PlanarRegion> planarRegionsFromSelection(const GeometrySelection& selection,
                                                     const CadModel& model, double maxStep,
                                                     std::string* diagnostic = nullptr);

} // namespace camx::cam
