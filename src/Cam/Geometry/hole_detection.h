#pragma once

// 孔特征识别（方案 §7.5）。
//
// P1 通过圆柱面 + 竖直轴线识别通孔/盲孔，提供给 hole_making 工序；
// 复杂孔（沉头/螺纹）后续再扩展语义。

#include "Cam/Core/cam_math.h"

#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>

#include <vector>

namespace camx::cam {

struct HoleFeature {
    Vec3 centerAtTop;          // 孔口中心（Z = topZ）
    Vec3 axis{0.0, 0.0, -1.0}; // 钻孔方向（朝下）
    double radius = 0.0;
    double diameter = 0.0;
    double topZ = 0.0;
    double bottomZ = 0.0;
    bool valid = false;
};

// 从整个模型识别竖直圆孔，按轴线/半径合并分段圆柱面。
std::vector<HoleFeature> detectHoles(const TopoDS_Shape& shape, double tolerance = 0.02);

// 从指定面集合识别（工序选择了孔面时使用）。
std::vector<HoleFeature> detectHolesInFaces(const std::vector<TopoDS_Face>& faces,
                                            double tolerance = 0.02);

} // namespace camx::cam
