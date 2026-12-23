#pragma once

// Z 层截面（等高加工，方案 §7.3）。
//
// 用 BRepAlgoAPI_Section 求模型与水平面的交线，并按环输出 2D 折线（XY 平面，
// 原点在 (0,0,z)）。后续由策略偏置刀具半径得到刀心轨迹。

#include "Cam/Core/cam_math.h"
#include "Cam/CadAdapter/cad_model.h"

#include <vector>

namespace camx::cam {

// 返回 false 表示截面失败或该层没有交线。
bool sectionAtZ(const TopoDS_Shape& shape, double z, std::vector<std::vector<Vec2>>& loops,
                double maxStep = 0.1);

// 计算一组 Z 层；空层被跳过。
std::vector<double> zLevels(double topZ, double bottomZ, double stepdown);

} // namespace camx::cam
