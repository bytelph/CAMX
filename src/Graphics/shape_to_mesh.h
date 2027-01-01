#pragma once

// OCCT TopoDS_Shape -> camx::sim::TriMesh（世界坐标，含 TopLoc 变换与面朝向修正）。
// 供 WebBridge（浏览器 WebGL2 视口）镜像导入模型；Qt-free。

#include "Sim/Common/sim_types.h"

#include <TopoDS_Shape.hxx>

namespace Mayo {

// 对 shape 三角化并导出三角形网格。deflection <= 0 时按包围盒对角线 * 0.001 自动取。
// 失败（空 shape / 无三角化 / OCCT 异常）返回 false 并清空 out。
bool triMeshFromShape(const TopoDS_Shape& shape, camx::sim::TriMesh& out,
                      double deflection = 0.0);

} // namespace Mayo
