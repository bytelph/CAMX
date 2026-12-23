/****************************************************************************
** CAMX — TriMesh → OCCT 形状桥接
** 把仿真内核(Sim)重建出的三角网格转换为 OCCT 形状,供 AIS 视口显示 / STL 导出 /
** 无头批处理复用。纯数据转换:不依赖 Qt、不依赖 camx_sim(仅含 header-only 的 Sim 类型)。
****************************************************************************/

#pragma once

#include "Sim/Common/sim_types.h"

#include <TopoDS_Shape.hxx>

namespace Mayo {

// 把 TriMesh 转换为 OCCT 形状:单一 TopoDS_Face,其上挂 Poly_Triangulation。
// 顶点/三角形一一对应(OCCT 节点/三角形为 1 基索引,内部转换)。
// 空网格返回空形状(IsNull() == true)。
TopoDS_Shape shapeFromTriMesh(const camx::sim::TriMesh& mesh);

} // namespace Mayo
