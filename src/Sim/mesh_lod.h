#pragma once

// 网格 LOD(优化 #4 / 视口 LOD)—— 顶点聚类抽稀。
// 播放/拖动等「瞬态」显示用低模,暂停/单步/停驻用全模,降低渲染线程逐帧的
// OCCT Poly_Triangulation 上传成本(TriMesh → TopoDS_Face 是 O(顶点数+三角形数))。
// 纯显示优化:只作用于已重建的表面网格,**不改变布尔精度**(八叉树分辨率不变)。
// Qt-free / 无 OCCT,只依赖 Sim/sim_types.h 的 TriMesh/Vec3。

#include "Sim/sim_types.h"

namespace camx::sim {

// 把 mesh 的顶点量化到边长 clusterSize 的正交格点,同格顶点合并为形心,
// 退化三角形(≥2 顶点落入同一格)→ 丢弃。返回抽稀后的网格。
// - clusterSize <= 0 或输入为空 → 返回空网格。
// - 结果包围盒与输入在 clusterSize 容差内一致;连通性可能产生 T 接缝(仅显示用途)。
// - 工件网格坐标范围有限,聚类用「稠密网格」(O(n),无排序/哈希)实现,确定性:
//   同格形心按输入顶点顺序累加,输出顶点按线性扫序编号,同一输入逐位稳定。
TriMesh decimateMesh(const TriMesh& mesh, double clusterSize);

} // namespace camx::sim
