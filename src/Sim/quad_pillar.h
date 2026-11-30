#pragma once

// 四棱柱表面重构(论文 2.4.1, Inui & Umezu[13])—— TriDexel 专用。
// 对单个方向的 Dexel 网格,取每个 2×2 相邻单元格的 4 条 Dexel 链(四棱柱),按层配对
// 生成顶面(+dir)与底面(-dir) cap 面片;不构建侧面——侧面由其余两向的 cap 面片互补
// (论文 2.4.1:避免为单个 Dexel 模型构建侧面面片的额外计算开销)。
//
// 三向各自重构后按「动态阈值」剔除:面片法向与采样方向夹角过大(接近垂直 / 坡度大)
// 的面片丢弃,由其余两向互补,避免垂直边缘扭曲(论文 3.2.2.4 / 2.4.1)。
// Qt-free / 无 OCCT / 无 OpenVDB。

#include "Sim/sim_types.h"
#include "Sim/tri_dexel.h"

#include <vector>

namespace camx::sim {

// 四棱柱重构结果:面片 + 每面片单位法向(与 mesh.triangles 对齐,每三角形一个)。
struct QuadPillarResult {
    TriMesh mesh;
    std::vector<Vec3> normals;
};

// 单方向四棱柱重构:生成该方向 Dexel 网格的顶面 + 底面 cap 面片(无侧面)。
QuadPillarResult quadPillar(const DexelArray& arr);

// 三向四棱柱 + 动态阈值(论文 2.4.1):对三个方向分别重构,丢弃法向与采样方向
// 夹角余弦 < cosThreshold 的面片(接近垂直 / 坡度大),其余两向互补。
// cosThreshold = cos(最大允许坡度角),默认 cos45° ≈ 0.7071。
TriMesh triDexelQuadPillar(const TriDexelModel& model,
                           double cosThreshold = 0.7071067811865476);

} // namespace camx::sim
