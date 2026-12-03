#pragma once

// 扫掠采样 ROI(技术方案 §6.6):扫掠体 AABB 在某方向 Dexel 网格上的索引子区间,
// 以及深度归一化范围。CPU 参考采样器与 GPU 采样器共用同一 ROI,保证逐像素一致。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Sweep/dexel_projection.h"

#include <algorithm>
#include <cmath>

namespace camx::sim {

struct SweepRoi {
    DexelAxis axis = DexelAxis::Z;
    int u0 = 0, v0 = 0;     // ROI 在 Dexel 网格中的起始索引
    int width = 0, height = 0; // ROI 尺寸(像素/射线数)
    double uMin = 0.0, vMin = 0.0, du = 0.0, dv = 0.0; // 网格采样参数(与 modelGrid 一致)
    double depthMin = 0.0, depthMax = 0.0;             // 深度归一化范围(含余量)
};

// 由扫掠 AABB 在 modelGrid 上求 ROI(夹到网格边界,向外扩展 margin)。
SweepRoi computeSweepRoi(DexelAxis axis, const DexelGrid& modelGrid, const Aabb& sweptAabb,
                         double margin);

} // namespace camx::sim
