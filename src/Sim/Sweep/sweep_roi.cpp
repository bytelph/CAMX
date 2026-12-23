#include "Sim/Sweep/sweep_roi.h"

namespace camx::sim {

SweepRoi computeSweepRoi(DexelAxis axis, const DexelGrid& modelGrid, const Aabb& sweptAabb,
                         double margin) {
    const AxisProjection pr = axisProjection(axis);
    SweepRoi r;
    r.axis = axis;
    r.uMin = modelGrid.uMin;
    r.vMin = modelGrid.vMin;
    r.du = modelGrid.du;
    r.dv = modelGrid.dv;

    const double uLo = worldComp(sweptAabb.min, pr.uAxis) - margin;
    const double uHi = worldComp(sweptAabb.max, pr.uAxis) + margin;
    const double vLo = worldComp(sweptAabb.min, pr.vAxis) - margin;
    const double vHi = worldComp(sweptAabb.max, pr.vAxis) + margin;

    int u0 = static_cast<int>(std::floor((uLo - modelGrid.uMin) / modelGrid.du));
    int u1 = static_cast<int>(std::ceil((uHi - modelGrid.uMin) / modelGrid.du));
    int v0 = static_cast<int>(std::floor((vLo - modelGrid.vMin) / modelGrid.dv));
    int v1 = static_cast<int>(std::ceil((vHi - modelGrid.vMin) / modelGrid.dv));

    u0 = std::max(0, u0);
    u1 = std::min(modelGrid.uCount - 1, u1);
    v0 = std::max(0, v0);
    v1 = std::min(modelGrid.vCount - 1, v1);
    // 扫掠 AABB 完全在网格上界之外时 u1/v1 可能小于 u0/v0；把起点收回到最后一个
    // 合法索引，保证空 ROI 的 u0/v0 仍在 [0,count) 内（height/width 为 0）。
    if (modelGrid.uCount > 0)
        u0 = std::min(u0, modelGrid.uCount - 1);
    if (modelGrid.vCount > 0)
        v0 = std::min(v0, modelGrid.vCount - 1);

    r.u0 = u0;
    r.v0 = v0;
    r.width = (u1 >= u0) ? (u1 - u0 + 1) : 0;
    r.height = (v1 >= v0) ? (v1 - v0 + 1) : 0;

    const double dLo = worldComp(sweptAabb.min, pr.depthAxis);
    const double dHi = worldComp(sweptAabb.max, pr.depthAxis);
    const double ext = std::max(dHi - dLo, 1e-6);
    r.depthMin = dLo - ext * 0.05;
    r.depthMax = dHi + ext * 0.05;
    return r;
}

} // namespace camx::sim
