#pragma once

// 显示网格毛坯/切削交线(rim)修顺器(Sim 层，Qt-free)。
//
// Tri-Dexel 统一边界重建的顶点位于 lattice 边/面上；当切削面与弯曲毛坯表面(如圆柱
// 侧壁)相交且交线不落在 lattice 平面上时，交线会沿网格单元呈 1 格台阶。本工具只做
// 显示侧后处理：找出显示网格中「原始毛坯面三角形」与「切削面三角形」之间的边，
// 沿这条已有边链对顶点做受约束的 Laplacian 修顺，并把每个顶点投影回原始毛坯曲面
// (最近点投影)上；不新增面、不改变拓扑，也不修改 Tri-Dexel 真值/导出网格。
//
// 相邻显示页在页边界上共享几何；调用方传入 frozenBounds(页世界 AABB)，工具会冻结
// 位于页边界上的顶点，保证各页独立修顺后边界顶点仍一致、不产生裂缝。

#include "Sim/Common/sim_types.h"

#include <cstddef>
#include <memory>

namespace camx::sim {

class StockSurfaceIndex;
class StockCutRimSmoother {
public:
    // 构造时从原始毛坯网格 stockMesh 建立曲面索引副本，不保留外部引用。
    explicit StockCutRimSmoother(const TriMesh& stockMesh);
    ~StockCutRimSmoother();
    std::shared_ptr<const StockSurfaceIndex> reference() const;
    StockCutRimSmoother(const StockCutRimSmoother&) = default;
    StockCutRimSmoother& operator=(const StockCutRimSmoother&) = default;

    // 就地修顺 mesh 中的毛坯/切削交线；返回发生移动的唯一顶点数。
    std::size_t smooth(TriMesh& mesh, const Aabb* frozenBounds = nullptr) const;

private:
    struct Impl;
    std::shared_ptr<const Impl> impl_;
};

} // namespace camx::sim
