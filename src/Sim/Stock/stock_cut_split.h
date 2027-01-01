#pragma once

// 毛坯 / 切削面三角形拆分（Qt-free / OCCT-free，Sim 内核）。
// 供 Qt 渲染器与 WebBridge 共用，保证两边毛坯配色判定一致：
//   - 三顶点都落在初始毛坯 AABB 的某个面平面上（±eps）-> 毛坯面（stock）；
//   - 否则若提供了原始毛坯曲面索引且三顶点均 onSurface -> 毛坯面；
//   - 其余 -> 切削面（cut）。

#include "Sim/Common/sim_types.h"
#include "Sim/Stock/stock_surface_index.h"

#include <array>
#include <cstdint>
#include <vector>

namespace camx::sim {

struct StockCutSplit {
    std::vector<std::array<std::uint32_t, 3>> stock;
    std::vector<std::array<std::uint32_t, 3>> cut;
};

StockCutSplit splitStockAndCutTris(const TriMesh& mesh, const Aabb& stockBox, double eps,
                                   const StockSurfaceIndex* surfaceIndex);

} // namespace camx::sim
