#pragma once

// 三角网格 → Tri-Dexel 毛坯装料。Qt-free / OCCT-free。
//
// - 轴对齐长方体(所有三角形都落在包围盒六个平面上)直接填充,速度快、无边界奇偶风险;
// - 一般闭合网格沿三个正交方向做射线-三角形奇偶求交,得到零或多段材料区间;
// - 表面 Chunk 收集:只标记材料区间端点所在的 Chunk,避免把毛坯内部全部标记为脏。

#include "Sim/Chunk/chunk_coord.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Dexel/dexel_grid.h"

#include <string>
#include <vector>

namespace camx::sim {

struct MeshStockResult {
    bool ok = false;
    bool axisAlignedBox = false;
    std::string error;
    TriDexelModel model;
};

// 所有三角形都落在包围盒的六个平面上时返回 true(允许每面拆成多个三角形)。
bool isAxisAlignedBox(const TriMesh& mesh, double eps = 1e-3);

// 由闭合三角网格生成指定采样步长(mm)的三方向 Dexel 毛坯。
MeshStockResult makeStockFromMesh(const TriMesh& mesh, double step, bool strictSpacing = false);

// 收集毛坯表面(材料区间端点)所在的 Chunk 坐标(去重)。
std::vector<ChunkCoord> collectStockSurfaceChunks(const TriDexelModel& model,
                                                  const Vec3& chunkOrigin,
                                                  double chunkSize);

} // namespace camx::sim
