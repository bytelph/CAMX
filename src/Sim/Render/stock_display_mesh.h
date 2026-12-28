#pragma once

// 毛坯直显网格：未切削区域直接用 STL/长方体生成，避免为整块毛坯做 Dexel 重建。
// buildStockChunkMeshes 把 STL 三角形按 Chunk AABB 裁剪成独立 ChunkMesh，剪切页可直接
// 与切削 Chunk 的 Dexel 网格混合显示。

#include "Sim/Chunk/chunk.h"
#include "Sim/Chunk/chunk_coord.h"
#include "Sim/Common/sim_types.h"

#include <map>

namespace camx::sim {

// 轴对齐长方体的 12 三角形网格（外向法线）。
TriMesh makeBoxStockMesh(const Aabb& box);

// 把 stockMesh 裁剪到每个 Chunk；返回非空 ChunkMesh 表。轴对齐长方体毛坯直接按
// 3D Chunk 生成各面统一的两三角形面片；其它毛坯 STL 先按 Chunk 裁剪，再按显示
// 容差合并块内近共面碎片并统一重剖分（避免原始 STL 三角剖分产生交叉斜边）。
std::map<ChunkCoord, ChunkMesh> buildStockChunkMeshes(const TriMesh& stockMesh,
                                                      const Vec3& origin,
                                                      double chunkSize);

// Z-MAP 2.5D 首帧毛坯：按 XY tile 裁剪（key={x,y,0}，Z 覆盖整个毛坯高度）。
// 与 ZMapChunkManager 的 2.5D chunk 键一致，未切削区域可继续直显到首次被切。
// 轴对齐长方体毛坯直接按 tile 生成统一的两三角形面片，避免全局大三角形对角线
// 斜跨 tile 产生杂乱碎面；其它毛坯 STL 先按 tile 裁剪，再按显示容差合并块内近共面
// 碎片并统一重剖分（平面/缓曲面等恢复整齐的对角三角形划分，无法合并时保留裁剪碎片）。
std::map<ChunkCoord, ChunkMesh> buildStockTileMeshes(const TriMesh& stockMesh,
                                                     const Aabb& stockBounds,
                                                     double chunkSize);

} // namespace camx::sim
