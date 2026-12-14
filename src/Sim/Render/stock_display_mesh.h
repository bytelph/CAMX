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

// 把 stockMesh 裁剪到每个 Chunk；返回非空 ChunkMesh 表。
std::map<ChunkCoord, ChunkMesh> buildStockChunkMeshes(const TriMesh& stockMesh,
                                                      const Vec3& origin,
                                                      double chunkSize);

} // namespace camx::sim
