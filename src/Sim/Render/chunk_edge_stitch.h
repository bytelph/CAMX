#pragma once

// 显示 Chunk T 型接缝修复(Sim 层，Qt-free)。
//
// Tri-Dexel/ZMap 重建 Chunk 现在精确裁剪到 Chunk AABB，重建块之间共享相同的裁剪
// 交点；但未切削的初始毛坯块仍使用每块面 2 三角形的大面片（边界只有角点）。
// 当重建块与相邻毛坯块共享 Chunk 边界时，重建块边界带有密采样顶点，毛坯块长边
// 缺少对应顶点，形成 T 型接缝（线框可见短链/锯齿/漏洞）。
//
// 本工具只对已有三角形的边做显式拆分：把相邻块实际存在于共享边界上的顶点插入
// 本块三角形边，再对子多边形重新三角化（仅使用已有边界顶点，不新增顶点、不猜测/
// 生成新表面）。

#include "Sim/Chunk/chunk.h"
#include "Sim/Chunk/chunk_coord.h"

#include <map>
#include <vector>

namespace camx::sim {

// 返回共线插点阶段修改的毛坯块数。sampleStep > 0 时还会细分两侧的局部错位边。
// 运行时热路径使用：重建块彼此精确裁剪后已一致，只需修补毛坯直显块长边。
// chunkOrigin/chunkSize 为 Chunk 网格布局(与 ChunkManager 配置一致)，用于限定
// 只使用共享 Chunk 面上的邻块顶点。
std::size_t stitchStockChunkBoundaries(std::map<ChunkCoord, ChunkMesh>& visible,
                                       const std::vector<ChunkCoord>& rebuilt,
                                       const Vec3& chunkOrigin, double chunkSize,
                                       double sampleStep = 0.0);

// 对所有相邻 Chunk 做双向 T 型接缝公共细化(用于显示简化后各块独立折叠共线边界点
// 造成的顶点集合差异)。返回发生变化的 Chunk 数。
std::size_t stitchAllChunkBoundaries(std::map<ChunkCoord, ChunkMesh>& chunks,
                                     const Vec3& chunkOrigin, double chunkSize);

} // namespace camx::sim
