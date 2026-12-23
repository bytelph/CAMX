#pragma once

// 简单 LOD:顶点聚类抽稀(技术方案 §11.4 可选 / Phase 6)。
// 将网格顶点按**世界坐标**对齐的网格(cellSize)聚类到格点,剔除退化三角形,并按聚类
// 后三角形几何重算法线(平面着色)。聚类网格与 chunk 局部原点无关、代表点取格点,
// 因此相邻 chunk 只要使用同一个 cellSize,公共边界顶点就会落到完全相同的点,
// 抽稀后不会出现块间裂缝。LOD 只是显示缓存,不改变 Tri-Dexel 真值(§11.4)。

#include "Sim/Chunk/chunk.h"

namespace camx::sim {

// 顶点聚类 LOD。cellSize 建议取 chunkSize 的整除数,聚类网格原点对齐 chunk 局部原点
// (mesh.bounds.min),使 chunk 边界顶点尽可能保持不动。cellSize <= 0 或空网格时原样返回。
ChunkMesh decimateChunkMesh(const ChunkMesh& mesh, double cellSize);

} // namespace camx::sim
