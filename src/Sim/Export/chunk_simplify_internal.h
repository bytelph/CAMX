#pragma once

// chunk_simplify 内部共享助手（非公开 API，Qt-free、CGAL-free）。

#include "Sim/Export/chunk_simplify.h"

#include <array>
#include <cstdint>
#include <map>
#include <vector>

namespace camx::sim::chunk_detail {

struct PartitionedChunk {
    std::vector<Vec3> positions; // 块内紧凑顶点（与全局共享坐标逐位一致）
    std::vector<std::array<std::uint32_t, 3>> triangles;
};

// 把已焊接的闭合整模型表面按三角形质心切分到显示 Chunk 网格；
// 索引按布局 bounds 钳制并带边界 eps，ZMap 2.5D 时 z 键恒 0。
std::map<ChunkCoord, PartitionedChunk> partitionIntoChunks(
    const TriMesh& weldedMesh, const ChunkSimplifyParams& params);

// 由 positions + 三角形生成 flat-shaded ChunkMesh（与 ChunkMeshBuilder 同风格去重）。
ChunkMesh makeFlatChunkMesh(
    const std::vector<Vec3>& positions,
    const std::vector<std::array<std::uint32_t, 3>>& triangles);

} // namespace camx::sim::chunk_detail
