#pragma once

// chunk_simplify 内部共享助手（非公开 API，Qt-free、CGAL-free）。

#include "Sim/Export/chunk_simplify.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <vector>

namespace camx::sim::chunk_detail {

// 仅测试用（内部头，不属于公开 API；默认关闭）。仅当 workerThreads<=1 时在主调线程生效。
inline thread_local int testForceFallbackChunkOrdinal = -1;
inline thread_local std::function<void(std::size_t)> testAfterChunkHook;

struct PartitionedChunk {
    std::vector<Vec3> positions; // 块内紧凑顶点（与全局共享坐标逐位一致）
    std::vector<std::array<std::uint32_t, 3>> triangles;
};

// 把已焊接的闭合整模型表面按三角形质心切分到显示 Chunk 网格；
// 索引按布局 bounds 钳制并带边界 eps，ZMap 2.5D 时 z 键恒 0。
std::map<ChunkCoord, PartitionedChunk> partitionIntoChunks(
    const TriMesh& weldedMesh, const ChunkSimplifyParams& params);

// 按位置拆分捏合非流形顶点（同一位置在块内多个不相连扇区 → 拆成多个顶点）。
void splitSingularVertices(PartitionedChunk& chunk);

// 把显示用 flat-shaded ChunkMesh 按位置焊接为紧凑局部网格（丢弃退化/非法三角形）。
PartitionedChunk weldChunkMesh(const ChunkMesh& mesh, double weldEpsilonMm);

// 由 positions + 三角形生成 flat-shaded ChunkMesh（与 ChunkMeshBuilder 同风格去重）。
ChunkMesh makeFlatChunkMesh(
    const std::vector<Vec3>& positions,
    const std::vector<std::array<std::uint32_t, 3>>& triangles);

} // namespace camx::sim::chunk_detail
