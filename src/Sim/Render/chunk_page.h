#pragma once

// 显示分页(阶段 4):把 chunk 按 kChunksPerPage^3 分组为一页。
//
// 页面是显示侧的最小流式单位:
//   - SimulationController 以页为单位合并/上报 chunk 网格(帧上报只传变化的页);
//   - GraphicsViewport 为每页维护独立 AIS 对象,由 OCCT 每帧按页包围盒做视锥剔除,
//     并按 GPU 预算对不可见页做 LRU 换出。
// 分页只影响显示,不改变 Tri-Dexel 真值,也不改变 chunk 重建/快照的语义。

#include "Sim/Chunk/chunk_coord.h"
#include "Sim/Common/sim_types.h"

#include <cmath>
#include <memory>

namespace camx::sim {

// 每页覆盖的 chunk 数(每个方向)。4×4×4 chunk(默认 chunk=10 mm)即 40 mm 见方。
inline constexpr int kChunksPerPage = 4;

// chunk 坐标 → 页坐标(向下取整,负坐标也成立)。
inline ChunkCoord pageOfChunk(const ChunkCoord& c) {
    const auto div = [](int v) {
        return static_cast<int>(std::floor(static_cast<double>(v) / kChunksPerPage));
    };
    return ChunkCoord{div(c.x), div(c.y), div(c.z)};
}

// 一页的显示网格(世界坐标)。key 是页坐标,mesh 为该页所有 chunk 合并后的三角网格。
struct ChunkPageMesh {
    ChunkCoord key;
    std::shared_ptr<const TriMesh> mesh;
};

} // namespace camx::sim
