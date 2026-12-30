#pragma once

// Chunk 网格重建(技术方案 §10.6 / §15.2)。Qt-free / 无 OCCT,可在 Worker 线程调用
// (只读快照,无共享状态)。

#include "Sim/Chunk/chunk.h"
#include "Sim/Chunk/chunk_snapshot.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Surface/dexel_surface_reconstructor.h"

namespace camx::sim {

class ChunkMeshBuilder {
public:
    explicit ChunkMeshBuilder(const GeometryTolerance& tol = {},
                              const SurfaceReconstructionConfig& srf = {})
        : rec_(tol, srf), tol_(tol) {}

    // 由 Halo 快照重建 chunk 网格:对快照模型执行 Phase 4 三向重建,再按三角形质心
    // 裁剪到 chunk 权威 AABB(半开 [min,max),每个三角形恰好归属一个 chunk)。返回空网格
    // 表示该 chunk 内无材料表面(合法,非失败)。
    ChunkMesh build(const ChunkSnapshot& snap, BoundaryCellCache* cache = nullptr) const;

private:
    DexelSurfaceReconstructor rec_;
    GeometryTolerance tol_;
};

} // namespace camx::sim
