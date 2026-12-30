#pragma once

// Chunk 网格缓存管理器(技术方案 §10 / §13 / §15)。CPU 侧,与相机无关(§11.4)。
//
// 职责:
//  - Dexel Ray → Chunk 映射(§10.5)+ 候选 AABB 粗标记(§10.4)
//  - Dirty 追踪与合并(§10.7)
//  - 不可变 Halo 快照(§13.2)
//  - 版本校验与过期结果丢弃重排(§13.1 / §15.2)
//  - CPU front/back 双缓冲发布(§11.3)
//
// 线程模型:markDirty / consumeDirtyChunks / publish / markUploaded 由 Sim 线程调用;
// createSnapshot + rebuild 可在 Worker 线程调用(只读快照,无共享可变状态)。

#include "Sim/Chunk/chunk.h"
#include "Sim/Chunk/chunk_dirty_tracker.h"
#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Chunk/chunk_mesh_builder.h"
#include "Sim/Chunk/chunk_snapshot.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Dexel/changed_dexel_ray.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Surface/dexel_surface_reconstructor.h"

#include <cstdint>
#include <map>
#include <vector>

namespace camx::sim {

struct ChunkManagerConfig {
    Vec3 origin{0.0, 0.0, 0.0};
    double chunkSize = 8.0;
    int haloCells = 1;
    bool invalidateAdjacentCells = false; // 共享采样点的相邻单元也要同步重建
};

// Chunk 尺寸调优统计(§10.3 / Phase 6):离线测量不同 chunkSize 下的网格分布。
struct ChunkMeasureStats {
    std::size_t chunkCount = 0;      // 覆盖模型 AABB 的 chunk 总数
    std::size_t nonEmptyChunks = 0;  // 有材料表面的 chunk 数
    std::size_t totalTriangles = 0;  // 所有 chunk 三角形总数(近似表面面积度量)
    std::size_t totalVertices = 0;
    std::size_t minTriangles = 0;    // 非空 chunk 的最小三角形数
    std::size_t maxTriangles = 0;    // 非空 chunk 的最大三角形数
};

class ChunkManager {
public:
    explicit ChunkManager(const ChunkManagerConfig& cfg = {},
                          const GeometryTolerance& tol = {},
                          const SurfaceReconstructionConfig& srf = {})
        : cfg_(cfg), tol_(tol), builder_(tol, srf) {}

    // 由实际变化射线标记 dirty(§15.1 mapChangedDexelsToChunks + markDirty)。
    void markDirty(const TriDexelModel& model, const std::vector<ChangedDexelRay>& changed,
                   std::uint64_t version);

    // 由候选世界 AABB 粗标记 dirty(§10.4 布尔前候选 B_sweep ∩ B_workpiece)。
    void markDirtyRegion(const Aabb& roi, std::uint64_t version);

    // Z-MAP 2.5D：按 XY 变化区域标记 chunk（key = {x, y, 0}，Z 方向整块高度场）。
    void markDirtyZMap(const Aabb& xyRegion, std::uint64_t version);

    // 直接标记一组 Chunk(用于「只标记毛坯表面」的轻量初始化)。
    void markDirtyCoords(const std::vector<ChunkCoord>& coords, std::uint64_t version);

    // 取出可重建的 dirty chunk(Dirty/Failed → Building),返回 (coord, requestedVersion)。
    std::vector<ChunkRebuildRequest> consumeDirtyChunks();

    // 为某 chunk 创建 Halo 快照(供 Worker 线程)。model 为当前真值。
    ChunkSnapshot createSnapshot(const TriDexelModel& model, ChunkCoord coord) const;
    // Z-MAP 2.5D 快照（coord.z 忽略，按 XY tile 生成带 halo 子高度场）。
    ChunkSnapshot createSnapshot(const ZMapModel& model, ChunkCoord coord) const;

    // 仅在本批 model 只读期间使用。全局材料范围按批计算一次，不能跨切削复用。
    auto snapshotBatch(const TriDexelModel& model) const {
        return [cfg = cfg_, &model, bounds = triDexelModelAabb(model)](ChunkCoord coord) {
            return createChunkSnapshot(model, coord, cfg.origin, cfg.chunkSize, cfg.haloCells,
                                       &bounds);
        };
    }
    auto snapshotBatch(const ZMapModel& model) const {
        return [this, &model](ChunkCoord coord) { return createSnapshot(model, coord); };
    }

    // 由快照重建(可在 Worker 线程调用,只读快照)。按快照类型分派
    // Tri-Dexel 边界重建或 Z-MAP 高度场表面构建。
    ChunkMesh rebuild(const ChunkSnapshot& snap, BoundaryCellCache* cache = nullptr) const;

    // 发布:版本校验 + CPU front/back 交换(§15.2)。过期丢弃并重排;失败保留旧 front。
    PublishResult publish(ChunkCoord coord, const ChunkMesh& mesh, std::uint64_t sourceVersion);

    // 标记重建失败(§15.2 validateMesh 失败 / 异常):保留旧 front,退回 Failed 待重试。
    void markFailed(ChunkCoord coord);

    // GPU 上传完成后回填上传版本(§15.3):uploadedVersion == requestedVersion 才置 Clean。
    void markUploaded(ChunkCoord coord, std::uint64_t uploadedVersion);

    // 查询
    const Chunk* find(ChunkCoord coord) const;
    ChunkState state(ChunkCoord coord) const;
    std::size_t chunkCount() const;
    std::size_t dirtyCount() const; // 非 Clean 的 chunk 数
    // 尚未被 consumeDirtyChunks 取走的 pending 标记数(用于统计)。
    std::size_t pendingDirtyCount() const { return tracker_.size(); }

    // 从 Tri-Dexel 全量重建所有显示网格(验收 #10)。
    void rebuildAll(const TriDexelModel& model);

    // Chunk 尺寸调优测量(§10.3 / Phase 6):不改变 chunk 状态,仅按当前 cfg 重建统计。
    // 用于离线扫描 chunkSize,选择「单 chunk 三角形适中、总数不暴涨」的档位。
    ChunkMeasureStats measureStats(const TriDexelModel& model) const;

private:
    ChunkManagerConfig cfg_;
    GeometryTolerance tol_;
    ChunkMeshBuilder builder_;
    ChunkDirtyTracker tracker_;
    std::map<ChunkCoord, Chunk> chunks_; // 用 std::map 保证确定性遍历
};

} // namespace camx::sim
