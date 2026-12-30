#pragma once

// 不可变 Halo 快照(技术方案 §10.6 / §13.2)。
//
// 由 Sim 线程在布尔事务提交后创建;Worker 线程只读该快照重建网格,不触碰 Tri-Dexel
// 真值(§13.2 步骤 2-4)。子网格保留全局 uMin/vMin 与间距,因此重建出的世界坐标与全局
// 索引一致,相邻 Chunk 共享边界顶点不会出现裂缝(§10.6)。

#include "Sim/Chunk/chunk_coord.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/ZMap/zmap_model.h"

#include <cstdint>

namespace camx::sim {

enum class ChunkSnapshotKind : std::uint8_t {
    TriDexel, // 多轴 Tri-Dexel 真值（四轴/3+2/五轴）
    ZMap,     // 三轴 Z-MAP 高度场真值（刀轴 +Z）
};

struct ChunkSnapshot {
    ChunkCoord coord;
    Aabb chunkWorldBounds;  // 该 chunk 的权威世界 AABB(不含 Halo),用于裁剪归属
    Aabb regionWorldBounds; // 含 Halo 的采样区域 AABB(诊断用)
    ChunkSnapshotKind kind = ChunkSnapshotKind::TriDexel;
    TriDexelModel model;    // Tri-Dexel 快照:含 Halo 的三向子网格
    ZMapModel zmap;         // Z-MAP 快照:含 Halo 的 XY 子高度场
    Aabb sourceModelBounds; // Z-MAP 全局毛坯范围(用于外边界墙/归属钳制)
    std::uint64_t sourceVersion = 0; // 快照来源模型版本

    // 各方向子网格在全局索引中的起点与尺寸(便于反算全局坐标 / 诊断)。
    struct AxisRange {
        int uBegin = 0, vBegin = 0;
        int uCount = 0, vCount = 0;
    };
    AxisRange ranges[3]; // 按 DexelAxis 整数值索引
};

// 创建某 chunk 的 Halo 快照(§10.6)。model 为当前 Tri-Dexel 真值(不被修改)。
ChunkSnapshot createChunkSnapshot(const TriDexelModel& model, ChunkCoord coord,
                                  const Vec3& origin, double chunkSize, int haloCells,
                                  const Aabb* sourceBounds = nullptr);

// Z-MAP 2.5D 分块快照：chunk.z 恒为 0，XY 覆盖 [origin + idx*chunkSize, ...]，
// 子高度场带 halo；三角形按 XY 质心归属到唯一 chunk。
ChunkSnapshot createZMapChunkSnapshot(const ZMapModel& model, ChunkCoord coord,
                                      const Vec3& origin, double chunkSize, int haloCells);

} // namespace camx::sim
