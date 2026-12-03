#pragma once

// 不可变 Halo 快照(技术方案 §10.6 / §13.2)。
//
// 由 Sim 线程在布尔事务提交后创建;Worker 线程只读该快照重建网格,不触碰 Tri-Dexel
// 真值(§13.2 步骤 2-4)。子网格保留全局 uMin/vMin 与间距,因此重建出的世界坐标与全局
// 索引一致,相邻 Chunk 共享边界顶点不会出现裂缝(§10.6)。

#include "Sim/Chunk/chunk_coord.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Dexel/dexel_grid.h"

#include <cstdint>

namespace camx::sim {

struct ChunkSnapshot {
    ChunkCoord coord;
    Aabb chunkWorldBounds;  // 该 chunk 的权威世界 AABB(不含 Halo),用于裁剪归属
    Aabb regionWorldBounds; // 含 Halo 的采样区域 AABB(诊断用)
    TriDexelModel model;    // 含 Halo 的三向子网格(采样参数与全局一致)
    std::uint64_t sourceVersion = 0; // 快照来源 triDexelVersion

    // 各方向子网格在全局索引中的起点与尺寸(便于反算全局坐标 / 诊断)。
    struct AxisRange {
        int uBegin = 0, vBegin = 0;
        int uCount = 0, vCount = 0;
    };
    AxisRange ranges[3]; // 按 DexelAxis 整数值索引
};

// 创建某 chunk 的 Halo 快照(§10.6)。model 为当前 Tri-Dexel 真值(不被修改)。
ChunkSnapshot createChunkSnapshot(const TriDexelModel& model, ChunkCoord coord,
                                  const Vec3& origin, double chunkSize, int haloCells);

} // namespace camx::sim
