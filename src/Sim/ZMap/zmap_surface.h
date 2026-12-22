#pragma once

// Z-MAP 高度场显示网格：
//   - 顶面：相邻节点高度构成连续三角面片（标准 2.5D 表面）；
//   - 底面：统一 zBase 平面；
//   - 外边界：毛坯四周边界墙。
// 分块重建时使用带 halo 的 ZMap 快照，三角形按 XY 质心归属唯一 2.5D chunk。

#include "Sim/Chunk/chunk.h"
#include "Sim/Chunk/chunk_snapshot.h"
#include "Sim/Common/sim_types.h"
#include "Sim/ZMap/zmap_model.h"

namespace camx::sim {

// 由 Z-MAP chunk 快照构建 ChunkMesh（仅 kind==ZMap 有效）。
ChunkMesh buildZMapChunkMesh(const ChunkSnapshot& snap);

// 整模型表面网格（测试/非分页预览用）。
TriMesh buildZMapSurfaceMesh(const ZMapModel& model);

} // namespace camx::sim
