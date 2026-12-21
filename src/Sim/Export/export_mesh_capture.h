#pragma once

// 仿真结果导出网格捕获辅助（Qt-free / 无 CGAL 依赖）：
//   - mergeExportChunks：把最终可见 Chunk 网格（std::map 顺序）合并为单份 TriMesh 顶点汤；
//   - effectiveSamplingStepMm：读取 Tri-Dexel / Z-Map 真实网格步长，用于自动容限。

#include "Sim/Chunk/chunk.h"
#include "Sim/Chunk/chunk_coord.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/ZMap/zmap_model.h"

#include <map>

namespace camx::sim {

TriMesh mergeExportChunks(const std::map<ChunkCoord, ChunkMesh>& visible);

double effectiveSamplingStepMm(const TriDexelModel& model);

double effectiveSamplingStepMm(const ZMapModel& model);

} // namespace camx::sim
