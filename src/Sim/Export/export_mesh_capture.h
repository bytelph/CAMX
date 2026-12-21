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

// 由最终仿真真值模型重建完整导出网格（不经过 Chunk 显示拼接）：
//   - ZMap：整模型高度场表面（含水密外边界）；
//   - TriDexel：全模型三向统一边界重建。
// Chunk 分块显示网格（直显毛坯 tile + 重建 tile）在块边界存在 T 型接点，不能直接作为
// 水密导出输入，因此导出路径必须从真值整模型重建。
TriMesh reconstructZMapExportMesh(const ZMapModel& model);
TriMesh reconstructTriDexelExportMesh(const TriDexelModel& model);

double effectiveSamplingStepMm(const TriDexelModel& model);

double effectiveSamplingStepMm(const ZMapModel& model);

} // namespace camx::sim
