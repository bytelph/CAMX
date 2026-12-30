#pragma once

#include "Sim/Chunk/chunk.h"
#include <map>

namespace camx::sim {

struct FlatPass {
    Vec3 start, end;
    double radius;
};

// 等高平底刀贯通槽。只在完整裁剪成功时替换显示，失败保留原分块。
bool trimFlatStock(const TriMesh& stock, const std::vector<FlatPass>& passes,
                   Vec3 origin, double size, std::uint64_t version,
                   std::map<ChunkCoord, ChunkMesh>& visible);

} // namespace camx::sim
