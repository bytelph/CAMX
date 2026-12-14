#pragma once

// 显示分页增量构建器（Sim 层，GUI/NC 共用）：
//   - 首帧/重置：整体替换；
//   - 后续：只合并 meshVersion/规模变化的页，并给出空页 removals。

#include "Sim/Chunk/chunk.h"
#include "Sim/Chunk/chunk_coord.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Render/chunk_page.h"

#include <cstdint>
#include <map>
#include <vector>

namespace camx::sim {

struct ChunkPageBatch {
    Aabb stockBounds{};
    std::vector<ChunkPageMesh> pages;
    std::vector<ChunkCoord> removals;
    bool replaceAll = false;
    bool fit = false;
};

class ChunkPageBuilder {
public:
    void reset(const Aabb& stockBounds);

    ChunkPageBatch build(const std::map<ChunkCoord, ChunkMesh>& visible, bool fit);

private:
    Aabb stockBounds_{};
    std::map<ChunkCoord, std::uint64_t> posted_;
};

} // namespace camx::sim
