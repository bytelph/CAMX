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
#include <memory>
#include <vector>

namespace camx::sim {

class StockCutRimSmoother;
class StockSurfaceIndex;

struct ChunkPageBatch {
    Aabb stockBounds{};
    std::vector<ChunkPageMesh> pages;
    std::vector<ChunkCoord> removals;
    bool replaceAll = false;
    bool fit = false;
    // 动画回放用 Chunk 级增量：replaceAll 时给出全部可见 Chunk 快照，
    // 否则只给出内容变化的 Chunk 快照（空网格表示该 Chunk 已无材料）。
    std::vector<std::pair<ChunkCoord, std::shared_ptr<const ChunkMesh>>> chunks;
};

class ChunkPageBuilder {
public:
    void reset(const Aabb& stockBounds);

    // 可选:设置后对重建页执行显示侧毛坯/切削交线修顺(不改 Tri-Dexel 真值)。
    // chunkSize 用于计算页世界 AABB 并冻结页边界顶点，避免相邻页出现裂缝。
    void setChunkSize(double chunkSize);
    std::shared_ptr<const StockSurfaceIndex> setStockReferenceMesh(const TriMesh& stockMesh);

    ChunkPageBatch build(const std::map<ChunkCoord, ChunkMesh>& visible, bool fit);

private:
    Aabb pageBounds(const ChunkCoord& key) const;

    Aabb stockBounds_{};
    double chunkSize_ = 0.0;
    std::shared_ptr<const StockCutRimSmoother> smoother_;
    std::map<ChunkCoord, std::uint64_t> posted_;
    std::map<ChunkCoord, std::uint64_t> postedChunks_;
};

} // namespace camx::sim
