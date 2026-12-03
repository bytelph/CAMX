#pragma once

// Dirty Tracker(技术方案 §10.7):合并重复标记。同一 Chunk 在尚未开始重建前重复 Dirty
// 只保留最大 requestedVersion;Building 期间再次 Dirty 由 ChunkManager 的版本比较处理。

#include "Sim/Chunk/chunk.h"
#include "Sim/Chunk/chunk_coord.h"
#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Common/sim_types.h"

#include <algorithm>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace camx::sim {

class ChunkDirtyTracker {
public:
    // 标记单个 chunk(保留最大版本)。
    void mark(const ChunkCoord& c, std::uint64_t version) {
        auto it = pending_.find(c);
        if (it == pending_.end()) {
            pending_.emplace(c, version);
        } else {
            it->second = std::max(it->second, version);
        }
    }

    // 由世界 AABB 标记其覆盖的所有 chunk(§10.4 候选粗标记)。
    void markAabb(const Aabb& b, const Vec3& origin, double chunkSize, std::uint64_t version) {
        if (b.empty()) return;
        const ChunkCoordRange r = aabbToChunkRange(b, origin, chunkSize);
        for (int x = r.min.x; x <= r.max.x; ++x)
            for (int y = r.min.y; y <= r.max.y; ++y)
                for (int z = r.min.z; z <= r.max.z; ++z)
                    mark({x, y, z}, version);
    }

    // 取出并清空全部待处理项。
    std::vector<ChunkRebuildRequest> consume() {
        std::vector<ChunkRebuildRequest> out;
        out.reserve(pending_.size());
        for (const auto& kv : pending_) out.push_back({kv.first, kv.second});
        pending_.clear();
        return out;
    }

    bool empty() const { return pending_.empty(); }
    std::size_t size() const { return pending_.size(); }

private:
    std::unordered_map<ChunkCoord, std::uint64_t, ChunkCoordHash> pending_;
};

} // namespace camx::sim
