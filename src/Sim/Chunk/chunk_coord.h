#pragma once

// Chunk 空间坐标(技术方案 §10.2)。整数格点坐标,配合 origin/chunkSize 反算世界 AABB。

#include <cstddef>
#include <functional>

namespace camx::sim {

struct ChunkCoord {
    int x = 0;
    int y = 0;
    int z = 0;

    bool operator==(const ChunkCoord& o) const { return x == o.x && y == o.y && z == o.z; }
    bool operator!=(const ChunkCoord& o) const { return !(*this == o); }
    bool operator<(const ChunkCoord& o) const {
        if (x != o.x) return x < o.x;
        if (y != o.y) return y < o.y;
        return z < o.z;
    }
};

// unordered 容器哈希。
struct ChunkCoordHash {
    std::size_t operator()(const ChunkCoord& c) const noexcept {
        std::size_t h = std::hash<int>{}(c.x);
        h = h * 0x9e3779b97f4a7c15ull ^
            (std::hash<int>{}(c.y) + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2));
        h = h * 0x9e3779b97f4a7c15ull ^
            (std::hash<int>{}(c.z) + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2));
        return h;
    }
};

// 世界 AABB → 整数 chunk 坐标范围(含端点)。
struct ChunkCoordRange {
    ChunkCoord min;
    ChunkCoord max;
};

} // namespace camx::sim
