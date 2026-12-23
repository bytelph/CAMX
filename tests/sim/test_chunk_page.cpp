// 阶段 4:显示分页坐标映射(纯 CPU)。

#include "Sim/Render/chunk_page.h"
#include "test_runner.h"

namespace {

using camx::sim::ChunkCoord;
using camx::sim::pageOfChunk;

bool same(const ChunkCoord& a, const ChunkCoord& b) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

} // namespace

int main() {
    // 每页 4×4×4 个 chunk。
    CHECK(same(pageOfChunk({0, 0, 0}), {0, 0, 0}));
    CHECK(same(pageOfChunk({3, 3, 3}), {0, 0, 0}));
    CHECK(same(pageOfChunk({4, 0, 0}), {1, 0, 0}));
    CHECK(same(pageOfChunk({0, 4, 0}), {0, 1, 0}));
    CHECK(same(pageOfChunk({0, 0, 4}), {0, 0, 1}));
    CHECK(same(pageOfChunk({7, 7, 7}), {1, 1, 1}));
    CHECK(same(pageOfChunk({8, 8, 8}), {2, 2, 2}));
    // 负坐标向下取整(数学 floor,而不是向零截断)。
    CHECK(same(pageOfChunk({-1, -4, -5}), {-1, -1, -2}));

    // 同一页内的 chunk 映射到同一个 key;跨页边界分开。
    CHECK(same(pageOfChunk({5, 2, 9}), pageOfChunk({4, 3, 8})));
    CHECK(!same(pageOfChunk({5, 2, 9}), pageOfChunk({8, 2, 9})));

    return camx::test::reportAndExit();
}
