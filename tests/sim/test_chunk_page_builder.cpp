// 分页构建器：首帧整体替换、增量只含变化页、空页移除。

#include "Sim/Chunk/chunk.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Render/chunk_page_builder.h"
#include "test_runner.h"

#include <map>

namespace {
using namespace camx::sim;

ChunkMesh makeMesh(std::uint64_t version) {
    ChunkMesh m;
    m.meshVersion = version;
    m.vertices = {MeshVertex{0, 0, 0, 0, 0, 1}, MeshVertex{1, 0, 0, 0, 0, 1},
                  MeshVertex{0, 1, 0, 0, 0, 1}};
    m.indices = {0, 1, 2};
    return m;
}
} // namespace

int main() {
    using namespace camx::sim;

    const Aabb stock{{0, 0, 0}, {80, 80, 80}};
    ChunkPageBuilder builder;
    builder.reset(stock);

    std::map<ChunkCoord, ChunkMesh> visible;
    visible[{0, 0, 0}] = makeMesh(1);
    visible[{4, 0, 0}] = makeMesh(1); // 新页 (1,0,0)
    visible[{0, 4, 0}] = makeMesh(1); // 新页 (0,1,0)

    const ChunkPageBatch first = builder.build(visible, true);
    CHECK(first.replaceAll);
    CHECK(first.fit);
    CHECK(first.pages.size() == 3);
    CHECK(first.removals.empty());
    CHECK(first.stockBounds.min.x == 0.0);

    // 只改一个 chunk → 只返回它所在的页。
    visible[{0, 0, 0}] = makeMesh(2);
    const ChunkPageBatch delta = builder.build(visible, false);
    CHECK(!delta.replaceAll);
    CHECK(delta.pages.size() == 1);
    if (delta.pages.size() == 1) CHECK(delta.pages[0].key.x == 0);

    // 无变化 → 空增量。
    const ChunkPageBatch none = builder.build(visible, false);
    CHECK(!none.replaceAll);
    CHECK(none.pages.empty());
    CHECK(none.removals.empty());

    // 页 (1,0,0) 与 (0,1,0) 消失 → removals 包含两页。
    visible.erase({4, 0, 0});
    visible.erase({0, 4, 0});
    const ChunkPageBatch removed = builder.build(visible, false);
    CHECK(removed.removals.size() == 2);

    return camx::test::reportAndExit();
}
