// 异步 Chunk 网格重建(设计 §11 / 方案 §Phase 5「异步网格构建」)。
//
// 覆盖:
//   1) 多任务并行构建 → 全部收集、版本正确、waitIdle 后 pending==0
//   2) rebuildFn 抛异常 → ok=false,错误信息非空,其余任务不受影响
//   3) maxPending=1 时提交阻塞直到有空位(两个都成功)
//   4) stop() 后 submit 返回 false,析构不悬挂

#include "Sim/Chunk/async_chunk_builder.h"
#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Chunk/chunk_snapshot.h"
#include "Sim/Common/dexel_axis.h"
#include "Sim/Dexel/dexel_grid.h"
#include "test_runner.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <thread>
#include <vector>

namespace {

using namespace camx::sim;

DexelGrid buildSolidGrid(double lo, double hi, double step) {
    const int n = static_cast<int>(std::lround((hi - lo) / step)) + 1;
    DexelGrid g;
    g.configure(n, n, lo, lo, step, step);
    for (DexelIntervals& ivs : g.rays) ivs = DexelIntervals{{lo, hi}};
    return g;
}

TriDexelModel makeSolidCube(double lo, double hi, double step) {
    TriDexelModel m;
    m.xGrid = buildSolidGrid(lo, hi, step);
    m.yGrid = buildSolidGrid(lo, hi, step);
    m.zGrid = buildSolidGrid(lo, hi, step);
    m.version = 9u;
    return m;
}

ChunkMesh triMesh() {
    ChunkMesh m;
    m.vertices = {{0, 0, 0, 0, 0, 1}, {1, 0, 0, 0, 0, 1}, {0, 1, 0, 0, 0, 1}};
    m.indices = {0, 1, 2};
    return m;
}

std::vector<ChunkBuildOutput> collectAll(AsyncChunkBuilder& b, std::size_t want) {
    std::vector<ChunkBuildOutput> all;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (all.size() < want && std::chrono::steady_clock::now() < deadline) {
        auto out = b.waitCollect(200);
        for (auto& o : out) all.push_back(std::move(o));
    }
    return all;
}

} // namespace

int main() {
    using namespace camx::sim;

    const TriDexelModel cube = makeSolidCube(0.0, 4.0, 1.0);
    const Vec3 origin{0, 0, 0};

    // ================= 1) 8 任务全部收集 =================
    {
        AsyncChunkBuilder b(
            [](const ChunkSnapshot& snap) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                ChunkMesh m = triMesh();
                m.sourceTriDexelVersion = snap.sourceVersion;
                return m;
            },
            AsyncChunkConfig{2, 1024});

        std::vector<ChunkCoord> coords;
        for (int x = 0; x < 2; ++x)
            for (int y = 0; y < 2; ++y)
                for (int z = 0; z < 2; ++z) coords.push_back({x, y, z});

        for (const ChunkCoord& c : coords) {
            CHECK(b.submit(createChunkSnapshot(cube, c, origin, 4.0, 1)));
        }
        const auto out = collectAll(b, coords.size());
        CHECK(out.size() == coords.size());
        for (const auto& o : out) {
            CHECK(o.ok);
            CHECK(o.sourceVersion == 9u);
            CHECK(o.mesh.vertices.size() == 3);
        }
        b.waitIdle();
        CHECK(b.pending() == 0);
    }

    // ================= 2) rebuildFn 抛异常 =================
    {
        AsyncChunkBuilder b(
            [](const ChunkSnapshot& snap) {
                if (snap.coord.x == 1 && snap.coord.y == 1 && snap.coord.z == 1) {
                    throw std::runtime_error("boom");
                }
                return triMesh();
            },
            AsyncChunkConfig{2, 1024});

        CHECK(b.submit(createChunkSnapshot(cube, {0, 0, 0}, origin, 4.0, 1)));
        CHECK(b.submit(createChunkSnapshot(cube, {1, 1, 1}, origin, 4.0, 1)));

        const auto out = collectAll(b, 2);
        CHECK(out.size() == 2);
        std::size_t failures = 0;
        for (const auto& o : out) {
            if (!o.ok) {
                ++failures;
                CHECK(!o.error.empty());
            }
        }
        CHECK(failures == 1);
        b.waitIdle();
    }

    // ================= 3) maxPending=1 时提交阻塞 ---------------
    {
        AsyncChunkBuilder b(
            [](const ChunkSnapshot&) {
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                return triMesh();
            },
            AsyncChunkConfig{1, 1});

        CHECK(b.submit(createChunkSnapshot(cube, {0, 0, 0}, origin, 4.0, 1)));
        CHECK(b.submit(createChunkSnapshot(cube, {1, 0, 0}, origin, 4.0, 1)));
        const auto out = collectAll(b, 2);
        CHECK(out.size() == 2);
        b.waitIdle();
    }

    // ================= 4) stop() 后不再接受任务 =================
    {
        AsyncChunkBuilder b([](const ChunkSnapshot&) { return triMesh(); },
                            AsyncChunkConfig{2, 16});
        b.stop();
        CHECK(!b.submit(createChunkSnapshot(cube, {0, 0, 0}, origin, 4.0, 1)));
    }

    return camx::test::reportAndExit();
}
