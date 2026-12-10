// Chunk 尺寸调优基准(Phase 6 / 审计 #9)。
//
// 基准模型:[0,32]³ 立方体,在 [8,24]×[8,24]×[16,32] 挖一个台阶(单一解析 Tri-Dexel)。
// 扫描 chunkSize ∈ {4,8,16,32,64},调用 ChunkManager::measureStats,打印每档 chunk 数、
// 非空 chunk 数、三角形 min/max/avg/总。用于人工选择默认值(当前默认 8)。

#include "Sim/Chunk/chunk_manager.h"
#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "test_runner.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <vector>

namespace {

using namespace camx::sim;

bool inStep(double a, double b, double lo, double hi) {
    return a >= lo && a <= hi && b >= lo && b <= hi;
}

// 三方向一致的台阶块。
TriDexelModel makeSteppedBlock() {
    const double kLo = 0.0, kHi = 32.0, kStep = 1.0;
    const int n = static_cast<int>(std::lround((kHi - kLo) / kStep)) + 1;
    const double sLo = 8.0, sHi = 24.0, zSplit = 16.0;

    TriDexelModel m;

    // Z-Dexel:u=X, v=Y。中央方形区域上半部(z>=16)被挖掉。
    DexelGrid& zg = m.zGrid;
    zg.configure(n, n, kLo, kLo, kStep, kStep);
    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            const double x = kLo + i * kStep;
            const double y = kLo + j * kStep;
            zg.mutableRay(i, j) = inStep(x, y, sLo, sHi) ? DexelIntervals{{zSplit, kHi}}
                                                  : DexelIntervals{{kLo, kHi}};
        }
    }

    // X-Dexel:u=Y, v=Z。z>=16 且 y 在台阶内 → 两段 [0,8],[24,32]。
    DexelGrid& xg = m.xGrid;
    xg.configure(n, n, kLo, kLo, kStep, kStep);
    for (int j = 0; j < n; ++j) { // v=Z
        for (int i = 0; i < n; ++i) { // u=Y
            const double y = kLo + i * kStep;
            const double z = kLo + j * kStep;
            DexelIntervals ivs;
            if (z >= zSplit && y >= sLo && y <= sHi) {
                ivs = {{kLo, sLo}, {sHi, kHi}};
            } else {
                ivs = {{kLo, kHi}};
            }
            xg.mutableRay(i, j) = ivs;
        }
    }

    // Y-Dexel:u=X, v=Z,同理。
    DexelGrid& yg = m.yGrid;
    yg.configure(n, n, kLo, kLo, kStep, kStep);
    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            const double x = kLo + i * kStep;
            const double z = kLo + j * kStep;
            DexelIntervals ivs;
            if (z >= zSplit && x >= sLo && x <= sHi) {
                ivs = {{kLo, sLo}, {sHi, kHi}};
            } else {
                ivs = {{kLo, kHi}};
            }
            yg.mutableRay(i, j) = ivs;
        }
    }

    m.version = 1u;
    return m;
}

} // namespace

int main() {
    using namespace camx::sim;

    const GeometryTolerance tol;
    const TriDexelModel model = makeSteppedBlock();

    std::printf("| chunkSize | chunks | nonEmpty | totalTris | minTris | maxTris | avgTris |\n");
    std::printf("|-----------|--------|----------|-----------|---------|---------|---------|\n");

    std::size_t prevChunks = static_cast<std::size_t>(-1);
    for (double size : {4.0, 8.0, 16.0, 32.0, 64.0}) {
        ChunkManager mgr(ChunkManagerConfig{Vec3{0, 0, 0}, size, 1}, tol);
        const ChunkMeasureStats s = mgr.measureStats(model);
        const double avg = s.nonEmptyChunks > 0
                               ? static_cast<double>(s.totalTriangles) /
                                     static_cast<double>(s.nonEmptyChunks)
                               : 0.0;
        std::printf("| %9.0f | %6zu | %8zu | %9zu | %7zu | %7zu | %7.1f |\n", size,
                    s.chunkCount, s.nonEmptyChunks, s.totalTriangles, s.minTriangles,
                    s.maxTriangles, avg);

        CHECK(s.chunkCount > 0);
        CHECK(s.nonEmptyChunks > 0);
        CHECK(s.chunkCount <= prevChunks); // 尺寸增大 → chunk 数单调不增
        prevChunks = s.chunkCount;
    }

    return camx::test::reportAndExit();
}
