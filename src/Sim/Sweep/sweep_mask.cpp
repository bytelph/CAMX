#include "Sim/Sweep/sweep_mask.h"

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Common/task_pool.h"
#include "Sim/Dexel/dexel_interval.h"

#include <algorithm>
#include <cstddef>

namespace camx::sim {
namespace {

std::size_t axisIndex(DexelAxis axis) { return static_cast<std::size_t>(axis); }

} // namespace

SweepMask::SweepMask(const TriDexelModel& model, const GeometryTolerance& tol)
    : tol_(tol) {
    for (std::size_t a = 0; a < 3; ++a) {
        const DexelAxis axis = static_cast<DexelAxis>(a);
        const DexelGrid& src = model.grid(axis);
        grids_[a].configure(src.uCount, src.vCount, src.uMin, src.vMin, src.du, src.dv);
    }
}

void SweepMask::addResult(const SweepDepthResult& result) {
    const std::size_t ai = axisIndex(result.axis);
    if (ai >= grids_.size()) return;
    DexelGrid& grid = grids_[ai];
    if (result.width <= 0 || result.height <= 0) return;
    for (int py = 0; py < result.height; ++py) {
        const int v = result.v0 + py;
        if (v < 0 || v >= grid.vCount) continue;
        for (int px = 0; px < result.width; ++px) {
            const int u = result.u0 + px;
            if (u < 0 || u >= grid.uCount) continue;
            const std::size_t idx =
                static_cast<std::size_t>(py) * static_cast<std::size_t>(result.width) +
                static_cast<std::size_t>(px);
            if (idx >= result.rays.size() || result.rays[idx].empty()) continue;

            const DexelIntervals& incoming = result.rays[idx];
            DexelIntervals merged =
                unionIntervals(grid.ray(u, v), incoming, tol_);
            grid.mutableRay(u, v) = std::move(merged);
        }
    }
}

void SweepMask::addBatch(const std::array<std::vector<SweepDepthResult>, 3>& batch,
                         TaskPool& pool) {
    for (std::size_t a = 0; a < 3; ++a) {
        DexelGrid& grid = grids_[a];
        if (grid.uCount <= 0 || grid.vCount <= 0) continue;
        if (batch[a].empty()) continue;

        // 按 tile 行分区：每个线程只写自己的 tile 行，不会并发 materialize 同一
        // tile；未覆盖的 tile 不分配逐射线数据，避免大工件 0.5 mm 下内存爆炸。
        pool.parallelFor(0, grid.tilesV, [&](int tvBegin, int tvEnd) {
            for (int tv = tvBegin; tv < tvEnd; ++tv) {
                const int rowBegin = tv * DexelGrid::kTileSize;
                const int rowEnd =
                    std::min(grid.vCount, rowBegin + DexelGrid::kTileSize);
                for (int v = rowBegin; v < rowEnd; ++v) {
                    for (const SweepDepthResult& result : batch[a]) {
                        if (result.width <= 0 || result.height <= 0) continue;
                        if (v < result.v0 || v >= result.v0 + result.height)
                            continue;
                        const int py = v - result.v0;
                        for (int px = 0; px < result.width; ++px) {
                            const int u = result.u0 + px;
                            if (u < 0 || u >= grid.uCount) continue;
                            const std::size_t idx =
                                static_cast<std::size_t>(py) *
                                    static_cast<std::size_t>(result.width) +
                                static_cast<std::size_t>(px);
                            if (idx >= result.rays.size() ||
                                result.rays[idx].empty())
                                continue;
                            DexelIntervals merged = unionIntervals(
                                grid.ray(u, v), result.rays[idx], tol_);
                            grid.mutableRay(u, v) = std::move(merged);
                        }
                    }
                }
            }
        });
    }
}

std::size_t SweepMask::memoryBytes() const {
    std::size_t bytes = sizeof(SweepMask);
    for (const DexelGrid& g : grids_) bytes += g.memoryBytes();
    return bytes;
}

bool SweepMask::empty() const {
    for (const DexelGrid& g : grids_) {
        if (g.hasMaterial()) return false;
    }
    return true;
}

} // namespace camx::sim
