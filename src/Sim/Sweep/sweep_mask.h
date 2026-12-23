#pragma once

// 扫掠覆盖并集掩码：三方向 DexelGrid 形状，只存各射线的扫掠区间并集。
// FinalOnlyBatch 用它把多段扫掠先并起来，再做一次布尔（减材单调性）。
// addBatch 按行分区并行，每行只由一个线程写。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Sweep/sweep_depth_result.h"

#include <array>
#include <cstddef>
#include <vector>

namespace camx::sim {

class TaskPool;

class SweepMask {
public:
    explicit SweepMask(const TriDexelModel& model,
                       const GeometryTolerance& tol = {});

    const DexelGrid& grid(DexelAxis axis) const {
        return grids_[static_cast<std::size_t>(axis)];
    }

    // 把单个采样结果并入掩码（串行，测试/单段用）。
    void addResult(const SweepDepthResult& result);

    // 把一批采样结果按行并行并入掩码；batch 按轴索引。
    void addBatch(const std::array<std::vector<SweepDepthResult>, 3>& batch,
                  TaskPool& pool);

    std::size_t memoryBytes() const;
    bool empty() const;

private:
    std::array<DexelGrid, 3> grids_;
    GeometryTolerance tol_;
};

} // namespace camx::sim
