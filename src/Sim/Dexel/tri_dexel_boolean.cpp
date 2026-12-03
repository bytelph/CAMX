#include "Sim/Dexel/tri_dexel_boolean.h"

#include <utility>

namespace camx::sim {

BooleanUpdateResult TriDexelBoolean::subtractAxis(DexelAxis axis, DexelGrid& grid,
                                                  const DexelGrid& sweep) {
    BooleanUpdateResult result;

    if (grid.uCount != sweep.uCount || grid.vCount != sweep.vCount) {
        result.ok = false;
        result.error = "sweep/grid size mismatch on axis " +
                       std::string(axisName(axis));
        return result;
    }

    const std::size_t n =
        static_cast<std::size_t>(grid.uCount) * static_cast<std::size_t>(grid.vCount);
    const double eps = tol_.intervalMergeEpsilon;

    for (std::size_t idx = 0; idx < n; ++idx) {
        const DexelIntervals& sweepRay = sweep.rays[idx];
        if (sweepRay.empty()) {
            continue; // 该射线无扫掠覆盖,不变
        }

        const DexelIntervals& before = grid.rays[idx];
        DexelIntervals after = subtractIntervals(before, sweepRay, tol_);
        if (intervalsEqual(before, after, eps)) {
            continue; // 无实际变化
        }

        grid.rays[idx] = std::move(after);
        const int u = static_cast<int>(idx % static_cast<std::size_t>(grid.uCount));
        const int v = static_cast<int>(idx / static_cast<std::size_t>(grid.uCount));
        result.changedRays.push_back({axis, static_cast<std::uint32_t>(u),
                                      static_cast<std::uint32_t>(v)});
    }

    result.ok = true;
    return result;
}

BooleanUpdateResult TriDexelBoolean::subtract(TriDexelModel& model,
                                              const TriDexelModel& sweep) {
    BooleanUpdateResult result;
    result.beforeVersion = model.version;

    // 校验 sweep 与 model 各方向采样配置一致(§8.3 前置校验)。
    for (DexelAxis a : kAllAxes) {
        const DexelGrid& mg = model.grid(a);
        const DexelGrid& sg = sweep.grid(a);
        if (mg.uCount != sg.uCount || mg.vCount != sg.vCount) {
            result.ok = false;
            result.error = std::string("sweep/model grid size mismatch on axis ") +
                           axisName(a);
            return result;
        }
    }

    // 在临时副本上执行三方向布尔(事务)。
    TriDexelModel working = model;

    for (DexelAxis a : kAllAxes) {
        BooleanUpdateResult r = subtractAxis(a, working.grid(a), sweep.grid(a));
        if (!r.ok) {
            // 回滚:model 保持不变。
            result.ok = false;
            result.error = std::move(r.error);
            return result;
        }
        result.changedRays.insert(result.changedRays.end(), r.changedRays.begin(),
                                  r.changedRays.end());
    }

    // 提交:替换三方向网格并递增版本号。
    model = std::move(working);
    model.version = result.beforeVersion + 1;
    result.afterVersion = model.version;
    result.ok = true;
    return result;
}

} // namespace camx::sim
