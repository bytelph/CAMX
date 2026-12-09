// Phase 1 单元测试:Tri-Dexel 多区间布尔差(技术方案 §8.3、§8.4)。
// 覆盖:单方向网格布尔、实际变化射线记录、三方向原子提交 / 版本号、事务回滚。

#include "Sim/Dexel/tri_dexel_boolean.h"
#include "test_runner.h"

#include <cstdint>
#include <utility>
#include <vector>

namespace {

using camx::sim::DexelAxis;
using camx::sim::DexelGrid;
using camx::sim::DexelIntervals;
using camx::sim::TriDexelBoolean;
using camx::sim::TriDexelModel;

// 构造一个 Z-Dexel 网格:所有射线在深度 [z0, z1] 有一致材料区间。
DexelGrid makeBlockZ(int uCount, int vCount, double z0, double z1) {
    DexelGrid g;
    g.configure(uCount, vCount, 0.0, 0.0, 1.0, 1.0);
    for (auto& r : g.rays) {
        r.push_back({z0, z1});
    }
    return g;
}

// 构造与 makeBlockZ 同采样配置的空扫掠网格。
DexelGrid makeEmptyZ(int uCount, int vCount) {
    DexelGrid g;
    g.configure(uCount, vCount, 0.0, 0.0, 1.0, 1.0);
    return g;
}

// 构造三方向一致的 TriDexelModel:三方向网格均为 2x2 一致方块。
TriDexelModel makeBlockModel() {
    TriDexelModel m;
    m.xGrid = makeBlockZ(2, 2, 0.0, 4.0);
    m.yGrid = makeBlockZ(2, 2, 0.0, 4.0);
    m.zGrid = makeBlockZ(2, 2, 0.0, 4.0);
    m.version = 0;
    return m;
}

TriDexelModel makeEmptySweep() {
    TriDexelModel s;
    s.xGrid = makeEmptyZ(2, 2);
    s.yGrid = makeEmptyZ(2, 2);
    s.zGrid = makeEmptyZ(2, 2);
    s.version = 0;
    return s;
}

} // namespace

int main() {
    using namespace camx::sim;
    TriDexelBoolean boolean;

    // ---- 单方向 subtractAxis:实际变化与射线记录 ----
    {
        DexelGrid grid = makeBlockZ(2, 2, 0.0, 4.0);
        DexelGrid sweep = makeEmptyZ(2, 2);
        sweep.ray(0, 0) = DexelIntervals{{1.0, 3.0}}; // 仅切 (u=0,v=0)

        auto r = boolean.subtractAxis(DexelAxis::Z, grid, sweep);
        CHECK(r.ok);
        CHECK(r.changedRays.size() == 1);
        CHECK(r.changedRays[0].axis == DexelAxis::Z);
        CHECK(r.changedRays[0].u == 0 && r.changedRays[0].v == 0);

        // 被切射线分裂为 [0,1] + [3,4]
        CHECK(grid.ray(0, 0).size() == 2);
        CHECK(grid.ray(0, 0)[0].begin == 0.0 && grid.ray(0, 0)[0].end == 1.0);
        CHECK(grid.ray(0, 0)[1].begin == 3.0 && grid.ray(0, 0)[1].end == 4.0);
        // 其余射线不变
        CHECK(grid.ray(1, 0).size() == 1);
        CHECK(grid.ray(1, 0)[0].begin == 0.0 && grid.ray(1, 0)[0].end == 4.0);
    }

    // ---- subtractAxis:无实际变化(扫掠区间在材料之外)不记录射线 ----
    {
        DexelGrid grid = makeBlockZ(2, 2, 0.0, 4.0);
        DexelGrid sweep = makeEmptyZ(2, 2);
        sweep.ray(0, 0) = DexelIntervals{{5.0, 6.0}}; // 完全在材料之外

        auto r = boolean.subtractAxis(DexelAxis::Z, grid, sweep);
        CHECK(r.ok);
        CHECK(r.changedRays.empty());
        CHECK(grid.ray(0, 0).size() == 1); // 未变
    }

    // ---- subtractAxis:尺寸不匹配 → 失败且不改动网格 ----
    {
        DexelGrid grid = makeBlockZ(2, 2, 0.0, 4.0);
        DexelGrid bad = makeEmptyZ(3, 3);
        auto r = boolean.subtractAxis(DexelAxis::Z, grid, bad);
        CHECK(!r.ok);
        CHECK(!r.error.empty());
        CHECK(grid.ray(0, 0).size() == 1); // 未被改动
    }

    // ---- 三方向原子提交:版本号递增、跨方向变化射线汇总 ----
    {
        TriDexelModel m = makeBlockModel();
        TriDexelModel sweep = makeEmptySweep();
        sweep.zGrid.ray(0, 0) = DexelIntervals{{1.0, 3.0}};
        sweep.xGrid.ray(1, 1) = DexelIntervals{{1.0, 3.0}};

        auto r = boolean.subtract(m, sweep);
        CHECK(r.ok);
        CHECK(r.beforeVersion == 0);
        CHECK(r.afterVersion == 1);
        CHECK(m.version == 1);
        CHECK(r.changedRays.size() == 2);

        // Z 方向 (0,0) 分裂
        CHECK(m.zGrid.ray(0, 0).size() == 2);
        // X 方向 (1,1) 分裂
        CHECK(m.xGrid.ray(1, 1).size() == 2);
        // Y 方向未被触碰
        CHECK(m.yGrid.ray(1, 1).size() == 1);
    }

    // ---- 三方向事务:尺寸不匹配 → 整体回滚、版本不变 ----
    {
        TriDexelModel m = makeBlockModel();
        TriDexelModel sweep = makeEmptySweep();
        sweep.xGrid = makeEmptyZ(3, 3); // 制造 X 方向尺寸不匹配

        auto r = boolean.subtract(m, sweep);
        CHECK(!r.ok);
        CHECK(m.version == 0);
        // 三方向均未被部分提交
        CHECK(m.zGrid.ray(0, 0).size() == 1);
        CHECK(m.xGrid.uCount == 2); // 原尺寸保留
    }

    // ---- 无扫掠覆盖:仍成功提交、版本递增、无变化射线 ----
    {
        TriDexelModel m = makeBlockModel();
        TriDexelModel sweep = makeEmptySweep();
        auto r = boolean.subtract(m, sweep);
        CHECK(r.ok);
        CHECK(r.changedRays.empty());
        CHECK(m.version == 1);
    }

    return camx::test::reportAndExit();
}
