// CPU 变化区域 helper(设计 §9 步骤 9 / 方案 §8.4)。
//
// 覆盖:
//   1) 空变化射线 → 空盒
//   2) 单条 Z 射线 → 与 changedRayWorldAabb 手工结果逐字段一致
//   3) 多方向射线 → 并集非空且包含各源盒

#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Common/dexel_axis.h"
#include "Sim/Dexel/changed_dexel_ray.h"
#include "Sim/Dexel/changed_region.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Dexel/tri_dexel_boolean.h"
#include "test_runner.h"

#include <algorithm>

namespace {

using namespace camx::sim;

// 三方向实心 [0,10]³:每方向 2×2 网格,采样中心 0 与 5,间距 5。
TriDexelModel makeSolidCube() {
    TriDexelModel m;
    auto fill = [](DexelGrid& g) {
        g.configure(2, 2, 0.0, 0.0, 5.0, 5.0);
        for (DexelIntervals& ivs : g.rays) {
            ivs = DexelIntervals{{0.0, 10.0}};
        }
    };
    fill(m.xGrid);
    fill(m.yGrid);
    fill(m.zGrid);
    m.version = 3u;
    return m;
}

} // namespace

int main() {
    using namespace camx::sim;

    const TriDexelModel model = makeSolidCube();

    // 1) 空输入 → 空盒。
    CHECK(computeChangedRegion(model, {}).empty());

    // 2) 单条 Z 射线:与 changedRayWorldAabb 完全一致。
    const Aabb got = computeChangedRegion(model, {{DexelAxis::Z, 0u, 0u}});
    const Aabb want = changedRayWorldAabb({DexelAxis::Z, 0u, 0u}, model.zGrid);
    CHECK(!got.empty());
    CHECK_NEAR(got.min.x, want.min.x, 1e-12);
    CHECK_NEAR(got.min.y, want.min.y, 1e-12);
    CHECK_NEAR(got.min.z, want.min.z, 1e-12);
    CHECK_NEAR(got.max.x, want.max.x, 1e-12);
    CHECK_NEAR(got.max.y, want.max.y, 1e-12);
    CHECK_NEAR(got.max.z, want.max.z, 1e-12);

    // 3) 多方向并集:包含各源盒。
    const Aabb zBox = changedRayWorldAabb({DexelAxis::Z, 0u, 0u}, model.zGrid);
    const Aabb xBox = changedRayWorldAabb({DexelAxis::X, 0u, 0u}, model.xGrid);
    const Aabb both =
        computeChangedRegion(model, {{DexelAxis::Z, 0u, 0u}, {DexelAxis::X, 0u, 0u}});
    CHECK(!both.empty());
    CHECK(both.min.x <= std::min(zBox.min.x, xBox.min.x) + 1e-12);
    CHECK(both.min.y <= std::min(zBox.min.y, xBox.min.y) + 1e-12);
    CHECK(both.min.z <= std::min(zBox.min.z, xBox.min.z) + 1e-12);
    CHECK(both.max.x >= std::max(zBox.max.x, xBox.max.x) - 1e-12);
    CHECK(both.max.y >= std::max(zBox.max.y, xBox.max.y) - 1e-12);
    CHECK(both.max.z >= std::max(zBox.max.z, xBox.max.z) - 1e-12);

    // 4) 布尔差必须记录「实际移除材料」范围,而不是剩余材料。
    {
        DexelGrid before;
        before.configure(1, 1, 0.0, 0.0, 1.0, 1.0);
        before.ray(0, 0) = DexelIntervals{{0.0, 20.0}};

        DexelGrid sweep;
        sweep.configure(1, 1, 0.0, 0.0, 1.0, 1.0);
        sweep.ray(0, 0) = DexelIntervals{{10.0, 20.0}};

        TriDexelBoolean boolean;
        const BooleanUpdateResult r =
            boolean.subtractAxis(DexelAxis::Z, before, sweep);
        CHECK(r.ok);
        CHECK(r.changedRays.size() == 1);
        if (!r.changedRays.empty()) {
            const Aabb& cb = r.changedRays[0].changedBounds;
            CHECK_NEAR(cb.min.z, 10.0, 1e-12);
            CHECK_NEAR(cb.max.z, 20.0, 1e-12);
            const Aabb via = changedRayWorldAabb(r.changedRays[0], before);
            CHECK_NEAR(via.min.z, 10.0, 1e-12);
            CHECK_NEAR(via.max.z, 20.0, 1e-12);
        }
    }

    // 5) 整条射线被切空:剩余区间为空,仍须给出完整移除范围。
    {
        DexelGrid before;
        before.configure(1, 1, 0.0, 0.0, 1.0, 1.0);
        before.ray(0, 0) = DexelIntervals{{0.0, 20.0}};

        DexelGrid sweep;
        sweep.configure(1, 1, 0.0, 0.0, 1.0, 1.0);
        sweep.ray(0, 0) = DexelIntervals{{0.0, 20.0}};

        TriDexelBoolean boolean;
        const BooleanUpdateResult r =
            boolean.subtractAxis(DexelAxis::Z, before, sweep);
        CHECK(r.ok);
        CHECK(before.ray(0, 0).empty());
        CHECK(r.changedRays.size() == 1);
        if (!r.changedRays.empty()) {
            const Aabb& cb = r.changedRays[0].changedBounds;
            CHECK_NEAR(cb.min.z, 0.0, 1e-12);
            CHECK_NEAR(cb.max.z, 20.0, 1e-12);
        }
    }

    return camx::test::reportAndExit();
}
