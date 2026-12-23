// 射线区间并集与 SweepMask：串行/并行/乱序结果一致。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Common/task_pool.h"
#include "Sim/Dexel/dexel_interval.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Sweep/sweep_mask.h"
#include "test_runner.h"

#include <algorithm>
#include <array>
#include <vector>

namespace {
using namespace camx::sim;

SweepDepthResult makeResult(DexelAxis axis, int u0, int v0, int w, int h,
                            const DexelInterval& iv) {
    SweepDepthResult r;
    r.axis = axis;
    r.u0 = u0;
    r.v0 = v0;
    r.width = w;
    r.height = h;
    r.uMin = -8.0;
    r.vMin = -8.0;
    r.du = 0.5;
    r.dv = 0.5;
    r.depthMin = -100.0;
    r.depthMax = 100.0;
    r.rays.assign(static_cast<std::size_t>(w) * h, DexelIntervals{});
    for (std::size_t i = 0; i < r.rays.size(); ++i) r.rays[i] = {iv};
    return r;
}

void expectSameMask(const SweepMask& a, const SweepMask& b) {
    for (DexelAxis axis : kAllAxes) {
        const DexelGrid& ga = a.grid(axis);
        const DexelGrid& gb = b.grid(axis);
        CHECK(ga.uCount == gb.uCount);
        CHECK(ga.vCount == gb.vCount);
        for (int v = 0; v < std::min(ga.vCount, gb.vCount); ++v) {
            for (int u = 0; u < std::min(ga.uCount, gb.uCount); ++u) {
                const DexelIntervals& ia = ga.ray(u, v);
                const DexelIntervals& ib = gb.ray(u, v);
                CHECK(ia.size() == ib.size());
                for (std::size_t k = 0; k < std::min(ia.size(), ib.size()); ++k) {
                    CHECK(ia[k].begin == ib[k].begin);
                    CHECK(ia[k].end == ib[k].end);
                }
            }
        }
    }
}

} // namespace

int main() {
    using namespace camx::sim;
    const GeometryTolerance tol;

    // ---- 区间并集 ----
    {
        DexelIntervals a = {{0.0, 1.0}, {3.0, 4.0}};
        DexelIntervals b = {{0.5, 2.0}, {2.5, 3.5}};
        const DexelIntervals u = unionIntervals(a, b, tol);
        CHECK(u.size() == 2);
        if (u.size() == 2) {
            CHECK_NEAR(u[0].begin, 0.0, 1e-12);
            CHECK_NEAR(u[0].end, 2.0, 1e-12);
            CHECK_NEAR(u[1].begin, 2.5, 1e-12);
            CHECK_NEAR(u[1].end, 4.0, 1e-12);
        }
        const DexelIntervals u2 = unionIntervals(b, a, tol);
        CHECK(u2.size() == u.size());
        for (std::size_t i = 0; i < std::min(u.size(), u2.size()); ++i) {
            CHECK(u[i].begin == u2[i].begin);
            CHECK(u[i].end == u2[i].end);
        }
    }

    // ---- SweepMask 串行 / 并行 / 乱序 ----
    {
        TriDexelModel model;
        for (DexelAxis axis : kAllAxes) model.grid(axis).configure(32, 32, -8.0, -8.0, 0.5, 0.5);

        SweepMask maskSerial(model);
        SweepMask maskSerialShuffled(model);
        SweepMask maskParallel(model);
        CHECK(maskSerial.grid(DexelAxis::Z).uCount == 32);
        CHECK(maskSerial.empty());

        std::array<SweepDepthResult, 3> results = {
            makeResult(DexelAxis::Z, 0, 0, 16, 32, {0.0, 1.0}),
            makeResult(DexelAxis::Z, 8, 0, 16, 32, {0.5, 2.0}),
            makeResult(DexelAxis::Z, 0, 8, 16, 16, {3.0, 4.0}),
        };
        for (const SweepDepthResult& r : results) maskSerial.addResult(r);
        for (std::size_t i : {2u, 0u, 1u}) maskSerialShuffled.addResult(results[i]);

        TaskPool pool(8);
        std::array<std::vector<SweepDepthResult>, 3> batch;
        for (const SweepDepthResult& r : results) batch[2].push_back(r);
        maskParallel.addBatch(batch, pool);

        expectSameMask(maskSerial, maskSerialShuffled);
        expectSameMask(maskSerial, maskParallel);
        CHECK(!maskSerial.empty());
        CHECK(maskSerial.memoryBytes() > 0);
    }

    // ---- 大网格稀疏掩码：只物化被覆盖的 tile，不能 materializeAll ----
    {
        TriDexelModel big;
        for (DexelAxis axis : kAllAxes)
            big.grid(axis).configure(2000, 2000, 0.0, 0.0, 0.5, 0.5);
        SweepMask mask(big);
        std::array<std::vector<SweepDepthResult>, 3> batch;
        batch[2].push_back(makeResult(DexelAxis::Z, 1000, 1000, 16, 16, {0.0, 1.0}));
        TaskPool pool(8);
        mask.addBatch(batch, pool);
        CHECK(!mask.empty());
        CHECK(mask.memoryBytes() < 20u * 1024u * 1024u);
    }

    return camx::test::reportAndExit();
}
