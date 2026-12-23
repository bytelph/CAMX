// 扫掠深度结果校验测试(设计 §8)。
// 覆盖:合法结果、版本过期、区间乱序/重叠/非法/越界、单区间假设被违反、
//       rays 数量不匹配、统计量。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Sweep/sweep_depth_result.h"
#include "Sim/Sweep/sweep_result_validation.h"
#include "test_runner.h"

#include <initializer_list>
#include <limits>
#include <utility>

namespace {

using namespace camx::sim;

DexelIntervals mk(std::initializer_list<std::pair<double, double>> segs) {
    DexelIntervals r;
    r.reserve(segs.size());
    for (const auto& s : segs) {
        r.push_back({s.first, s.second});
    }
    return r;
}

// 基准结果:axis=Z、ROI 2x2、uMin=vMin=0、du=dv=1、depth=[0,10]、4 条空射线、
// triDexelBaseVersion=7。
SweepDepthResult makeResult() {
    SweepDepthResult r;
    r.axis = DexelAxis::Z;
    r.u0 = 0;
    r.v0 = 0;
    r.width = 2;
    r.height = 2;
    r.uMin = 0.0;
    r.vMin = 0.0;
    r.du = 1.0;
    r.dv = 1.0;
    r.depthMin = 0.0;
    r.depthMax = 10.0;
    r.rays.resize(4);
    r.triDexelBaseVersion = 7;
    return r;
}

DexelGrid makeGrid() {
    DexelGrid g;
    g.configure(2, 2, 0.0, 0.0, 1.0, 1.0);
    return g;
}

GeometryTolerance makeTol() { return GeometryTolerance{}; }

} // namespace

int main() {
    using namespace camx::sim;

    const DexelGrid grid = makeGrid();
    const GeometryTolerance tol = makeTol();
    const std::uint64_t kVersion = 7;

    // 1) 合法单区间,版本一致 → ok
    {
        SweepDepthResult r = makeResult();
        r.rays[0] = mk({{1.0, 2.0}});
        const SweepValidationReport rep = validateSweepDepthResult(r, grid, kVersion, tol);
        CHECK(rep.ok);
        CHECK(rep.errors.empty());
        CHECK(rep.coveredRays == 1);
        CHECK(rep.maxIntervalsPerRay == 1);
    }

    // 2) 版本不匹配 → error
    {
        SweepDepthResult r = makeResult();
        r.rays[0] = mk({{1.0, 2.0}});
        const SweepValidationReport rep = validateSweepDepthResult(r, grid, kVersion + 1, tol);
        CHECK(!rep.ok);
        CHECK(!rep.errors.empty());
    }

    // 3) 区间倒序 → error
    {
        SweepDepthResult r = makeResult();
        r.rays[0] = mk({{3.0, 4.0}, {1.0, 2.0}});
        const SweepValidationReport rep = validateSweepDepthResult(r, grid, kVersion, tol);
        CHECK(!rep.ok);
        CHECK(!rep.errors.empty());
    }

    // 4) 区间重叠 → error
    {
        SweepDepthResult r = makeResult();
        r.rays[0] = mk({{1.0, 3.0}, {2.0, 4.0}});
        const SweepValidationReport rep = validateSweepDepthResult(r, grid, kVersion, tol);
        CHECK(!rep.ok);
        CHECK(!rep.errors.empty());
    }

    // 5) begin >= end → error
    {
        SweepDepthResult r = makeResult();
        r.rays[0] = mk({{2.0, 1.0}});
        const SweepValidationReport rep = validateSweepDepthResult(r, grid, kVersion, tol);
        CHECK(!rep.ok);
        CHECK(!rep.errors.empty());
    }

    // 6) 端点低于 depthMin → error
    {
        SweepDepthResult r = makeResult();
        r.rays[0] = mk({{-1.0, 2.0}});
        const SweepValidationReport rep = validateSweepDepthResult(r, grid, kVersion, tol);
        CHECK(!rep.ok);
        CHECK(!rep.errors.empty());
    }

    // 7) singleIntervalVerified=true 但某射线有 2 个区间 → error(违反分类假设)
    {
        SweepDepthResult r = makeResult();
        r.singleIntervalVerified = true;
        r.rays[0] = mk({{1.0, 2.0}, {3.0, 4.0}});
        const SweepValidationReport rep = validateSweepDepthResult(r, grid, kVersion, tol);
        CHECK(!rep.ok);
        CHECK(!rep.errors.empty());
    }

    // 8) rays.size() != width*height → error
    {
        SweepDepthResult r = makeResult();
        r.rays.resize(3);
        const SweepValidationReport rep = validateSweepDepthResult(r, grid, kVersion, tol);
        CHECK(!rep.ok);
        CHECK(!rep.errors.empty());
    }

    // 9) 统计:两条覆盖射线、最大区间数 2;多区间且未标记 fallback → warning,仍 ok
    {
        SweepDepthResult r = makeResult();
        r.rays[0] = mk({{1.0, 2.0}, {3.0, 4.0}});
        r.rays[1] = mk({{2.0, 3.0}});
        const SweepValidationReport rep = validateSweepDepthResult(r, grid, kVersion, tol);
        CHECK(rep.ok);
        CHECK(rep.coveredRays == 2);
        CHECK(rep.maxIntervalsPerRay == 2);
        CHECK(!rep.warnings.empty()); // fallbackUsed=false
    }

    // 10) ROI 越界(u0+width > uCount)→ error
    {
        SweepDepthResult r = makeResult();
        r.u0 = 1; // 1 + 2 > modelGrid.uCount(2)
        const SweepValidationReport rep = validateSweepDepthResult(r, grid, kVersion, tol);
        CHECK(!rep.ok);
        CHECK(!rep.errors.empty());
    }

    // 11) 采样参数与 modelGrid 不一致 → error
    {
        SweepDepthResult r = makeResult();
        r.uMin = 5.0; // 与 modelGrid.uMin=0 不符
        const SweepValidationReport rep = validateSweepDepthResult(r, grid, kVersion, tol);
        CHECK(!rep.ok);
        CHECK(!rep.errors.empty());
    }

    // 12) 区间短于 minIntervalLength → error
    {
        SweepDepthResult r = makeResult();
        r.rays[0] = mk({{1.0, 1.0 + 1e-12}}); // 长度 1e-12 < minIntervalLength(1e-9)
        const SweepValidationReport rep = validateSweepDepthResult(r, grid, kVersion, tol);
        CHECK(!rep.ok);
        CHECK(!rep.errors.empty());
    }

    // 13) 深度范围非有限(NaN)→ error(端点范围检查不得静默通过)
    {
        SweepDepthResult r = makeResult();
        r.depthMax = std::numeric_limits<double>::quiet_NaN();
        const SweepValidationReport rep = validateSweepDepthResult(r, grid, kVersion, tol);
        CHECK(!rep.ok);
        CHECK(!rep.errors.empty());
    }

    // 14) 深度范围倒置(depthMin > depthMax)→ error
    {
        SweepDepthResult r = makeResult();
        r.depthMin = 9.0;
        r.depthMax = 1.0;
        const SweepValidationReport rep = validateSweepDepthResult(r, grid, kVersion, tol);
        CHECK(!rep.ok);
        CHECK(!rep.errors.empty());
    }

    // 15) modelGrid 的 uMin/vMin 非有限 → error(不得因 NaN 比较而为假而漏检)
    {
        DexelGrid badGrid = makeGrid();
        badGrid.uMin = std::numeric_limits<double>::quiet_NaN();
        SweepDepthResult r = makeResult();
        const SweepValidationReport rep =
            validateSweepDepthResult(r, badGrid, kVersion, tol);
        CHECK(!rep.ok);
        CHECK(!rep.errors.empty());
    }

    return camx::test::reportAndExit();
}
