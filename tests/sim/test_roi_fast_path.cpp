// ROI 就地事务快速路径与完整「拷贝 + 全网格扫描」路径的等价性测试。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Common/task_pool.h"
#include "Sim/Demo/three_axis_demo.h"
#include "Sim/Pipeline/motion_segment_processor.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"
#include "test_runner.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace {

using namespace camx::sim;

void compareGrids(const DexelGrid& a, const DexelGrid& b, const char* label) {
    CHECK(a.uCount == b.uCount);
    CHECK(a.vCount == b.vCount);
    CHECK_NEAR(a.uMin, b.uMin, 1e-12);
    CHECK_NEAR(a.vMin, b.vMin, 1e-12);
    CHECK_NEAR(a.du, b.du, 1e-12);
    CHECK_NEAR(a.dv, b.dv, 1e-12);
    if (a.uCount != b.uCount || a.vCount != b.vCount) return;
    std::size_t mismatches = 0;
    for (int v = 0; v < a.vCount; ++v) {
        for (int u = 0; u < a.uCount; ++u) {
            const DexelIntervals& ra = a.ray(u, v);
            const DexelIntervals& rb = b.ray(u, v);
            if (ra.size() != rb.size()) {
                ++mismatches;
                continue;
            }
            for (std::size_t k = 0; k < ra.size(); ++k) {
                if (std::fabs(ra[k].begin - rb[k].begin) > 1e-9 ||
                    std::fabs(ra[k].end - rb[k].end) > 1e-9) {
                    ++mismatches;
                    break;
                }
            }
        }
    }
    if (mismatches != 0)
        std::printf("grid %s: %zu rays differ\n", label, mismatches);
    CHECK(mismatches == 0);
}

struct RayKey {
    int axis, u, v;
    bool operator<(const RayKey& o) const {
        if (axis != o.axis) return axis < o.axis;
        if (u != o.u) return u < o.u;
        return v < o.v;
    }
};

std::vector<RayKey> keysOf(const std::vector<ChangedDexelRay>& rays) {
    std::vector<RayKey> keys;
    keys.reserve(rays.size());
    for (const ChangedDexelRay& r : rays)
        keys.push_back({static_cast<int>(r.axis), static_cast<int>(r.u),
                        static_cast<int>(r.v)});
    std::sort(keys.begin(), keys.end());
    return keys;
}

} // namespace

int main() {
    constexpr double kStep = 1.0;
    TriDexelModel base = makeSolidStock(RectangularStockSpec{60.0, 40.0, 20.0}, kStep);
    TriDexelModel full = base;
    TriDexelModel fast = base;
    TriDexelModel fastPar = base;
    TaskPool pool(8);

    const ToolProfile profile = makeFlatEndProfile(6.0, 20.0);
    const ToolMesh tool = revolveProfileWithTolerance(profile, 0.01);
    const Vec3 axis{0.0, 0.0, 1.0};

    MotionSegmentOptions opts;
    opts.useGpu = false;
    opts.sweepGeometry = SweepGeometry::Continuous;
    opts.interpolation.maxLinearStep = 1.0;
    opts.roiFastPath = false;
    MotionSegmentProcessor fullProc(GeometryTolerance{}, opts);
    opts.roiFastPath = true;
    MotionSegmentProcessor fastProc(GeometryTolerance{}, opts);
    MotionSegmentProcessor fastParProc(GeometryTolerance{}, opts, &pool);

    // 两段切削，第二段换到另一条槽，验证版本与已有状态上的等价性。
    const ToolPose moves[3] = {makeToolPose({10.0, 20.0, 18.0}, axis),
                               makeToolPose({50.0, 20.0, 18.0}, axis),
                               makeToolPose({50.0, 10.0, 18.0}, axis)};
    for (int i = 0; i < 2; ++i) {
        const MotionSegmentResult rf =
            fullProc.process(full, profile, tool, moves[i], moves[i + 1],
                             static_cast<std::uint64_t>(i + 1), nullptr);
        const MotionSegmentResult rs =
            fastProc.process(fast, profile, tool, moves[i], moves[i + 1],
                             static_cast<std::uint64_t>(i + 1), nullptr);
        const MotionSegmentResult rp =
            fastParProc.process(fastPar, profile, tool, moves[i], moves[i + 1],
                                static_cast<std::uint64_t>(i + 1), nullptr);
        CHECK(rf.status == MotionSegmentStatus::Applied);
        CHECK(rs.status == MotionSegmentStatus::Applied);
        CHECK(rp.status == MotionSegmentStatus::Applied);
        CHECK(full.version == fast.version);
        CHECK(fast.version == fastPar.version);
        CHECK(rp.changedRays.size() == rs.changedRays.size());
        {
            const std::vector<RayKey> kp = keysOf(rp.changedRays);
            const std::vector<RayKey> ks = keysOf(rs.changedRays);
            CHECK(kp.size() == ks.size());
            for (std::size_t k = 0; k < std::min(kp.size(), ks.size()); ++k) {
                CHECK(kp[k].axis == ks[k].axis);
                CHECK(kp[k].u == ks[k].u);
                CHECK(kp[k].v == ks[k].v);
            }
        }
        CHECK(rs.changedRays.size() == rf.changedRays.size());
        const std::vector<RayKey> kf = keysOf(rf.changedRays);
        const std::vector<RayKey> ks = keysOf(rs.changedRays);
        CHECK(kf.size() == ks.size());
        for (std::size_t k = 0; k < std::min(kf.size(), ks.size()); ++k) {
            CHECK(kf[k].axis == ks[k].axis);
            CHECK(kf[k].u == ks[k].u);
            CHECK(kf[k].v == ks[k].v);
        }
        CHECK_NEAR(rs.changedRegion.min.x, rf.changedRegion.min.x, 1e-9);
        CHECK_NEAR(rs.changedRegion.min.y, rf.changedRegion.min.y, 1e-9);
        CHECK_NEAR(rs.changedRegion.min.z, rf.changedRegion.min.z, 1e-9);
        CHECK_NEAR(rs.changedRegion.max.x, rf.changedRegion.max.x, 1e-9);
        CHECK_NEAR(rs.changedRegion.max.y, rf.changedRegion.max.y, 1e-9);
        CHECK_NEAR(rs.changedRegion.max.z, rf.changedRegion.max.z, 1e-9);
    }

    compareGrids(full.xGrid, fast.xGrid, "X");
    compareGrids(full.yGrid, fast.yGrid, "Y");
    compareGrids(full.zGrid, fast.zGrid, "Z");
    compareGrids(fast.xGrid, fastPar.xGrid, "parX");
    compareGrids(fast.yGrid, fastPar.yGrid, "parY");
    compareGrids(fast.zGrid, fastPar.zGrid, "parZ");

    // 非零 Tile 起点、首尾非整行，覆盖串行/并行分界及空方向。
    for (int covered : {0, 1, 4095, 4096, 4160}) {
        auto expected = makeSolidStock(RectangularStockSpec{96, 96, 20}, 1.0);
        auto actual = expected;
        std::array<SweepDepthResult, 3> sweeps{};
        for (int i = 0; i < 3; ++i) {
            auto& s = sweeps[i];
            s.axis = static_cast<DexelAxis>(i);
            const auto& grid = expected.grid(s.axis);
            s.uMin = grid.uMin;
            s.vMin = grid.vMin;
            s.du = grid.du;
            s.dv = grid.dv;
            s.triDexelBaseVersion = expected.version;
            if (s.axis != DexelAxis::Z) continue;
            s.u0 = 7;
            s.v0 = 19;
            s.width = 64;
            s.height = 65;
            s.depthMax = 20;
            s.rays.resize(s.width * s.height);
            for (int k = 0; k < covered; ++k) s.rays[k].push_back({14, 20});
        }
        const auto a = fullProc.applySweepResults(expected, sweeps, 1);
        const auto b = fastParProc.applySweepResults(actual, sweeps, 1);
        CHECK(a.status == MotionSegmentStatus::Applied);
        CHECK(b.status == a.status);
        CHECK(actual.version == expected.version);
        CHECK(b.changedRays.size() == static_cast<std::size_t>(covered));
        compareGrids(expected.zGrid, actual.zGrid, "offset ROI");
    }

    return camx::test::reportAndExit();
}
