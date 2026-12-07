// 端到端运动段处理器(设计 §9 / 方案 §15.1)。
//
// 覆盖:
//   1) 平底刀开槽 → Applied、version+1、changedRays/changedRegion 非空、CPU fallback
//   2) 刀具远离 → NoInteraction、version 不变
//   3) 五轴姿态变化 → CPU 多区间 fallback、Applied
//   4) 传 ChunkManager → 产生 dirty chunk
//   5) 单方向校验失败 → Rejected、model 完全不变(事务原子性)

#include "Sim/Chunk/chunk_manager.h"
#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/NC/tool_pose_interpolator.h"
#include "Sim/Pipeline/motion_segment_processor.h"
#include "Sim/Sweep/sweep_depth_sampler.h"
#include "Sim/Sweep/swept_aabb.h"
#include "Sim/Tool/analytic_surface.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"
#include "test_runner.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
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

// 三方向实心立方体 [lo,hi]³(采样中心约定)。
TriDexelModel makeSolidCube(double lo, double hi, double step) {
    TriDexelModel m;
    m.xGrid = buildSolidGrid(lo, hi, step);
    m.yGrid = buildSolidGrid(lo, hi, step);
    m.zGrid = buildSolidGrid(lo, hi, step);
    return m;
}

bool sameGrid(const DexelGrid& a, const DexelGrid& b) {
    if (a.uCount != b.uCount || a.vCount != b.vCount || a.rays.size() != b.rays.size())
        return false;
    for (std::size_t i = 0; i < a.rays.size(); ++i) {
        if (a.rays[i].size() != b.rays[i].size()) return false;
        for (std::size_t k = 0; k < a.rays[i].size(); ++k) {
            if (a.rays[i][k].begin != b.rays[i][k].begin ||
                a.rays[i][k].end != b.rays[i][k].end)
                return false;
        }
    }
    return true;
}

bool sameModel(const TriDexelModel& a, const TriDexelModel& b) {
    return a.version == b.version && sameGrid(a.xGrid, b.xGrid) &&
           sameGrid(a.yGrid, b.yGrid) && sameGrid(a.zGrid, b.zGrid);
}

} // namespace

int main() {
    using namespace camx::sim;

    const GeometryTolerance tol;
    const ToolProfile profile = makeFlatEndProfile(6.0, 20.0);
    const ToolMesh tool = revolveProfile(profile, 48, 1);

    MotionSegmentOptions opts;
    opts.useGpu = false;

    // ================= 1) 开槽 =================
    {
        TriDexelModel model = makeSolidCube(0.0, 20.0, 1.0);
        model.version = 5u;
        MotionSegmentProcessor proc(tol, opts);

        const ToolPose start = makeToolPose({10, 10, 15}, {0, 0, 1});
        const ToolPose end = makeToolPose({12, 10, 15}, {0, 0, 1});
        const MotionSegmentResult r = proc.process(model, profile, tool, start, end, 42u);

        CHECK(r.status == MotionSegmentStatus::Applied);
        CHECK(r.beforeVersion == 5u);
        CHECK(r.afterVersion == 6u);
        CHECK(model.version == 6u);
        CHECK(!r.changedRays.empty());
        CHECK(!r.changedRegion.empty());
        CHECK(r.changedRegion.intersects(Aabb{{0, 0, 0}, {20, 20, 20}}));
        std::size_t fallbacks = 0;
        for (int a = 0; a < 3; ++a) {
            if (r.stats.fallback[a]) ++fallbacks;
        }
        CHECK(fallbacks == 3);
        CHECK(r.stats.changedRayCount == r.changedRays.size());
    }

    // ================= 2) 无交互 =================
    {
        TriDexelModel model = makeSolidCube(0.0, 20.0, 1.0);
        model.version = 2u;
        MotionSegmentProcessor proc(tol, opts);
        const ToolPose farPose = makeToolPose({100, 100, 100}, {0, 0, 1});
        const MotionSegmentResult r =
            proc.process(model, profile, tool, farPose, farPose, 1u);
        CHECK(r.status == MotionSegmentStatus::NoInteraction);
        CHECK(model.version == 2u);
        CHECK(r.changedRays.empty());
    }

    // ================= 3) 五轴姿态变化 → CPU fallback =================
    {
        TriDexelModel model = makeSolidCube(0.0, 20.0, 1.0);
        model.version = 0u;
        MotionSegmentOptions o2;
        o2.useGpu = true;
        MotionSegmentProcessor proc(tol, o2);

        const ToolPose start = makeToolPose({10, 10, 10}, {0, 0, 1});
        const ToolPose end = makeToolPose({10, 10, 10}, {1, 0, 0});
        const MotionSegmentResult r = proc.process(model, profile, tool, start, end, 7u);
        CHECK(r.status == MotionSegmentStatus::Applied);
        CHECK(model.version == 1u);
        for (int a = 0; a < 3; ++a) {
            CHECK(r.stats.fallback[a]);
        }
    }

    // ================= 4) Dirty Chunk =================
    {
        TriDexelModel model = makeSolidCube(0.0, 20.0, 1.0);
        ChunkManager chunks(ChunkManagerConfig{Vec3{0, 0, 0}, 8.0, 1}, tol);
        MotionSegmentProcessor proc(tol, opts);
        const ToolPose start = makeToolPose({10, 10, 15}, {0, 0, 1});
        const ToolPose end = makeToolPose({12, 10, 15}, {0, 0, 1});
        const MotionSegmentResult r = proc.process(model, profile, tool, start, end, 3u, &chunks);
        CHECK(r.status == MotionSegmentStatus::Applied);
        CHECK(r.stats.dirtyChunkCount > 0);
        CHECK(!chunks.consumeDirtyChunks().empty());
    }

    // ================= 5) 单方向校验失败 → Rejected、model 不变 =================
    {
        TriDexelModel model = makeSolidCube(0.0, 20.0, 1.0);
        model.version = 5u;
        const TriDexelModel before = model;

        const ToolPose start = makeToolPose({10, 10, 15}, {0, 0, 1});
        const ToolPose end = makeToolPose({12, 10, 15}, {0, 0, 1});
        const auto poseSet = ToolPoseInterpolator::interpolate(start, end, {});
        const Aabb swept = computeSweptAabb(tool.bounds, poseSet.poses, 0.0);
        const Aabb roi = swept.intersection(triDexelModelAabb(model));
        CHECK(!roi.empty());

        SweepDepthSampler cpu(tol);
        std::array<SweepDepthResult, 3> results;
        for (int i = 0; i < 3; ++i) {
            const DexelAxis axis = static_cast<DexelAxis>(i);
            results[static_cast<std::size_t>(i)] =
                cpu.sample(axis, model.grid(axis), swept, tool, poseSet.poses);
            results[static_cast<std::size_t>(i)].motionSegmentId = 9u;
            results[static_cast<std::size_t>(i)].triDexelBaseVersion = 5u;
        }
        results[0].triDexelBaseVersion = 4u; // X 方向过期

        MotionSegmentProcessor proc(tol, opts);
        const MotionSegmentResult r =
            proc.applySweepResults(model, results, 9u, nullptr);

        CHECK(r.status == MotionSegmentStatus::Rejected);
        CHECK(!r.message.empty());
        CHECK(sameModel(model, before)); // version 与三方向区间全部不变
    }

    // ================= 6) 连续扫掠网格(5 轴球头刀) =================
    {
        TriDexelModel model = makeSolidCube(0.0, 20.0, 1.0);
        model.version = 0u;
        MotionSegmentOptions o;
        o.useGpu = false;
        o.sweepGeometry = SweepGeometry::Continuous;
        MotionSegmentProcessor proc(tol, o);

        const ToolProfile ball = makeBallEndProfile(6.0, 20.0);
        const ToolMesh ballTool = revolveProfile(ball, 32, 8);
        const ToolPose start = makeToolPose({10, 10, 15}, {0, 0, 1});
        const ToolPose end = makeToolPose({12, 10, 15}, {0.2, 0.0, 0.98});
        const MotionSegmentResult r =
            proc.process(model, ball, ballTool, start, end, 7u);

        CHECK(r.status == MotionSegmentStatus::Applied);
        CHECK(model.version == 1u);
        CHECK(!r.changedRays.empty());
        CHECK(r.stats.fallback[0] && r.stats.fallback[1] && r.stats.fallback[2]);
        CHECK(r.stats.continuous[0] && r.stats.continuous[1] && r.stats.continuous[2]);
    }

    // ================= 7) 连续扫掠网格(3 轴平底刀,底面全切向) =================
    {
        TriDexelModel model = makeSolidCube(0.0, 20.0, 1.0);
        model.version = 0u;
        MotionSegmentOptions o;
        o.useGpu = false;
        o.sweepGeometry = SweepGeometry::Continuous;
        MotionSegmentProcessor proc(tol, o);

        const ToolPose start = makeToolPose({10, 10, 15}, {0, 0, 1});
        const ToolPose end = makeToolPose({12, 10, 15}, {0, 0, 1});
        const MotionSegmentResult r = proc.process(model, profile, tool, start, end, 11u);

        CHECK(r.status == MotionSegmentStatus::Applied);
        CHECK(model.version == 1u);
        CHECK(r.stats.continuous[0] && r.stats.continuous[1] && r.stats.continuous[2]);
        CHECK(!r.changedRays.empty());

        // 刀底扫过之处材料顶面 = 刀具底面 z=15。
        const DexelGrid& zg = model.zGrid;
        const double zx = 11.0, zy = 10.0;
        const int ui = static_cast<int>(std::lround((zx - zg.uMin) / zg.du));
        const int vi = static_cast<int>(std::lround((zy - zg.vMin) / zg.dv));
        CHECK(zg.inRange(ui, vi));
        if (zg.inRange(ui, vi)) {
            const DexelIntervals& iv = zg.ray(ui, vi);
            CHECK(!iv.empty());
            if (!iv.empty()) CHECK_NEAR(iv.back().end, 15.0, 0.1);
        }
        // 刀具轮廓外的射线保持毛坯原状。
        const int ox = static_cast<int>(std::lround((16.0 - zg.uMin) / zg.du));
        if (zg.inRange(ox, vi)) {
            const DexelIntervals& iv = zg.ray(ox, vi);
            CHECK(iv.size() == 1);
            if (!iv.empty()) CHECK_NEAR(iv.back().end, 20.0, 1e-9);
        }
    }

    // ================= 8) Continuous 优先于单区间 GPU 路径 =================
    {
        TriDexelModel model = makeSolidCube(0.0, 20.0, 1.0);
        MotionSegmentOptions o;
        o.useGpu = true;                                  // GUI 默认
        o.sweepGeometry = SweepGeometry::Continuous;      // 必须压过 GPU 离散 min/max
        MotionSegmentProcessor proc(tol, o);

        const ToolPose start = makeToolPose({10, 10, 15}, {0, 0, 1});
        const ToolPose end = makeToolPose({12, 10, 15}, {0, 0, 1});
        const MotionSegmentResult r = proc.process(model, profile, tool, start, end, 12u);

        CHECK(r.status == MotionSegmentStatus::Applied);
        for (int a = 0; a < 3; ++a) {
            CHECK(r.stats.continuous[a]);
            CHECK(!r.stats.gpuPath[a]); // 没有走离散位姿 min/max
        }
    }

    // ================= 9) 显式 Discrete 时不构建连续网格 =================
    {
        TriDexelModel model = makeSolidCube(0.0, 20.0, 1.0);
        MotionSegmentOptions o;
        o.useGpu = false;
        o.sweepGeometry = SweepGeometry::Discrete;
        MotionSegmentProcessor proc(tol, o);

        const ToolPose start = makeToolPose({10, 10, 15}, {0, 0, 1});
        const ToolPose end = makeToolPose({12, 10, 15}, {0, 0, 1});
        const MotionSegmentResult r = proc.process(model, profile, tool, start, end, 13u);

        CHECK(r.status == MotionSegmentStatus::Applied);
        for (int a = 0; a < 3; ++a) CHECK(!r.stats.continuous[a]);
    }

    // ================= 10) 斜向(带 Z 向速度)平整段:连续 vs 离散材料一致性 =================
    {
        TriDexelModel mc = makeSolidCube(0.0, 20.0, 1.0);
        TriDexelModel md = makeSolidCube(0.0, 20.0, 1.0);
        MotionSegmentOptions oc;
        oc.useGpu = false;
        oc.sweepGeometry = SweepGeometry::Continuous;
        MotionSegmentOptions od = oc;
        od.sweepGeometry = SweepGeometry::Discrete;
        MotionSegmentProcessor pc(tol, oc);
        MotionSegmentProcessor pd(tol, od);

        const ToolPose start = makeToolPose({10, 10, 16}, {0, 0, 1});
        const ToolPose end = makeToolPose({14, 10, 15}, {0, 0, 1});
        const MotionSegmentResult rc = pc.process(mc, profile, tool, start, end, 20u);
        const MotionSegmentResult rd = pd.process(md, profile, tool, start, end, 20u);

        CHECK(rc.status == MotionSegmentStatus::Applied);
        CHECK(rd.status == MotionSegmentStatus::Applied);
        CHECK(rc.stats.continuous[0] && rc.stats.continuous[1] && rc.stats.continuous[2]);

        // 连续扫掠体的下包络面应与解析值一致:刀心 z 从 16 线性降到 15,
        // 点 (x,10) 的下包络 = 覆盖它的最靠后刀位的 z = 16 - (min(14,x+3)-10)/4。
        const DexelGrid& gc = mc.zGrid;
        const DexelGrid& gd = md.zGrid;
        int compared = 0;
        double maxErr = 0.0;
        for (int u = 0; u < gc.uCount; ++u) {
            const double x = gc.uMin + static_cast<double>(u) * gc.du;
            if (x < 8.0 || x > 16.0) continue; // 轮廓边缘一个 Dexel 不判
            const double expected = 16.0 - (std::min(14.0, x + 3.0) - 10.0) / 4.0;
            const int v = static_cast<int>(std::lround((10.0 - gc.vMin) / gc.dv));
            if (!gc.inRange(u, v) || gc.ray(u, v).empty()) continue;
            const double tc = gc.ray(u, v).back().end;
            ++compared;
            maxErr = std::max(maxErr, std::fabs(tc - expected));
            // 离散位姿并集不应比连续更浅(允许一个位姿步长的误差)。
            const DexelIntervals& id = gd.ray(u, v);
            if (!id.empty()) CHECK(id.back().end >= tc - 0.06);
        }
        CHECK(compared >= 8);
        CHECK(maxErr <= 0.06);
    }

    return camx::test::reportAndExit();
}
