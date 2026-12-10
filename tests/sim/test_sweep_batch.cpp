// 多运动段批处理(设计 §13 / 审计 #8)。
//
// 合并条件:相邻段首尾相接(位置容差内)、刀轴一致、刀尖路径共线。
// 合并后一次采样 + 一次事务布尔 + 一次 version 自增;结果必须与逐段顺序处理等价。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Pipeline/motion_segment_processor.h"
#include "Sim/Pipeline/sweep_batch.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"
#include "test_runner.h"

#include <cmath>
#include <vector>

namespace {

using namespace camx::sim;

DexelGrid buildSolidGrid(double lo, double hi, double step) {
    const int n = static_cast<int>(std::lround((hi - lo) / step)) + 1;
    DexelGrid g;
    g.configure(n, n, lo, lo, step, step);
    g.fillSolid({lo, hi});
    return g;
}

TriDexelModel makeSolidCube(double lo, double hi, double step) {
    TriDexelModel m;
    m.xGrid = buildSolidGrid(lo, hi, step);
    m.yGrid = buildSolidGrid(lo, hi, step);
    m.zGrid = buildSolidGrid(lo, hi, step);
    return m;
}

bool sameGrid(const DexelGrid& a, const DexelGrid& b) {
    if (a.uCount != b.uCount || a.vCount != b.vCount) return false;
    for (int v = 0; v < a.vCount; ++v) {
        for (int u = 0; u < a.uCount; ++u) {
            const DexelIntervals& ra = a.ray(u, v);
            const DexelIntervals& rb = b.ray(u, v);
            if (ra.size() != rb.size()) return false;
            for (std::size_t k = 0; k < ra.size(); ++k) {
                if (std::fabs(ra[k].begin - rb[k].begin) > 1e-9 ||
                    std::fabs(ra[k].end - rb[k].end) > 1e-9)
                    return false;
            }
        }
    }
    return true;
}

// 连续扫掠路径下合并段与逐段并不逐位相同(每段各有起/终球冠),按深度差比较。
double gridMaxDiff(const DexelGrid& a, const DexelGrid& b) {
    double worst = 0.0;
    if (a.uCount != b.uCount || a.vCount != b.vCount) return 1.0;
    for (int v = 0; v < a.vCount; ++v) {
        for (int u = 0; u < a.uCount; ++u) {
            const DexelIntervals& ra = a.ray(u, v);
            const DexelIntervals& rb = b.ray(u, v);
            const std::size_t m = std::min(ra.size(), rb.size());
            for (std::size_t k = 0; k < m; ++k) {
                worst = std::max(worst, std::fabs(ra[k].begin - rb[k].begin));
                worst = std::max(worst, std::fabs(ra[k].end - rb[k].end));
            }
            if (ra.size() != rb.size()) worst = std::max(worst, 1.0);
        }
    }
    return worst;
}

} // namespace

int main() {
    using namespace camx::sim;

    const GeometryTolerance tol;
    const ToolProfile profile = makeFlatEndProfile(6.0, 20.0);
    const ToolMesh tool = revolveProfile(profile, 48, 1);

    const SweepBatchSegment s0{makeToolPose({8, 10, 15}, {0, 0, 1}),
                               makeToolPose({10, 10, 15}, {0, 0, 1})};
    const SweepBatchSegment s1{makeToolPose({10, 10, 15}, {0, 0, 1}),
                               makeToolPose({12, 10, 15}, {0, 0, 1})};

    // ---- canMerge 条件 ----
    CHECK(SweepBatch::canMerge(s0, s1));
    {
        SweepBatchSegment gap = s1;
        gap.start = makeToolPose({10.1, 10, 15}, {0, 0, 1});
        CHECK(!SweepBatch::canMerge(s0, gap));
    }
    {
        SweepBatchSegment turn = s1;
        turn.start = makeToolPose({10, 10, 15}, {1, 0, 0});
        CHECK(!SweepBatch::canMerge(s0, turn));
    }
    {
        SweepBatchSegment bend = s1;
        bend.end = makeToolPose({12, 12, 15}, {0, 0, 1});
        CHECK(!SweepBatch::canMerge(s0, bend));
    }

    // ---- 合并处理:version 只 +1 ----
    MotionSegmentOptions opts;
    opts.useGpu = false;
    {
        TriDexelModel model = makeSolidCube(0.0, 20.0, 1.0);
        MotionSegmentProcessor proc(tol, opts);
        SweepBatch batch;
        const SweepBatchResult r =
            batch.process(proc, model, profile, tool, {s0, s1}, 1u, nullptr);
        CHECK(r.merged);
        CHECK(r.result.status == MotionSegmentStatus::Applied);
        CHECK(model.version == 1u);
        CHECK(!r.result.changedRays.empty());
    }

    // ---- 等价性:合并 vs 逐段(离散路径:逐位相同) ----
    {
        TriDexelModel merged = makeSolidCube(0.0, 20.0, 1.0);
        TriDexelModel sequential = makeSolidCube(0.0, 20.0, 1.0);
        MotionSegmentOptions discrete = opts;
        discrete.sweepGeometry = SweepGeometry::Discrete;

        MotionSegmentProcessor p1(tol, discrete);
        SweepBatch batch;
        const SweepBatchResult br =
            batch.process(p1, merged, profile, tool, {s0, s1}, 1u, nullptr);
        CHECK(br.merged);

        MotionSegmentProcessor p2(tol, discrete);
        CHECK(p2.process(sequential, profile, tool, s0.start, s0.end, 1u).status ==
              MotionSegmentStatus::Applied);
        CHECK(p2.process(sequential, profile, tool, s1.start, s1.end, 2u).status ==
              MotionSegmentStatus::Applied);

        CHECK(sequential.version == 2u); // 逐段两次提交
        CHECK(sameGrid(merged.xGrid, sequential.xGrid));
        CHECK(sameGrid(merged.yGrid, sequential.yGrid));
        CHECK(sameGrid(merged.zGrid, sequential.zGrid));
    }

    // ---- 等价性:合并 vs 逐段(连续路径:深度差在容差内) ----
    {
        TriDexelModel merged = makeSolidCube(0.0, 20.0, 1.0);
        TriDexelModel sequential = makeSolidCube(0.0, 20.0, 1.0);

        MotionSegmentProcessor p1(tol, opts);
        SweepBatch batch;
        const SweepBatchResult br =
            batch.process(p1, merged, profile, tool, {s0, s1}, 1u, nullptr);
        CHECK(br.merged);

        MotionSegmentProcessor p2(tol, opts);
        CHECK(p2.process(sequential, profile, tool, s0.start, s0.end, 1u).status ==
              MotionSegmentStatus::Applied);
        CHECK(p2.process(sequential, profile, tool, s1.start, s1.end, 2u).status ==
              MotionSegmentStatus::Applied);

        const double diff = std::max({gridMaxDiff(merged.xGrid, sequential.xGrid),
                                      gridMaxDiff(merged.yGrid, sequential.yGrid),
                                      gridMaxDiff(merged.zGrid, sequential.zGrid)});
        CHECK(diff <= 0.02); // 连续路径下逐段各有球冠,按深度差比较
    }

    // ---- 空段列表 ----
    {
        TriDexelModel model = makeSolidCube(0.0, 20.0, 1.0);
        MotionSegmentProcessor proc(tol, opts);
        SweepBatch batch;
        const SweepBatchResult r =
            batch.process(proc, model, profile, tool, {}, 1u, nullptr);
        CHECK(!r.merged);
        CHECK(model.version == 0u);
    }

    return camx::test::reportAndExit();
}
