// FinalOnlyBatch：逐段并集 / 多刀并集 / 整条快路径 / 内存回退 / 进度。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Common/task_pool.h"
#include "Sim/Demo/three_axis_demo.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Pipeline/batch_sweep_processor.h"
#include "Sim/Pipeline/motion_segment_processor.h"
#include "Sim/Sweep/sweep_gpu.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"
#include "test_runner.h"

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace {
using namespace camx::sim;

void expectGridsNear(const TriDexelModel& a, const TriDexelModel& b, double eps) {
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
                const std::size_t n = std::min(ia.size(), ib.size());
                for (std::size_t k = 0; k < n; ++k) {
                    CHECK(std::fabs(ia[k].begin - ib[k].begin) <= eps);
                    CHECK(std::fabs(ia[k].end - ib[k].end) <= eps);
                }
            }
        }
    }
}

std::vector<ToolPose> linePoses(double x0, double x1, double y, double z, int segments) {
    std::vector<ToolPose> poses;
    for (int i = 0; i <= segments; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(segments);
        poses.push_back(makeToolPose({x0 + (x1 - x0) * t, y, z}, {0, 0, 1}));
    }
    return poses;
}

void runSegmented(MotionSegmentProcessor& proc, TriDexelModel& model,
                  const ToolProfile& profile, const ToolMesh& tool,
                  const std::vector<ToolPose>& poses, std::uint64_t& segmentId) {
    for (std::size_t i = 0; i + 1 < poses.size(); ++i) {
        const MotionSegmentResult r =
            proc.process(model, profile, tool, poses[i], poses[i + 1], ++segmentId);
        CHECK(r.status == MotionSegmentStatus::Applied ||
              r.status == MotionSegmentStatus::NoInteraction);
    }
}

} // namespace

int main() {
    using namespace camx::sim;
    const GeometryTolerance tol;

    MotionSegmentOptions segOpts;
    segOpts.useGpu = false;
    segOpts.sweepGeometry = SweepGeometry::Discrete;
    segOpts.roiFastPath = false;
    segOpts.interpolation.maxLinearStep = 1.0; // 与真实动画一致，批量也必须展开

    BatchSweepOptions batchOpts;
    batchOpts.tryWholePath = false;
    batchOpts.useGpu = false;
    batchOpts.continuous = false;
    batchOpts.interpolation.maxLinearStep = 1.0;
    batchOpts.interpolation.maxAngularStep = 0.05;
    batchOpts.sampleBatchSegments = 4;

    const ToolProfile flat = makeFlatEndProfile(6.0, 20.0);
    const ToolMesh flatTool = revolveProfile(flat, 32, 8);
    const std::vector<ToolPose> flatPoses = linePoses(5.0, 25.0, 15.0, 9.0, 5);

    // ---- 1. 逐段并集等价 ----
    {
        const TriDexelModel initial = makeSolidStock(RectangularStockSpec{40, 30, 10}, 1.0);

        TriDexelModel ref = initial;
        MotionSegmentProcessor proc(tol, segOpts);
        std::uint64_t sid = 0;
        runSegmented(proc, ref, flat, flatTool, flatPoses, sid);

        TriDexelModel batched = initial;
        TaskPool pool(4);
        BatchOperation op;
        op.profile = flat;
        op.tool = flatTool;
        op.poses = flatPoses;

        BatchSweepProcessor batch(tol, batchOpts);
        const BatchSweepResult r = batch.apply(batched, {op}, pool);
        if (!r.ok) std::printf("batch1 failed: %s\n", r.message.c_str());
        CHECK(r.ok);
        CHECK(r.sampledSegments == 20); // 5×4 mm，maxLinearStep=1 → 20 子段
        CHECK(r.sampledPoses == 21);
        CHECK(r.changedRays > 0);
        expectGridsNear(ref, batched, 0.1);
    }

    // ---- 2. 多刀并集 ----
    {
        const TriDexelModel initial = makeSolidStock(RectangularStockSpec{40, 30, 10}, 1.0);
        const ToolProfile ball = makeBallEndProfile(6.0, 20.0);
        const ToolMesh ballTool = revolveProfile(ball, 32, 8);
        const std::vector<ToolPose> ballPoses = linePoses(5.0, 25.0, 8.0, 9.0, 4);

        TriDexelModel ref = initial;
        MotionSegmentProcessor proc(tol, segOpts);
        std::uint64_t sid = 0;
        runSegmented(proc, ref, flat, flatTool, flatPoses, sid);
        runSegmented(proc, ref, ball, ballTool, ballPoses, sid);

        TriDexelModel batched = initial;
        TaskPool pool(4);
        BatchOperation a;
        a.profile = flat;
        a.tool = flatTool;
        a.poses = flatPoses;
        BatchOperation b;
        b.profile = ball;
        b.tool = ballTool;
        b.poses = ballPoses;

        BatchSweepProcessor batch(tol, batchOpts);
        const BatchSweepResult r = batch.apply(batched, {a, b}, pool);
        CHECK(r.ok);
        expectGridsNear(ref, batched, 0.1);
    }

    // ---- 3. 整条快路径（可选）：与逐段并集在容差内一致 ----
    {
        const ToolProfile ball = makeBallEndProfile(6.0, 20.0);
        const ToolMesh ballTool = revolveProfile(ball, 32, 8);
        std::vector<ToolPose> curved;
        for (int i = 0; i <= 10; ++i) {
            const double t = static_cast<double>(i) / 10.0;
            curved.push_back(makeToolPose(
                {5.0 + 20.0 * t, 15.0 + 4.0 * std::sin(3.14159265358979323846 * t), 9.0},
                {0, 0, 1}));
        }

        const TriDexelModel initial = makeSolidStock(RectangularStockSpec{40, 30, 10}, 1.0);
        BatchOperation op;
        op.profile = ball;
        op.tool = ballTool;
        op.poses = curved;

        BatchSweepOptions segOpts2 = batchOpts;
        segOpts2.tryWholePath = false;
        BatchSweepOptions wholeOpts = batchOpts;
        wholeOpts.tryWholePath = true;
        wholeOpts.maxWholePathTriangleTests = 5000000000ull;

        TaskPool pool(4);
        TriDexelModel segModel = initial;
        const BatchSweepResult segRes = BatchSweepProcessor(tol, segOpts2).apply(
            segModel, {op}, pool);
        CHECK(segRes.ok);

        TriDexelModel wholeModel = initial;
        const BatchSweepResult wholeRes = BatchSweepProcessor(tol, wholeOpts).apply(
            wholeModel, {op}, pool);
        CHECK(wholeRes.ok);
        expectGridsNear(segModel, wholeModel, 0.1);
        if (!wholeRes.wholePathUsed) CHECK(wholeRes.fallbackSegments > 0);
    }

    // ---- 4. 掩码内存回退：模型不变 ----
    {
        TriDexelModel model = makeSolidStock(RectangularStockSpec{40, 30, 10}, 1.0);
        const TriDexelModel before = model;
        BatchSweepOptions tight = batchOpts;
        tight.maxMaskBytes = 1;
        TaskPool pool(4);
        BatchOperation op;
        op.profile = flat;
        op.tool = flatTool;
        op.poses = flatPoses;
        const BatchSweepResult r = BatchSweepProcessor(tol, tight).apply(model, {op}, pool);
        CHECK(!r.ok);
        CHECK(r.message.find("mask") != std::string::npos ||
              r.message.find("内存") != std::string::npos);
        expectGridsNear(before, model, 0.0);
    }

    // ---- 5. 进度回调 ----
    {
        TriDexelModel model = makeSolidStock(RectangularStockSpec{40, 30, 10}, 1.0);
        TaskPool pool(4);
        BatchOperation op;
        op.profile = flat;
        op.tool = flatTool;
        op.poses = flatPoses;
        int lastDone = -1;
        int total = 0;
        bool monotonic = true;
        BatchSweepOptions opts = batchOpts;
        opts.progress = [&](int done, int t) {
            if (done < lastDone) monotonic = false;
            lastDone = done;
            total = t;
            return true;
        };
        const BatchSweepResult r = BatchSweepProcessor(tol, opts).apply(model, {op}, pool);
        CHECK(r.ok);
        CHECK(monotonic);
        CHECK(total == 20); // 5 个 4 mm 控制段，maxLinearStep=1 → 每段 4 个子段
        CHECK(lastDone == total);
    }

    // ---- 6. GPU 分组：完全在毛坯外的 operation 必须跳过而不是失败 ----
    {
        SweepGpuSampler probe;
        if (!probe.available()) {
            std::printf("SKIP: GPU unavailable\n");
        } else {
            TriDexelModel model = makeSolidStock(RectangularStockSpec{40, 30, 10}, 1.0);
            const TriDexelModel before = model;
            BatchOperation outside;
            outside.profile = flat;
            outside.tool = flatTool;
            outside.poses = {makeToolPose({10, 15, 100}, {0, 0, 1}),
                             makeToolPose({20, 15, 100}, {0, 0, 1})};
            BatchSweepOptions gpuOpts = batchOpts;
            gpuOpts.useGpu = true;
            gpuOpts.gpuGroupSampling = true;
            gpuOpts.continuous = false;
            TaskPool pool(4);
            const BatchSweepResult r =
                BatchSweepProcessor(tol, gpuOpts).apply(model, {outside}, pool);
            CHECK(r.ok);
            CHECK(r.changedRays == 0);
            expectGridsNear(before, model, 0.0);
        }
    }

    return camx::test::reportAndExit();
}
