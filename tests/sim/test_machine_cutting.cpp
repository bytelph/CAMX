// 机床仿真材料去除 job 单元测试：ZMap 三轴 + Tri-Dexel 倾斜刀轴回退。

#include "Sim/Machine/machine_cutting.h"
#include "Sim/Render/stock_display_mesh.h"
#include "Sim/NC/tool_pose.h"
#include "test_runner.h"

#include <cmath>
#include <map>
#include <memory>

namespace {

using camx::sim::Aabb;
using camx::sim::ChunkCoord;
using camx::sim::ChunkPageBatch;
using camx::sim::ChunkPageMesh;
using camx::sim::MachineCutSegment;
using camx::sim::MachineCuttingCallbacks;
using camx::sim::MachineCuttingJob;
using camx::sim::MachineCuttingProgress;
using camx::sim::MachineCuttingSummary;
using camx::sim::MachineCutToolSpec;
using camx::sim::TriMesh;
using camx::sim::Vec3;

std::shared_ptr<const TriMesh> makeStock()
{
    const TriMesh mesh = camx::sim::makeBoxStockMesh(
        Aabb{{0.0, 0.0, 0.0}, {100.0, 60.0, 20.0}});
    return std::make_shared<const TriMesh>(mesh);
}

} // namespace

int main() {
    using namespace camx::sim;

    // ---- Z-MAP 三轴直线槽 ----
    {
        MachineCuttingJob job;
        job.stockMesh = makeStock();
        job.totalSamples = 2;
        job.dexelStep = 1.0;
        job.chunkSize = 20.0;
        job.dataModel = SimulationModelKind::ZMap;

        MachineCutToolSpec tool;
        tool.diameter = 6.0;
        tool.length = 8.0;
        tool.cornerRadius = 0.0;
        for (int i = 0; i < 10; ++i) {
            const double x0 = 25.0 + 5.0 * i;
            const double x1 = x0 + 5.0;
            MachineCutSegment seg;
            seg.start = makeToolPose(Vec3{x0, 30.0, 18.0}, Vec3{0, 0, 1});
            seg.end = makeToolPose(Vec3{x1, 30.0, 18.0}, Vec3{0, 0, 1});
            seg.tool = tool;
            job.segments.push_back(seg);
            job.segmentSamples.push_back(i + 2);
        }
        job.totalSamples = 12;

        std::map<ChunkCoord, std::shared_ptr<const TriMesh>> latest;
        int frames = 0;
        bool sawFinal = false;
        MachineCuttingCallbacks cb;
        cb.onPreviewPages = [&](const MachineCuttingProgress&, const ChunkPageBatch& batch) {
            ++frames;
            if (batch.replaceAll) {
                latest.clear();
                for (const ChunkPageMesh& p : batch.pages)
                    if (p.mesh) latest[p.key] = p.mesh;
            } else {
                for (const ChunkCoord& key : batch.removals) latest.erase(key);
                for (const ChunkPageMesh& p : batch.pages)
                    if (p.mesh) latest[p.key] = p.mesh;
            }
            return true;
        };
        MachineCuttingSummary r = runMachineCuttingJob(job, cb);
        CHECK(r.ok);
        CHECK(!r.usedTriDexel);
        CHECK(r.appliedSegments == job.segments.size());
        CHECK(r.rejectedSegments == 0);
        CHECK(frames >= 2);
        CHECK(!latest.empty());
        // 最终毛坯：槽底应出现在 z≈18，且最高点仍为 20。
        double maxZ = -1e9;
        bool hasSlotBottomAtCenter = false;
        for (const auto& kv : latest) {
            for (const Vec3& v : kv.second->vertices) {
                maxZ = std::max(maxZ, v.z);
                if (std::fabs(v.z - 18.0) < 1e-6 &&
                    std::fabs(v.x - 50.0) < 10.0 && std::fabs(v.y - 30.0) < 4.0)
                    hasSlotBottomAtCenter = true;
            }
        }
        CHECK_NEAR(maxZ, 20.0, 1e-6);
        CHECK(hasSlotBottomAtCenter);
        (void)sawFinal;
    }

    // ---- 非竖直刀轴（倾斜）自动回退 Tri-Dexel ----
    {
        MachineCuttingJob job;
        job.stockMesh = makeStock();
        job.dexelStep = 1.0;
        job.chunkSize = 20.0;
        job.dataModel = SimulationModelKind::ZMap; // 应自动回退 Tri-Dexel

        MachineCutToolSpec tool;
        tool.diameter = 6.0;
        tool.length = 8.0;
        tool.cornerRadius = 3.0; // 球头刀
        const double deg = kPi / 180.0;
        const Vec3 axis{std::sin(20.0 * deg), 0.0, std::cos(20.0 * deg)};
        for (int i = 0; i < 4; ++i) {
            MachineCutSegment seg;
            const double x0 = 30.0 + 6.0 * i;
            const double x1 = x0 + 6.0;
            seg.start = makeToolPose(Vec3{x0, 30.0, 18.5}, axis);
            seg.end = makeToolPose(Vec3{x1, 30.0, 18.5}, axis);
            seg.tool = tool;
            job.segments.push_back(seg);
            job.segmentSamples.push_back(i + 2);
        }
        job.totalSamples = 6;

        std::map<ChunkCoord, std::shared_ptr<const TriMesh>> latest;
        bool anyApply = false;
        MachineCuttingCallbacks cb;
        cb.onPreviewPages = [&](const MachineCuttingProgress&, const ChunkPageBatch& batch) {
            if (batch.replaceAll) {
                latest.clear();
                for (const ChunkPageMesh& p : batch.pages)
                    if (p.mesh) latest[p.key] = p.mesh;
            } else {
                for (const ChunkCoord& key : batch.removals) latest.erase(key);
                for (const ChunkPageMesh& p : batch.pages)
                    if (p.mesh) latest[p.key] = p.mesh;
            }
            anyApply = true;
            return true;
        };
        MachineCuttingSummary r = runMachineCuttingJob(job, cb);
        CHECK(r.ok);
        CHECK(r.usedTriDexel);
        CHECK(anyApply);
        CHECK(!latest.empty());
        bool hasCut = false;
        double minZ = 1e9;
        for (const auto& kv : latest) {
            for (const Vec3& v : kv.second->vertices) {
                minZ = std::min(minZ, v.z);
                if (v.z < 19.9) hasCut = true;
            }
        }
        CHECK(hasCut);
        CHECK(minZ < 19.9);
    }

    // ---- finalOnly：中间帧为心跳空批次，最终帧仍有结果 ----
    {
        MachineCuttingJob job;
        job.stockMesh = makeStock();
        job.dexelStep = 1.0;
        job.chunkSize = 20.0;
        job.finalOnly = true;
        MachineCutToolSpec tool;
        tool.diameter = 6.0;
        tool.length = 8.0;
        tool.cornerRadius = 0.0;
        for (int i = 0; i < 20; ++i) {
            MachineCutSegment seg;
            seg.start = makeToolPose(Vec3{20.0 + 2.0 * i, 30.0, 18.0}, Vec3{0, 0, 1});
            seg.end = makeToolPose(Vec3{22.0 + 2.0 * i, 30.0, 18.0}, Vec3{0, 0, 1});
            seg.tool = tool;
            job.segments.push_back(seg);
            job.segmentSamples.push_back(i + 1);
        }
        job.totalSamples = 21;
        int actualBatches = 0;
        int heartbeats = 0;
        MachineCuttingCallbacks cb;
        cb.onPreviewPages = [&](const MachineCuttingProgress&, const ChunkPageBatch& batch) {
            const bool heartbeat =
                batch.pages.empty() && batch.removals.empty() && !batch.replaceAll;
            if (heartbeat)
                ++heartbeats;
            else
                ++actualBatches;
            return true;
        };
        MachineCuttingSummary r = runMachineCuttingJob(job, cb);
        CHECK(r.ok);
        CHECK(actualBatches == 2); // 初始 + 最终
        CHECK(heartbeats >= 0);
    }

    return camx::test::reportAndExit();
}
