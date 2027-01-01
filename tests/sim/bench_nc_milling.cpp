// 手动性能基准：用真实 NC/STL 跑全量（或前 N 块）材料去除，打印耗时与段统计。
// 用法: bench_nc_milling <nc> <blank.stl> [dexelStep=1.0] [maxBlocks=200]
//        [chunkSize=20] [previewPercentStep=1000] [maxNcLines=0]

#include "Sim/Common/process_cpu_meter.h"
#include "Sim/Demo/nc_milling_demo.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>

using namespace camx::sim;

int main(int argc, char** argv) {
    if (argc < 3) {
        std::printf("usage: %s <nc> <blank.stl> [dexelStep=1.0] [maxBlocks=200] "
                    "[chunkSize=20] [previewPercentStep=1000] [maxNcLines=0] [finalOnly=0] [batch=0] [collision=0]\n",
                    argv[0]);
        return 2;
    }

    NcMillingJob job;
    job.ncPath = argv[1];
    job.blankStlPath = argv[2];
    job.dexelStep = argc > 3 ? std::atof(argv[3]) : 1.0;
    job.maxBlocks = argc > 4 ? static_cast<std::size_t>(std::atol(argv[4])) : 200;
    job.chunkSize = argc > 5 ? std::atof(argv[5]) : 20.0;
    job.previewPercentStep = argc > 6 ? std::atof(argv[6]) : 1000.0;
    job.maxNcLines = argc > 7 ? static_cast<std::size_t>(std::atol(argv[7])) : 0;
    job.finalOnlyBatch = argc > 8 ? std::atoi(argv[8]) != 0 : false;
    job.batchPerPreview = argc > 9 ? std::atoi(argv[9]) != 0 : false;
    // 0: no queries, 1: collision queries. Both exclude rapid removal for comparison.
    if (argc > 10) {
        job.includeRapids = false;
        job.collision.enabled = std::atoi(argv[10]) != 0;
    }
    job.retainStock = false;
    job.retainFinalMesh = false;

    NcMillingCallbacks cb;
    cb.onStatus = [](const std::string& s) { std::printf("[status] %s\n", s.c_str()); };
    cb.onProgress = [](const NcMillingProgress& p) {
        if (p.percent % 10 == 0 || p.block == p.totalBlocks)
            std::printf("[%3d%%] %zu/%zu\n", p.percent, p.block, p.totalBlocks);
    };
    cb.onPreview = [](const NcMillingProgress& p,
                      const std::shared_ptr<const TriMesh>& mesh) {
        std::printf("[preview %3d%%] %zu tris\n", p.percent, mesh->triangles.size());
        return true;
    };

    camx::sim::ProcessCpuMeter cpu;
    cpu.start();
    auto start = std::chrono::steady_clock::now();
    const NcMillingSummary r = runNcMillingJob(job, cb);
    const auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now()-start);
    std::printf("wall_ms=%.3f collision_segments=%zu box_rejects=%zu rays=%zu events=%zu\n",
                elapsed.count()*1000, r.collisions.segments, r.collisions.rejectedBoxes,
                r.collisions.testedRays, r.collisions.events.size());
    std::printf("PERF_NC_CPU_UTIL=%.3f PERF_NC_SIM_MS=%.1f PERF_NC_REBUILD_MS=%.1f\n",
                cpu.utilization(), r.simulationSeconds * 1000.0,
                r.rebuildSeconds * 1000.0);
    std::printf("\nok=%d cancelled=%d msg=%s\n", r.ok ? 1 : 0, r.cancelled ? 1 : 0,
                r.message.c_str());
    std::printf("blocks: %zu/%zu  applied=%zu rejected=%zu skippedRapids=%zu "
                "arcChords=%zu\n",
                r.processedBlocks, r.totalBlocks, r.appliedMoves, r.rejectedMoves,
                r.skippedRapids, r.arcChords);
    std::printf("chunks: initial=%zu final=%zu  gpu=%d\n", r.initialChunks,
                r.finalChunks, r.gpuAvailable ? 1 : 0);
    std::printf("seconds: stock=%.2f sim=%.2f rebuild=%.2f\n", r.stockBuildSeconds,
                r.simulationSeconds, r.rebuildSeconds);
    std::printf("calls=%zu poses=%zu gpuAxes=%zu fallbackAxes=%zu\n", r.processCalls,
                r.poseSamples, r.gpuAxisCalls, r.fallbackAxisCalls);
    std::printf("phase sec: interp=%.2f sample=[%.2f %.2f %.2f] validate=%.2f "
                "boolean=%.2f chunkMark=%.2f\n",
                r.interpSeconds, r.samplingSeconds[0], r.samplingSeconds[1],
                r.samplingSeconds[2], r.validateSeconds, r.booleanSeconds,
                r.chunkMarkSeconds);
    return r.ok ? 0 : 1;
}
