#pragma once

// 最终重建网格「块内简化」公共接口（Qt-free / 公开头不暴露 CGAL 类型）。
//
// 输入为最终真值模型的整模型三角表面（闭合流形）；内部按显示 Chunk 网格切分，
// 每个 Chunk 独立简化且块边界顶点/边保持不动，输出简化后的 ChunkMesh 集合（用于显示）
// 以及由同一批 ChunkMesh 直接拼接的 exportMesh（用于 STL 导出，不做全局简化）。
// 设计见 docs/superpowers/specs/2026-12-21-chunk-internal-simplify-design.md。

#include "Sim/Chunk/chunk.h"
#include "Sim/Chunk/chunk_coord.h"
#include "Sim/Common/sim_types.h"

#include <atomic>
#include <cstddef>
#include <map>
#include <string>

namespace camx::sim {

struct ChunkSimplifyParams {
    // 误差容限(mm)。<=0 自动：clamp(autoToleranceRatio * dexelStepMm, 0.001, 0.02)
    // 自动模式下，Tri-Dexel 显示网格的平缓竖壁轮廓可放宽至 min(0.01, 0.2 * 步长)。
    double toleranceMm = 0.0;
    double autoToleranceRatio = 0.02;
    // 有效采样步长（最终模型真实网格步长）。
    double dexelStepMm = 0.0;
    // 块内特征棱约束二面角（度）。
    double featureAngleDeg = 30.0;
    // 焊接容限(mm)。0 = 自动（与全局导出阶段 1 相同公式）。
    double weldEpsilonMm = 0.0;
    // 局部密集判定阈值(mm)：三角形最短边 < 该值判为密集；0 = 自动（0.25 * chunkSize）。
    // 用于 simplifyDisplayChunksLocal；simplifyChunksLocal 忽略该字段（整块简化）。
    double denseEdgeThresholdMm = 0.0;
    // 与显示 Chunk 网格一致的切分布局。
    Vec3 chunkOrigin{0.0, 0.0, 0.0};
    double chunkSize = 10.0;
    Aabb layoutBounds{};
    // ZMap: 按 XY 质心分块、key.z=0；TriDexel: XYZ 三维键。
    bool twoPointFiveAxis = false;
    // 并行线程数；0 = 自动（受硬件线程与上限约束）。
    std::size_t workerThreads = 0;
};

struct ChunkSimplifyReport {
    bool ok = false;
    bool cancelled = false;
    std::string error;
    std::string warning;
    std::size_t chunkCount = 0;
    std::size_t simplifiedChunks = 0;
    std::size_t fallbackChunks = 0;
    std::size_t retriedChunks = 0;
    std::size_t unchangedChunks = 0; // 没有密集三角形而原样保留的 Chunk 数
    std::size_t inputTriangles = 0;
    std::size_t outputTriangles = 0;
    double toleranceUsedMm = 0.0;
    double maxDeviationOutToInMm = 0.0;
    double maxDeviationInToOutMm = 0.0;
    double elapsedMs = 0.0;
};

struct ChunkSimplifyResult {
    // 简化后（或失败回退）的 Chunk 网格，key 与显示网格一致。
    std::map<ChunkCoord, ChunkMesh> chunks;
    // 同一批 chunks 直接合并的导出网格（无全局简化/重焊）。
    TriMesh exportMesh;
    ChunkSimplifyReport report;
};

// 同步、线程安全、无全局状态；fullTruthMesh 应为闭合流形表面。
// cancel 非空时在块间与每块 QEM 停止谓词中检查。
ChunkSimplifyResult simplifyChunksLocal(const TriMesh& fullTruthMesh,
                                        const ChunkSimplifyParams& params,
                                        const std::atomic<bool>* cancel = nullptr);

// 对最终显示 Chunk 网格做「局部密集区域」块内简化（不重建整模型、不改稀疏区域）：
//   - 逐三角形判定密集：最短边 < denseEdgeThreshold（默认 0.25*chunkSize）；
//   - 保护稀疏面、尖角和分块外边界；同一 XY 列内的平台与槽壁共用轮廓按公差同步减点；
//   - 没有密集三角形的 Chunk 原样返回（unchangedChunks++）；
//   - chunks 输出与输入 Chunk 键集合一致；exportMesh = 合并 chunks（显示/导出一致）。
ChunkSimplifyResult simplifyDisplayChunksLocal(
    const std::map<ChunkCoord, ChunkMesh>& displayChunks,
    const ChunkSimplifyParams& params,
    const std::atomic<bool>* cancel = nullptr);

} // namespace camx::sim
