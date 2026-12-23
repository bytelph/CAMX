#pragma once

// 运动段处理结果类型(设计 §9)。
// MotionSegmentProcessor 把「插值 → 扫掠 AABB → 三向采样 → 校验 → 事务布尔 → 变化区域
// → Dirty Chunk」串成一次调用,并用这些类型报告状态、版本、变化区域与分阶段耗时。

#include "Sim/Common/sim_types.h"
#include "Sim/Dexel/changed_dexel_ray.h"
#include "Sim/NC/tool_pose_interpolator.h"
#include "Sim/Sweep/sweep_result_validation.h"
#include "Sim/Sweep/swept_volume_builder.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace camx::sim {

enum class MotionSegmentStatus {
    NoInteraction, // 扫掠 AABB 与工件 AABB 无交集,模型未改
    Applied,       // 事务成功(即使 changedRays 为空)
    Rejected,      // 三方向中任一结果校验失败,模型未改
    Error          // 内部错误(布尔失败 / 异常),模型未改
};

// CPU 多区间路径的扫掠几何来源:
//   Continuous = 论文 2.2/2.3 的连续扫掠网格;构建失败时回退 Discrete;
//   Discrete   = 逐位姿刀具网格并集(旧路径)。
enum class SweepGeometry { Continuous, Discrete };

struct MotionSegmentOptions {
    InterpolationConfig interpolation;
    double sweptAabbMargin = 0.0;
    bool useGpu = true;
    bool preferAnalyticCorrection = true;
    double roiMargin = 1e-3;
    SweepGeometry sweepGeometry = SweepGeometry::Continuous;
    SweptVolumeConfig sweptVolume;

    // 性能选项:三方向结果校验通过后，只对 ROI 内射线就地执行布尔差，
    // 不复制整个 Tri-Dexel 模型、不构造全尺寸 sweep 网格、不扫描全网格。
    // 适用大毛坯 + 大量运动段；语义与默认事务路径一致（校验失败仍不修改模型）。
    bool roiFastPath = false;
};

struct MotionSegmentStats {
    std::size_t poseCount = 0;
    double interpolateMs = 0.0, aabbMs = 0.0;
    double samplingMs[3] = {0.0, 0.0, 0.0}; // X/Y/Z
    double validateMs = 0.0, booleanMs = 0.0, chunkMarkMs = 0.0;
    std::size_t changedRayCount = 0;
    std::size_t dirtyChunkCount = 0;
    bool gpuPath[3] = {false, false, false};
    bool fallback[3] = {false, false, false};
    bool continuous[3] = {false, false, false}; // 连续扫掠网格路径
};

struct MotionSegmentResult {
    MotionSegmentStatus status = MotionSegmentStatus::Error;
    std::string message;
    std::uint64_t beforeVersion = 0, afterVersion = 0;
    std::vector<ChangedDexelRay> changedRays;
    Aabb changedRegion;
    SweepValidationReport validation[3];
    MotionSegmentStats stats;
};

} // namespace camx::sim
