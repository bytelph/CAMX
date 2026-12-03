#pragma once

// 扫掠深度结果校验(设计 §8):布尔事务(TriDexelBoolean::subtract)前的纯函数校验。
//
// 校验 SweepDepthResult 的版本一致性、ROI 与采样参数对齐、区间不变量(有限、
// begin < end、升序、不重叠、最小长度、端点落在深度范围内),以及单区间分类
// 假设与 fallback 标记是否自洽。错误写入 errors;多区间但未标记 fallback 作为
// warning(不阻止使用)。ok = errors.empty()。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Sweep/sweep_depth_result.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace camx::sim {

struct SweepValidationReport {
    bool ok = true;
    std::vector<std::string> errors;
    std::vector<std::string> warnings;
    std::size_t coveredRays = 0;
    std::size_t maxIntervalsPerRay = 0;
};

// 校验 result 是否可安全提交到 currentTriDexelVersion 的 modelGrid 上:
//   - result.axis / ROI(u0,v0,width,height)对齐 modelGrid,rays.size() == width*height;
//   - 采样参数 uMin/vMin/du/dv 与 modelGrid 在容差内一致;
//   - 每条射线的区间满足 DexelIntervals 全部不变量,端点位于深度范围内;
//   - singleIntervalVerified 为真时任一射线不得有 >1 个区间(error);
//   - 任一射线 >1 个区间但未标记 fallbackUsed 时给出 warning。
SweepValidationReport validateSweepDepthResult(const SweepDepthResult& result,
                                               const DexelGrid& modelGrid,
                                               std::uint64_t currentTriDexelVersion,
                                               const GeometryTolerance& tol);

} // namespace camx::sim
