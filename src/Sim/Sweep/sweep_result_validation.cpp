#include "Sim/Sweep/sweep_result_validation.h"

#include "Sim/Dexel/dexel_interval.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace camx::sim {

namespace {

void addError(SweepValidationReport& rep, std::string msg) {
    rep.errors.push_back(std::move(msg));
}

std::string rayTag(std::size_t rayIndex, std::size_t intervalIndex) {
    return "ray " + std::to_string(rayIndex) + " interval " + std::to_string(intervalIndex);
}

// du/dv 用相对/绝对混合容差:大间距按相对误差,小间距(以及 modelGrid 间距退化到
// <= eps 时)以 eps 作为绝对下限,避免相对容差被压得过小。
bool spacingMatches(double got, double want, double eps) {
    const double allowed = std::max(eps, eps * std::fabs(want));
    return std::fabs(got - want) <= allowed;
}

} // namespace

SweepValidationReport validateSweepDepthResult(const SweepDepthResult& result,
                                               const DexelGrid& modelGrid,
                                               std::uint64_t currentTriDexelVersion,
                                               const GeometryTolerance& tol) {
    SweepValidationReport rep;
    const double eps = tol.intervalMergeEpsilon;

    // ---- 版本一致性:过期结果不得提交(§13.1) ----
    if (result.triDexelBaseVersion != currentTriDexelVersion) {
        addError(rep, "stale result: triDexelBaseVersion " +
                          std::to_string(result.triDexelBaseVersion) + " != current " +
                          std::to_string(currentTriDexelVersion));
    }

    // ---- ROI 与采样参数 ----
    if (result.width < 0 || result.height < 0) {
        addError(rep, "invalid ROI: negative width/height");
    }
    if (result.u0 < 0 || result.v0 < 0) {
        addError(rep, "invalid ROI: negative u0/v0");
    }
    const long long uEnd = static_cast<long long>(result.u0) + result.width;
    const long long vEnd = static_cast<long long>(result.v0) + result.height;
    if (result.u0 < 0 || uEnd > modelGrid.uCount) {
        addError(rep, "ROI u range exceeds modelGrid.uCount");
    }
    if (result.v0 < 0 || vEnd > modelGrid.vCount) {
        addError(rep, "ROI v range exceeds modelGrid.vCount");
    }
    if (result.width >= 0 && result.height >= 0) {
        const std::size_t expectedRays = static_cast<std::size_t>(result.width) *
                                         static_cast<std::size_t>(result.height);
        if (result.rays.size() != expectedRays) {
            addError(rep, "rays.size() " + std::to_string(result.rays.size()) +
                              " != width*height " + std::to_string(expectedRays));
        }
    }

    if (!std::isfinite(result.uMin) || !std::isfinite(result.vMin) ||
        !std::isfinite(result.du) || !std::isfinite(result.dv) || !std::isfinite(eps)) {
        addError(rep, "non-finite sampling parameters");
    }
    if (!std::isfinite(modelGrid.uMin) || !std::isfinite(modelGrid.vMin)) {
        addError(rep, "modelGrid uMin/vMin is non-finite");
    }
    if (std::fabs(result.uMin - modelGrid.uMin) > eps) {
        addError(rep, "uMin mismatch with modelGrid");
    }
    if (std::fabs(result.vMin - modelGrid.vMin) > eps) {
        addError(rep, "vMin mismatch with modelGrid");
    }
    if (!spacingMatches(result.du, modelGrid.du, eps)) {
        addError(rep, "du mismatch with modelGrid");
    }
    if (!spacingMatches(result.dv, modelGrid.dv, eps)) {
        addError(rep, "dv mismatch with modelGrid");
    }

    // ---- 深度范围:非有限或倒置会让端点范围检查永久通过,必须显式拒绝 ----
    if (!std::isfinite(result.depthMin) || !std::isfinite(result.depthMax)) {
        addError(rep, "non-finite depthMin/depthMax");
    }
    if (result.depthMin > result.depthMax) {
        addError(rep, "depthMin > depthMax");
    }

    // ---- 逐射线区间不变量 ----
    const double lo = result.depthMin - tol.intersectionEpsilon;
    const double hi = result.depthMax + tol.intersectionEpsilon;
    bool anyMultiInterval = false;

    for (std::size_t ri = 0; ri < result.rays.size(); ++ri) {
        const DexelIntervals& intervals = result.rays[ri];
        if (!intervals.empty()) {
            ++rep.coveredRays;
        }
        rep.maxIntervalsPerRay = std::max(rep.maxIntervalsPerRay, intervals.size());
        if (intervals.size() > 1) {
            anyMultiInterval = true;
        }

        for (std::size_t ii = 0; ii < intervals.size(); ++ii) {
            const DexelInterval& iv = intervals[ii];
            if (!std::isfinite(iv.begin) || !std::isfinite(iv.end)) {
                addError(rep, rayTag(ri, ii) + ": non-finite endpoint");
                continue;
            }
            if (!(iv.begin < iv.end)) {
                addError(rep, rayTag(ri, ii) + ": begin >= end");
                continue;
            }
            if (iv.end - iv.begin < tol.minIntervalLength) {
                addError(rep, rayTag(ri, ii) + ": shorter than minIntervalLength");
            }
            if (iv.begin < lo || iv.end > hi) {
                addError(rep, rayTag(ri, ii) +
                                  ": endpoint outside [depthMin, depthMax]");
            }
        }

        // 升序、不重叠(mergeEpsilon 容差)、无非法区间。
        if (!validateIntervals(intervals, tol)) {
            addError(rep, rayTag(ri, 0) + ": intervals not sorted or overlapping");
        }
    }

    // ---- 分类假设与 fallback 标记 ----
    if (result.singleIntervalVerified && anyMultiInterval) {
        addError(rep, "singleIntervalVerified set but a ray has multiple intervals");
    }
    if (anyMultiInterval && !result.fallbackUsed) {
        rep.warnings.push_back(
            "multiple intervals present but fallbackUsed is false");
    }

    rep.ok = rep.errors.empty();
    return rep;
}

} // namespace camx::sim
