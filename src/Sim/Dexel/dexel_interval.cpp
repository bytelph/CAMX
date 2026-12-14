#include "Sim/Dexel/dexel_interval.h"

#include <algorithm>
#include <cmath>

namespace camx::sim {

bool isValidInterval(const DexelInterval& iv) {
    return std::isfinite(iv.begin) && std::isfinite(iv.end) && iv.begin < iv.end;
}

void sortAndMerge(DexelIntervals& intervals, double mergeEps) {
    std::sort(intervals.begin(), intervals.end(),
              [](const DexelInterval& a, const DexelInterval& b) {
                  return a.begin < b.begin;
              });

    DexelIntervals out;
    out.reserve(intervals.size());
    for (const DexelInterval& iv : intervals) {
        if (!isValidInterval(iv)) {
            continue; // 丢弃非法区间(合法输入不应出现)
        }
        if (!out.empty() && iv.begin <= out.back().end + mergeEps) {
            // 与上一区间相邻 / 重叠:归并
            out.back().end = std::max(out.back().end, iv.end);
        } else {
            out.push_back(iv);
        }
    }
    intervals.swap(out);
}

bool validateIntervals(const DexelIntervals& intervals, const GeometryTolerance& tol) {
    const double eps = tol.intervalMergeEpsilon;
    double prevEnd = 0.0;
    bool hasPrev = false;
    for (const DexelInterval& iv : intervals) {
        if (!isValidInterval(iv)) {
            return false;
        }
        if (hasPrev && iv.begin < prevEnd - eps) {
            // 与上一区间重叠或顺序颠倒
            return false;
        }
        prevEnd = iv.end;
        hasPrev = true;
    }
    return true;
}

DexelIntervals subtractIntervals(const DexelIntervals& workpiece,
                                 const DexelIntervals& sweep,
                                 const GeometryTolerance& tol) {
    const double eps = tol.intervalMergeEpsilon;
    const double minLen = tol.minIntervalLength;

    DexelIntervals result;
    result.reserve(workpiece.size() + sweep.size());

    const std::size_t m = sweep.size();
    std::size_t j = 0; // 已完全越过当前工件区间起点的扫掠区间索引(单调推进)

    for (const DexelInterval& w : workpiece) {
        const double a = w.begin;
        const double b = w.end;
        double cursor = a;

        // 跳过在 cursor(当前工件区间起点)之前或恰好结束的扫掠区间。
        while (j < m && sweep[j].end <= cursor + eps) {
            ++j;
        }

        std::size_t k = j;
        while (k < m && sweep[k].begin < b - eps) {
            const DexelInterval& cut = sweep[k];

            if (cut.begin > cursor + eps) {
                const double leftEnd = std::min(cut.begin, b);
                if (leftEnd - cursor > minLen) {
                    result.push_back({cursor, leftEnd});
                }
            }

            cursor = std::max(cursor, cut.end);
            if (cursor >= b - eps) {
                break;
            }
            ++k;
        }

        if (cursor < b - eps) {
            result.push_back({cursor, b});
        }
    }

    sortAndMerge(result, eps);
    return result;
}

DexelIntervals unionIntervals(const DexelIntervals& a, const DexelIntervals& b,
                              const GeometryTolerance& tol) {
    DexelIntervals out;
    out.reserve(a.size() + b.size());
    for (const DexelInterval& iv : a) out.push_back(iv);
    for (const DexelInterval& iv : b) out.push_back(iv);
    sortAndMerge(out, tol.intervalMergeEpsilon);
    return out;
}

bool intervalsEqual(const DexelIntervals& a, const DexelIntervals& b, double eps) {
    if (a.size() != b.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (std::fabs(a[i].begin - b[i].begin) > eps ||
            std::fabs(a[i].end - b[i].end) > eps) {
            return false;
        }
    }
    return true;
}

} // namespace camx::sim
