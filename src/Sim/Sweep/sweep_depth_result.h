#pragma once

// 单方向扫掠深度采样结果(技术方案 §6.6 / 设计 §4)。
//
// 每条被覆盖的射线记录零个或多个材料区间(行主序,size = width*height);空区间集合表示
// 该射线无扫掠覆盖。不再有恒为单区间的常量,也不再用 [bottom, top] 填满中间空隙
// (规则 #7)。GPU 内部仍使用 float 哨兵纹理,kNoDepth 只作为该内部哨兵保留。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Dexel/dexel_interval.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace camx::sim {

struct SweepDepthResult {
    DexelAxis axis = DexelAxis::Z;
    int u0 = 0, v0 = 0;        // ROI 起始索引
    int width = 0, height = 0; // ROI 尺寸

    // 与 modelGrid 一致的采样参数(校验用)。
    double uMin = 0.0, vMin = 0.0, du = 0.0, dv = 0.0;
    double depthMin = 0.0, depthMax = 0.0; // ROI 深度范围(校验用)

    // 行主序,size = width*height;空 vector 表示该射线无扫掠覆盖。
    std::vector<DexelIntervals> rays;

    // 元数据(设计 §6.8)。
    std::uint64_t motionSegmentId = 0;
    std::uint64_t triDexelBaseVersion = 0;

    // 分类与 fallback 显式标记(规则 #7)。
    bool singleIntervalVerified = false; // 输入已由分类器证明单区间
    bool fallbackUsed = false;           // 走了 CPU 精确多区间
    std::string fallbackReason;          // 例如 "non-convex profile"
    std::vector<std::string> warnings;   // 不闭合网格、未配对的进入/离开等

    // 仅用于 GPU 内部 float 纹理哨兵;结果层用空区间表示无覆盖。
    static constexpr double kNoDepth = 1e30;

    bool hasCoverage(int px, int py) const {
        if (px < 0 || py < 0 || px >= width || py >= height) {
            return false;
        }
        const std::size_t idx = static_cast<std::size_t>(py) * static_cast<std::size_t>(width) +
                                static_cast<std::size_t>(px);
        return idx < rays.size() && !rays[idx].empty();
    }

    const DexelIntervals& intervalsAt(int px, int py) const {
        static const DexelIntervals kEmpty{};
        if (px < 0 || py < 0 || px >= width || py >= height) {
            return kEmpty;
        }
        const std::size_t idx = static_cast<std::size_t>(py) * static_cast<std::size_t>(width) +
                                static_cast<std::size_t>(px);
        if (idx >= rays.size()) {
            return kEmpty;
        }
        return rays[idx];
    }

    // 该射线所有区间 begin 的最小值;无覆盖返回 kNoDepth。
    double bottomAt(int px, int py) const {
        if (!hasCoverage(px, py)) {
            return kNoDepth;
        }
        double b = kNoDepth;
        for (const DexelInterval& iv : intervalsAt(px, py)) {
            b = (iv.begin < b) ? iv.begin : b;
        }
        return b;
    }

    // 该射线所有区间 end 的最大值;无覆盖返回 kNoDepth。
    double topAt(int px, int py) const {
        if (!hasCoverage(px, py)) {
            return kNoDepth;
        }
        double t = -kNoDepth;
        for (const DexelInterval& iv : intervalsAt(px, py)) {
            t = (iv.end > t) ? iv.end : t;
        }
        return t;
    }

    // 转成与 modelGrid 同采样的扫掠 DexelGrid(供 TriDexelBoolean::subtract 减材)。
    // 每条射线先 sortAndMerge,再整体复制全部区间(不再只取 [bottom, top])。
    DexelGrid toSweepGrid(const DexelGrid& modelGrid, const GeometryTolerance& tol) const {
        DexelGrid g;
        g.configure(modelGrid.uCount, modelGrid.vCount, modelGrid.uMin, modelGrid.vMin,
                    modelGrid.du, modelGrid.dv);
        if (u0 < 0 || v0 < 0 || u0 >= modelGrid.uCount || v0 >= modelGrid.vCount) {
            return g;
        }
        const int w = std::min(width, modelGrid.uCount - u0);
        const int h = std::min(height, modelGrid.vCount - v0);
        for (int py = 0; py < h; ++py) {
            for (int px = 0; px < w; ++px) {
                const std::size_t idx =
                    static_cast<std::size_t>(py) * static_cast<std::size_t>(width) +
                    static_cast<std::size_t>(px);
                if (idx >= rays.size() || rays[idx].empty()) {
                    continue;
                }
                DexelIntervals iv = rays[idx];
                sortAndMerge(iv, tol.intervalMergeEpsilon);
                DexelIntervals& dst = g.mutableRay(u0 + px, v0 + py);
                dst.insert(dst.end(), iv.begin(), iv.end());
            }
        }
        return g;
    }
};

} // namespace camx::sim
