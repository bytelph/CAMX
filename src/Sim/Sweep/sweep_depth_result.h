#pragma once

// 单方向扫掠深度采样结果(技术方案 §6.6)。
// Phase 2 采用单区间近似:每条被覆盖的射线只记录 [bottom, top] 一个材料区间
// (对凸刀具 + 单调路径成立;非凸多区间由后续阶段扩展,见方案 §6.5 的警示)。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"

#include <cstdint>
#include <vector>

namespace camx::sim {

struct SweepDepthResult {
    DexelAxis axis = DexelAxis::Z;
    int u0 = 0, v0 = 0;       // ROI 起始索引
    int width = 0, height = 0; // ROI 尺寸

    // 深度缓存,行主序,size = width*height;索引 (px,py) 对应射线 (u0+px, v0+py)。
    // 无覆盖的射线存哨兵 kNoDepth(区分「无覆盖」与「深度恰为 0」,见方案 §6.6)。
    std::vector<float> bottom;
    std::vector<float> top;
    bool singleInterval = true; // Phase 2 恒为单区间

    static constexpr float kNoDepth = 1e30f;

    bool hasCoverage(int px, int py) const {
        const std::size_t i = static_cast<std::size_t>(py) * width + px;
        return bottom[i] < kNoDepth * 0.5f && top[i] < kNoDepth * 0.5f;
    }

    // 转成与 modelGrid 同采样的扫掠 DexelGrid(供 TriDexelBoolean::subtract 减材)。
    DexelGrid toSweepGrid(const DexelGrid& modelGrid, const GeometryTolerance& tol) const {
        DexelGrid g;
        g.configure(modelGrid.uCount, modelGrid.vCount, modelGrid.uMin, modelGrid.vMin,
                    modelGrid.du, modelGrid.dv);
        for (int py = 0; py < height; ++py) {
            for (int px = 0; px < width; ++px) {
                const std::size_t idx = static_cast<std::size_t>(py) * width + px;
                const double b = static_cast<double>(bottom[idx]);
                const double t = static_cast<double>(top[idx]);
                if (b >= kNoDepth * 0.5 || t >= kNoDepth * 0.5) continue;
                if (t - b <= tol.minIntervalLength) continue;
                g.ray(u0 + px, v0 + py).push_back({b, t});
            }
        }
        return g;
    }
};

} // namespace camx::sim
