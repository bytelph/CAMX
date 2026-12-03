#pragma once

// Dexel 边界端点样本(技术方案 §9.2)。表面重建(Phase 4)从每个方向的 Dexel 网格提取
// 所有「进入(Begin)/离开(End)」端点,作为四棱柱顶/底面片候选顶点;端点记录其来源
// 射线 (u,v)、区间序号与端类型,供相邻射线区间匹配(§9.3)与后续调试。
//
// 世界坐标按 AxisProjection 反投影:取 (u,v) 网格坐标作两个平面分量,区间端深度作
// 深度轴分量。Qt-free / 无 OCCT / 无第三方依赖。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Sweep/dexel_projection.h"

#include <cstdint>
#include <vector>

namespace camx::sim {

struct BoundarySample {
    Vec3 position;         // 世界坐标端点
    DexelAxis sourceAxis;  // 来源采样方向
    IntervalSide side;     // Begin(进入) / End(离开)
    std::uint32_t rayU = 0;
    std::uint32_t rayV = 0;
    std::uint32_t intervalIndex = 0;
};

namespace detail {
inline Vec3 unprojectAxis(double u, double v, double depth, const AxisProjection& pr) {
    Vec3 p{0.0, 0.0, 0.0};
    p[pr.uAxis] = u;
    p[pr.vAxis] = v;
    p[pr.depthAxis] = depth;
    return p;
}
} // namespace detail

// 从单方向 Dexel 网格提取全部边界端点(技术方案 §9.2)。
// 每个材料区间贡献 2 个端点(Begin/End);端点世界坐标按该方向 AxisProjection 反投影。
inline std::vector<BoundarySample> extractBoundarySamples(const DexelGrid& grid, DexelAxis axis) {
    std::vector<BoundarySample> out;
    if (grid.empty()) return out;
    const AxisProjection pr = axisProjection(axis);
    for (int v = 0; v < grid.vCount; ++v) {
        for (int u = 0; u < grid.uCount; ++u) {
            const double su = grid.uMin + static_cast<double>(u) * grid.du;
            const double sv = grid.vMin + static_cast<double>(v) * grid.dv;
            const DexelIntervals& ivs = grid.ray(u, v);
            for (std::size_t k = 0; k < ivs.size(); ++k) {
                out.push_back({detail::unprojectAxis(su, sv, ivs[k].begin, pr), axis,
                               IntervalSide::Begin, static_cast<std::uint32_t>(u),
                               static_cast<std::uint32_t>(v), static_cast<std::uint32_t>(k)});
                out.push_back({detail::unprojectAxis(su, sv, ivs[k].end, pr), axis,
                               IntervalSide::End, static_cast<std::uint32_t>(u),
                               static_cast<std::uint32_t>(v), static_cast<std::uint32_t>(k)});
            }
        }
    }
    return out;
}

} // namespace camx::sim
