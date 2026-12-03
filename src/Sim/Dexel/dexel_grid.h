#pragma once

// 单方向 Dexel 网格与 Tri-Dexel 三方向模型(技术方案 §3.2)。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Dexel/dexel_interval.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace camx::sim {

// 单个采样方向的 Dexel 网格:二维规则网格,每条射线沿该方向记录零或多个材料区间。
//   u / v:二维网格索引;du / dv:采样间距;uMin / vMin:首个采样中心坐标。
// 射线按行主序存储:索引 = v * uCount + u。
// 采样位置采用网格中心约定(技术方案 §3.3):
//   Z-Dexel 射线 (i,j) 的 (x,y) = (uMin + i*du, vMin + j*dv),深度沿 +Z。
struct DexelGrid {
    int uCount = 0;
    int vCount = 0;
    double uMin = 0.0;
    double vMin = 0.0;
    double du = 0.0;
    double dv = 0.0;
    std::vector<DexelIntervals> rays;

    std::size_t rayIndex(int u, int v) const {
        return static_cast<std::size_t>(v) * static_cast<std::size_t>(uCount) +
               static_cast<std::size_t>(u);
    }
    bool inRange(int u, int v) const {
        return u >= 0 && u < uCount && v >= 0 && v < vCount;
    }
    DexelIntervals& ray(int u, int v) { return rays[rayIndex(u, v)]; }
    const DexelIntervals& ray(int u, int v) const { return rays[rayIndex(u, v)]; }

    // 配置网格尺寸与采样参数,并清空所有射线。
    void configure(int uCount_, int vCount_, double uMin_, double vMin_, double du_,
                   double dv_) {
        uCount = uCount_;
        vCount = vCount_;
        uMin = uMin_;
        vMin = vMin_;
        du = du_;
        dv = dv_;
        rays.assign(static_cast<std::size_t>(uCount_) *
                        static_cast<std::size_t>(vCount_),
                    DexelIntervals{});
    }

    bool empty() const { return uCount <= 0 || vCount <= 0 || rays.empty(); }

    // 是否为同一采样配置(uCount/vCount 必须一致;spacing 以容差比较)。
    // 用于布尔运算前校验扫掠网格与工件网格对齐。
    bool sameSampling(const DexelGrid& o, double eps) const {
        return uCount == o.uCount && vCount == o.vCount && du == o.du &&
               dv == o.dv && std::fabs(uMin - o.uMin) <= eps &&
               std::fabs(vMin - o.vMin) <= eps;
    }
};

// Tri-Dexel 模型:三个正交方向 Dexel 网格组成的工件材料真值(技术方案 §2.1)。
// version:每次成功提交布尔事务后递增,用于版本一致性 / 过期结果判定(§13.1)。
struct TriDexelModel {
    DexelGrid xGrid; // YZ 网格,深度 X
    DexelGrid yGrid; // XZ 网格,深度 Y
    DexelGrid zGrid; // XY 网格,深度 Z
    std::uint64_t version = 0;

    DexelGrid& grid(DexelAxis a) {
        switch (a) {
            case DexelAxis::X: return xGrid;
            case DexelAxis::Y: return yGrid;
            case DexelAxis::Z: return zGrid;
        }
        return zGrid; // 不可达
    }
    const DexelGrid& grid(DexelAxis a) const {
        switch (a) {
            case DexelAxis::X: return xGrid;
            case DexelAxis::Y: return yGrid;
            case DexelAxis::Z: return zGrid;
        }
        return zGrid; // 不可达
    }
};

} // namespace camx::sim
