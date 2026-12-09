#pragma once

// 采样方向 → 世界坐标轴映射(技术方案 §6.4 表 6-1)。
// 该映射是 CPU 参考采样器与 GPU 着色器**共用**的唯一坐标约定来源:CPU 侧用它把
// 世界坐标拆成 (u,v,depth),GPU 侧把同样三个轴索引作为 uniform 传入着色器,保证二者
// 把同一个 Dexel 射线映射到同一个像素。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/sim_types.h"

namespace camx::sim {

// 二维 Dexel 网格的 u 轴 / v 轴以及深度方向分别对应哪个世界轴(0=X,1=Y,2=Z)。
//   Z-Dexel:u=X, v=Y, 深度 Z
//   X-Dexel:u=Y, v=Z, 深度 X
//   Y-Dexel:u=X, v=Z, 深度 Y
struct AxisProjection {
    int uAxis;
    int vAxis;
    int depthAxis;
};

inline AxisProjection axisProjection(DexelAxis a) {
    switch (a) {
        case DexelAxis::X: return {1, 2, 0}; // u=Y, v=Z, 深度 X
        case DexelAxis::Y: return {0, 2, 1}; // u=X, v=Z, 深度 Y
        case DexelAxis::Z: return {0, 1, 2}; // u=X, v=Y, 深度 Z
    }
    return {0, 1, 2};
}

// 取世界坐标某个轴分量(axis: 0=X,1=Y,2=Z)。
inline double worldComp(const Vec3& p, int axis) {
    return axis == 0 ? p.x : (axis == 1 ? p.y : p.z);
}

// 把世界坐标按投影拆成 (u, v, depth) 三分量。
inline Vec3 projectWorld(const Vec3& p, const AxisProjection& pr) {
    return {worldComp(p, pr.uAxis), worldComp(p, pr.vAxis), worldComp(p, pr.depthAxis)};
}

} // namespace camx::sim
