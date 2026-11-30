#pragma once

// 基于回转母线参数解析的扫掠体深度矫正(论文 4.2.2)。
// 面片深度采样得到的是构成扫掠体表面模型的三角面片深度,而非理想回转体表面深度
// (图 4-12 的离散分层)。本模块把采样射线变换到刀具局部系(式 4-6/4-7),直接对回转
// 母线(直线/圆弧)形成的回转体做解析求交,得到理想深度(式 4-8~4-16)。
//   直线段 → 圆台/圆锥/圆柱/圆盘:一元二次(式 4-8~4-11);
//   圆弧段 → 圆环(球):一元四次(式 4-13~4-16)数值不稳定,改用黄金分割在 θ∈[θ1,θ2]
//           迭代(图 4-17),以交点距 pixelStart 的 LengthPS 为条件逼近理想交点。
// 保持 Qt-free / 无 OCCT。

#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"
#include "Sim/tri_dexel_sweep.h"  // Mat4 / SweptDepth / SweepSampleSetup

#include <utility>
#include <vector>

namespace camx::sim {

// 射线与单个回转体母线线段的交点(刀具局部系)。t 为沿 rayD 的距离(rayD 归一化)。
struct RaySegHit {
    double tNear = +1e30;
    double tFar = -1e30;
    bool hit = false;

    void add(double t) {
        hit = true;
        if (t < tNear) tNear = t;
        if (t > tFar) tFar = t;
    }
};

// 直线线段回转体(圆盘/圆环、圆柱、圆台/圆锥)与射线求交(式 4-8~4-11)。
RaySegHit intersectLineRevolute(const ToolSegment& seg, const Vec3& rayO, const Vec3& rayD);

// 圆弧线段回转体(球/圆环)与射线求交(式 4-13~4-16;黄金分割逼近,图 4-17)。
RaySegHit intersectArcRevolute(const ToolSegment& seg, const Vec3& rayO, const Vec3& rayD);

// 射线与整把刀具(回转体)的解析交点:遍历所有母线线段取最近/最远命中。
// rayO/rayD 须在刀具局部坐标系(刀尖原点,刀轴 +Z)。
RaySegHit intersectToolAnalytic(const Tool& tool, const Vec3& rayO, const Vec3& rayD);

// 解析采样(已矫正):等价于算法 4-2 的 CPU 端实现 —— 对每条网格射线,变换到各姿态
// 刀具局部系,用回转母线解析求交,取所有姿态的最近/最远深度(理想深度)。
SweptDepth sampleSweptDepthAnalytic(const Tool& tool, const Posture& last,
                                    const Posture& target, const TriDexelModel& model,
                                    Dir dir, double k);

} // namespace camx::sim
