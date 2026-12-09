#pragma once

// 回转母线解析求交(技术方案 §7.3 / 论文 §4.2.1 的「轮廓修正」,Phase 3)。
//
// 离散刀具网格只负责光栅化出「候选像素」,片元着色器再把射线与**回转母线段**做解析
// 求交,以消除圆弧段被直折线逼近带来的深度误差(方案 §7.1 的离散化误差、§7.2)。
//
//   Line → 圆柱 / 圆锥台 / 圆盘(二次或一次方程,闭式)。
//   Arc  → 球面(centerR==0,二次闭式)/ 环面(centerR>0,四次方程 → 有界区间数值迭代)。
//
// 本文件为 CPU 双精度参考实现(§17.2 的对照基准),GPU 端在 sweep_corrected_shaders.h
// 中镜像同一算法(float)。二者必须共用同一套数学约定(轴置换、单位射线方向、深度=沿
// 射线距离)。

#include "Sim/Common/sim_types.h"
#include "Sim/Tool/revolved_profile.h"

namespace camx::sim {

struct AnalyticConfig {
    int torusIterations = 24;      // 环面 Newton 迭代次数
    double torusValueTol = 1e-10;  // 环面 |F| 收敛阈值(mm^2 量级)
    double angleEpsilon = 1e-7;    // 弧段 φ 范围判定容差(弧度)
    double rangeEpsilon = 1e-9;    // 直线段 z/r 范围判定容差(mm)
};

// 求射线与**单个**回转母线段表面的交点深度 t(沿单位方向 D 的距离)。
//
//   O, D   : 刀具局部坐标, D 必须为单位方向(旋转保持长度,t 即世界深度)。
//   tGuess : 近似深度(离散网格光栅化得到的 seed),用于从多根中选最近根 / 环面 Newton
//            的初值。返回离 tGuess 最近的有效根;无有效根返回 false。
//
// 有效根定义:t >= 0 且命中点落在该母线段的参数范围内(Line 的 z 区间;Arc 的 φ 区间)。
bool intersectRevolvedSegmentNear(const ProfileSegment& seg, const Vec3& O, const Vec3& D,
                                  double tGuess, double& tOut,
                                  const AnalyticConfig& cfg = {});

// 内部拆分(供单元测试直接验证直线 / 圆弧两类求交):
bool intersectRevolvedLine(const ProfileSegment& seg, const Vec3& O, const Vec3& D,
                           double tGuess, double& tOut, const AnalyticConfig& cfg);
bool intersectRevolvedArc(const ProfileSegment& seg, const Vec3& O, const Vec3& D,
                          double tGuess, double& tOut, const AnalyticConfig& cfg);

} // namespace camx::sim
