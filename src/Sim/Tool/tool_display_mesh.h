#pragma once

// 刀具显示网格：在切削部分网格之上添加非切削「刀杆」与「刀柄」。
// 仅用于视口显示，绝不参与材料去除 / 扫掠体构建（扫掠体仍使用切削部分 profile/网格）。
// 坐标约定与 ToolPose 一致：刀尖在原点，刀轴 +Z（刀杆/刀柄沿 +Z 延伸）。

#include "Sim/Common/sim_types.h"

namespace camx::sim {

// 返回 = 原切削部分网格 + 刀杆 + 刀柄（同一 TriMesh）。
// shankLength < 0（默认）时按切削部分高度自动估算，=0 表示无刀杆；
// holderLength <= 0 时默认 35 mm；
// 刀柄半径 = max(holderRadiusScale * rCut, rCut + holderRadiusMargin)；
// 刀杆半径 = 0.85 * rCut（比切削部分略细以区分台阶）；holderOverlap > 0 时
// 刀柄底部向下覆盖刀杆/切削顶部一段（用于机床仿真中露出主轴端面下的刀柄）。
TriMesh buildToolDisplayMesh(const TriMesh& cuttingMesh, double shankLength = -1.0,
                             double holderLength = 0.0,
                             double holderRadiusScale = 2.4,
                             double holderRadiusMargin = 10.0,
                             double holderOverlap = 0.0);

} // namespace camx::sim
