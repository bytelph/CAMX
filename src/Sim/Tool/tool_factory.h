#pragma once

// 5 参数刀具 → 回转母线(技术方案 §6.1 的 Line/Arc 段构造)。
// 刀尖在原点、刀轴 +Z。参数约定(本实现自洽,不复制论文 B 公式中的笔误):
//   - makeFlatEndProfile(D, L)          : D = 直径
//   - makeBallEndProfile(D, L)          : D = 直径(半球半径 D/2)
//   - makeCornerRadiusProfile(D, R, L)  : D = 最大(侧刃)直径,R = 圆角半径(≤ D/2)
//   - makeTaperProfile(Dt, A, FL, L)    : Dt = 刀尖直径,A = 锥度半角(度)
//   - makeTaperCornerProfile(Df, R, A, FL, L): Df = 底平面直径,R = 圆角半径,A = 锥度半角

#include "Sim/Tool/revolved_profile.h"

namespace camx::sim {

ToolProfile makeFlatEndProfile(double diameter, double length);
ToolProfile makeBallEndProfile(double diameter, double length);
ToolProfile makeCornerRadiusProfile(double diameter, double cornerRadius, double length);
ToolProfile makeTaperProfile(double tipDiameter, double taperAngleDeg, double fluteLength,
                             double length);
ToolProfile makeTaperCornerProfile(double flatDiameter, double cornerRadius,
                                   double taperAngleDeg, double fluteLength, double length);

} // namespace camx::sim
