#pragma once

// 刀具有向距离场(论文 2.2.4 / 3.4)。
// 回转体的 SDF 可降维:三维点 (x,y,z) 到刀具的距离 = 二维点 (ρ, z) 到回转母线的距离,
// 其中 ρ = sqrt(x^2 + y^2)(同一经线平面内最近点)。

#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"

namespace camx::sim {

// 点到刀具的有向距离(内负外正)。p 须在刀具局部坐标系:刀尖在原点,刀轴沿 +Z。
double toolSdf(const Tool& tool, const Vec3& p);

} // namespace camx::sim
