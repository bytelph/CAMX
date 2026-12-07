#pragma once

// 变化区域(技术方案 §8.4 / 设计 §9 步骤 9)。
// 由实际变化射线计算受影响的 world AABB;三方向各扫描一次材料深度范围,再对每条变化
// 射线取 changedRayWorldAabb 并并集。无变化射线 / 无材料返回空盒(min > max)。

#include "Sim/Common/sim_types.h"
#include "Sim/Dexel/changed_dexel_ray.h"
#include "Sim/Dexel/dexel_grid.h"

#include <vector>

namespace camx::sim {

Aabb computeChangedRegion(const TriDexelModel& model,
                          const std::vector<ChangedDexelRay>& rays);

} // namespace camx::sim
