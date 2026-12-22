#pragma once

// 回转刀具的「下表面」高度函数：给定到刀轴的径向距离 r，返回刀具实体最低点的
// ToolLocal Z（刀尖在原点、刀轴 +Z）。仅用于三轴 Z-MAP。

#include "Sim/Tool/revolved_profile.h"

#include <limits>
#include <vector>

namespace camx::sim {

class ZMapToolEnvelope {
public:
    ZMapToolEnvelope() = default;
    explicit ZMapToolEnvelope(const ToolProfile& profile);

    bool valid() const { return maxRadius_ > 0.0; }
    double maxRadius() const { return maxRadius_; }
    double minLowerZ() const { return minLowerZ_; }

    // r 超出刀具最大半径时返回 +infinity。
    double lowerZ(double r) const;

    // 与工具实体相交判定（含边界容差）。
    bool covers(double r) const { return r <= maxRadius_ + 1e-9; }

private:
    ToolProfile profile_;
    double maxRadius_ = 0.0;
    double minLowerZ_ = 0.0;
    int arcSubdiv_ = 64;
};

} // namespace camx::sim
