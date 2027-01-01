#pragma once

#include "Sim/Dexel/dexel_interval.h"
#include "Sim/NC/nc_program.h"
#include "Sim/Common/dexel_axis.h"

namespace camx::sim {

// 固定 +Z 刀轴。等高轨迹或纯垂直移动的扫掠体可按高度切成平面偏置。
class PlanarToolSweep {
public:
    static bool supports(const NcMove& move, double corner, double length);
    PlanarToolSweep(const NcMove& move, double radius, double corner, double length);
    const Aabb& bounds() const { return box_; }
    void intersect(DexelAxis axis, double u, double v, DexelIntervals& out) const;

private:
    bool onArc(double x, double y) const;
    double distanceXY(double x, double y) const;
    NcMove move_;
    double radius_, corner_, orbit_, lineLength_;
    bool full_, major_;
    Aabb box_;
};

} // namespace camx::sim
