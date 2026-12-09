#include "Sim/Sweep/swept_aabb.h"

#include <algorithm>
#include <limits>

namespace camx::sim {

Aabb computeSweptAabb(const Aabb& toolLocalAabb, const std::vector<ToolPose>& poses,
                      double margin) {
    const double inf = std::numeric_limits<double>::infinity();
    Aabb b{{inf, inf, inf}, {-inf, -inf, -inf}};
    for (const ToolPose& pose : poses) {
        for (int i = 0; i < 8; ++i) {
            const Vec3 w = pose.toolToWorld.transformPoint(toolLocalAabb.corner(i));
            b.min.x = std::min(b.min.x, w.x);
            b.min.y = std::min(b.min.y, w.y);
            b.min.z = std::min(b.min.z, w.z);
            b.max.x = std::max(b.max.x, w.x);
            b.max.y = std::max(b.max.y, w.y);
            b.max.z = std::max(b.max.z, w.z);
        }
    }
    if (margin > 0.0) {
        b.min = b.min - Vec3{margin, margin, margin};
        b.max = b.max + Vec3{margin, margin, margin};
    }
    return b;
}

} // namespace camx::sim
