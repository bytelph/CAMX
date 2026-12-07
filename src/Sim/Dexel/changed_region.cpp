#include "Sim/Dexel/changed_region.h"

#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Common/dexel_axis.h"

#include <algorithm>

namespace camx::sim {

Aabb computeChangedRegion(const TriDexelModel& model,
                          const std::vector<ChangedDexelRay>& rays) {
    // 三方向各扫描一次材料深度范围(空区间射线的保守回退需要)。
    double depthLo[3], depthHi[3];
    for (int a = 0; a < 3; ++a) {
        axisDepthExtent(model.grid(static_cast<DexelAxis>(a)), depthLo[a], depthHi[a]);
    }

    Aabb out;
    bool first = true;
    for (const ChangedDexelRay& r : rays) {
        const DexelGrid& g = model.grid(r.axis);
        if (g.uCount < 1 || g.vCount < 1) continue;
        if (!g.inRange(static_cast<int>(r.u), static_cast<int>(r.v))) continue;

        const int ai = static_cast<int>(r.axis);
        const Aabb b = changedRayWorldAabb(r, g, depthLo[ai], depthHi[ai]);
        if (b.empty()) continue;

        if (first) {
            out = b;
            first = false;
        } else {
            out.min.x = std::min(out.min.x, b.min.x);
            out.min.y = std::min(out.min.y, b.min.y);
            out.min.z = std::min(out.min.z, b.min.z);
            out.max.x = std::max(out.max.x, b.max.x);
            out.max.y = std::max(out.max.y, b.max.y);
            out.max.z = std::max(out.max.z, b.max.z);
        }
    }
    if (first) { // 空盒哨兵
        out.min = Vec3{1.0, 0.0, 0.0};
        out.max = Vec3{0.0, -1.0, 0.0};
    }
    return out;
}

} // namespace camx::sim
