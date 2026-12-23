#include "Sim/Dexel/changed_region.h"

#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Common/dexel_axis.h"

#include <algorithm>

namespace camx::sim {

Aabb computeChangedRegion(const TriDexelModel& model,
                          const std::vector<ChangedDexelRay>& rays) {
    // 深度范围只对 changedBounds 缺失的射线才需要;惰性计算,避免全网格预扫描。
    double depthLo[3] = {0.0, 0.0, 0.0};
    double depthHi[3] = {0.0, 0.0, 0.0};
    bool haveExtent[3] = {false, false, false};

    Aabb out;
    bool first = true;
    for (const ChangedDexelRay& r : rays) {
        const DexelGrid& g = model.grid(r.axis);
        if (g.uCount < 1 || g.vCount < 1) continue;
        if (!g.inRange(static_cast<int>(r.u), static_cast<int>(r.v))) continue;

        const int ai = static_cast<int>(r.axis);
        if (r.changedBounds.empty() && !haveExtent[ai]) {
            axisDepthExtent(g, depthLo[ai], depthHi[ai]);
            haveExtent[ai] = true;
        }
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
