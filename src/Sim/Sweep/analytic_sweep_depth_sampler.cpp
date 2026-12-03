#include "Sim/Sweep/analytic_sweep_depth_sampler.h"

#include "Sim/Sweep/dexel_projection.h"
#include "Sim/Sweep/sweep_depth_sampler.h"

#include <cmath>
#include <limits>
#include <string>

namespace camx::sim {

SweepDepthResult AnalyticSweepDepthSampler::sample(DexelAxis axis, const DexelGrid& modelGrid,
                                                   const Aabb& sweptAabb,
                                                   const ToolProfile& profile,
                                                   const ToolMesh& tool,
                                                   const std::vector<ToolPose>& poses) const {
    // 1) 离散网格产生候选区间(候选像素 + seed)。
    SweepDepthSampler facet(tol_);
    SweepDepthResult res = facet.sample(axis, modelGrid, sweptAabb, tool, poses);
    if (res.width <= 0 || res.height <= 0 || profile.segments.empty() || poses.empty()) {
        return res;
    }

    const AxisProjection pr = axisProjection(axis);
    std::size_t skippedMultiInterval = 0;
    for (int py = 0; py < res.height; ++py) {
        for (int px = 0; px < res.width; ++px) {
            const std::size_t idx = static_cast<std::size_t>(py) * res.width + px;
            if (!res.hasCoverage(px, py)) {
                continue;
            }
            // 解析修正只对「已证明单区间」的射线有意义;多区间射线保留栅格结果。
            const DexelIntervals& iv = res.intervalsAt(px, py);
            if (iv.size() != 1) {
                ++skippedMultiInterval;
                continue;
            }

            // 世界射线(深度分量置 0,方向沿深度轴 +1)。
            Vec3 origin;
            Vec3 dir;
            origin[pr.uAxis] = modelGrid.uMin + (res.u0 + px) * modelGrid.du;
            origin[pr.vAxis] = modelGrid.vMin + (res.v0 + py) * modelGrid.dv;
            dir[pr.depthAxis] = 1.0;

            // 对 bottom / top 分别把离散深度修正到离它最近的解析根。
            const double seedB = iv[0].begin;
            const double seedT = iv[0].end;
            double bestB = seedB;
            double bestT = seedT;
            double bestDistB = std::numeric_limits<double>::infinity();
            double bestDistT = std::numeric_limits<double>::infinity();

            for (const ToolPose& pose : poses) {
                const Mat4 inv = pose.toolToWorld.inverseRigid();
                const Vec3 oL = inv.transformPoint(origin);
                const Vec3 dL = inv.transformDirection(dir).normalized();
                for (const ProfileSegment& seg : profile.segments) {
                    double t = 0.0;
                    if (intersectRevolvedSegmentNear(seg, oL, dL, seedB, t, cfg_)) {
                        const double d = std::fabs(t - seedB);
                        if (d < bestDistB) {
                            bestDistB = d;
                            bestB = t;
                        }
                    }
                    if (intersectRevolvedSegmentNear(seg, oL, dL, seedT, t, cfg_)) {
                        const double d = std::fabs(t - seedT);
                        if (d < bestDistT) {
                            bestDistT = d;
                            bestT = t;
                        }
                    }
                }
            }
            if (bestB < bestT) {
                res.rays[idx] = DexelIntervals{{bestB, bestT}};
            }
        }
    }

    if (skippedMultiInterval > 0) {
        res.warnings.push_back("analytic correction skipped on " +
                               std::to_string(skippedMultiInterval) + " multi-interval rays");
    }
    return res;
}

} // namespace camx::sim
