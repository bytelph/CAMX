#include "Sim/Sweep/sweep_depth_sampler.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace camx::sim {

namespace {

// Möller–Trumbore 射线-三角形求交(双面,不剔除背向)。命中时返回沿射线的参数 t。
bool intersectRayTriangle(const Vec3& o, const Vec3& d, const Vec3& a, const Vec3& b,
                          const Vec3& c, double eps, double& t) {
    const Vec3 e1 = b - a;
    const Vec3 e2 = c - a;
    const Vec3 p = d.cross(e2);
    const double det = e1.dot(p);
    if (std::fabs(det) < eps) {
        return false;
    }
    const double inv = 1.0 / det;
    const Vec3 s = o - a;
    const double u = inv * s.dot(p);
    if (u < -eps || u > 1.0 + eps) {
        return false;
    }
    const Vec3 q = s.cross(e1);
    const double v = inv * d.dot(q);
    if (v < -eps || u + v > 1.0 + eps) {
        return false;
    }
    t = inv * e2.dot(q);
    return true;
}

} // namespace

SweepDepthResult SweepDepthSampler::sample(DexelAxis axis, const DexelGrid& modelGrid,
                                           const Aabb& sweptAabb, const ToolMesh& tool,
                                           const std::vector<ToolPose>& poses) const {
    const AxisProjection pr = axisProjection(axis);
    const SweepRoi roi = computeSweepRoi(axis, modelGrid, sweptAabb, 1e-3);

    SweepDepthResult res;
    res.axis = axis;
    res.u0 = roi.u0;
    res.v0 = roi.v0;
    res.width = roi.width;
    res.height = roi.height;
    res.bottom.assign(static_cast<std::size_t>(roi.width) * roi.height,
                      SweepDepthResult::kNoDepth);
    res.top.assign(static_cast<std::size_t>(roi.width) * roi.height,
                   SweepDepthResult::kNoDepth);
    if (roi.width <= 0 || roi.height <= 0) {
        return res;
    }

    const double inf = std::numeric_limits<double>::infinity();
    const TriMesh& mesh = tool.mesh;
    for (int py = 0; py < roi.height; ++py) {
        for (int px = 0; px < roi.width; ++px) {
            // 射线原点:该 Dexel 网格中心,深度分量置 0;方向沿深度轴 +1。
            Vec3 origin;
            Vec3 dir;
            origin[pr.uAxis] = roi.uMin + (roi.u0 + px) * roi.du;
            origin[pr.vAxis] = roi.vMin + (roi.v0 + py) * roi.dv;
            dir[pr.depthAxis] = 1.0;

            double dmin = inf;
            double dmax = -inf;
            bool hit = false;
            for (const ToolPose& pose : poses) {
                const Mat4 inv = pose.toolToWorld.inverseRigid();
                const Vec3 oL = inv.transformPoint(origin);
                const Vec3 dL = inv.transformDirection(dir).normalized();
                for (const auto& tri : mesh.triangles) {
                    double t = 0.0;
                    if (intersectRayTriangle(oL, dL, mesh.vertices[tri[0]],
                                             mesh.vertices[tri[1]], mesh.vertices[tri[2]],
                                             tol_.intersectionEpsilon, t)) {
                        const Vec3 lp = oL + dL * t;
                        const Vec3 wp = pose.toolToWorld.transformPoint(lp);
                        const double depth = worldComp(wp, pr.depthAxis);
                        dmin = std::min(dmin, depth);
                        dmax = std::max(dmax, depth);
                        hit = true;
                    }
                }
            }
            if (hit) {
                const std::size_t idx = static_cast<std::size_t>(py) * roi.width + px;
                res.bottom[idx] = static_cast<float>(dmin);
                res.top[idx] = static_cast<float>(dmax);
            }
        }
    }
    return res;
}

} // namespace camx::sim
