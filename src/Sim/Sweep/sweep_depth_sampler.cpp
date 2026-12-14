#include "Sim/Sweep/sweep_depth_sampler.h"

#include "Sim/Common/task_pool.h"
#include "Sim/Sweep/dexel_projection.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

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

// 网格整体绕序方向:+1 表示三角形法线朝外,-1 表示朝内。
// 刀具网格由 revolveProfile 生成且不约束绕序(见 tool_mesh.cpp),此处用有符号体积
// 归一化法线朝向,使后续「进入 = n·d < 0」的判定与绕序无关。位姿为刚体变换,不改号。
double meshOutwardSign(const TriMesh& mesh) {
    double vol6 = 0.0;
    for (const auto& t : mesh.triangles) {
        const Vec3& a = mesh.vertices[t[0]];
        const Vec3& b = mesh.vertices[t[1]];
        const Vec3& c = mesh.vertices[t[2]];
        vol6 += a.dot(b.cross(c));
    }
    return vol6 < 0.0 ? -1.0 : 1.0;
}

struct Hit {
    double depth = 0.0;
    bool entering = false;
};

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
    res.uMin = roi.uMin;
    res.vMin = roi.vMin;
    res.du = roi.du;
    res.dv = roi.dv;
    res.depthMin = roi.depthMin;
    res.depthMax = roi.depthMax;
    if (roi.width <= 0 || roi.height <= 0) {
        return res;
    }
    res.rays.assign(static_cast<std::size_t>(roi.width) *
                        static_cast<std::size_t>(roi.height),
                    DexelIntervals{});

    const TriMesh& mesh = tool.mesh;
    const double outwardSign = meshOutwardSign(mesh);
    std::atomic<std::size_t> unbalanced{0};

    std::vector<Mat4> invPoses;
    invPoses.reserve(poses.size());
    for (const ToolPose& pose : poses) invPoses.push_back(pose.toolToWorld.inverseRigid());

    auto sampleRows = [&](int vBegin, int vEnd) {
        std::vector<Hit> hits;
        DexelIntervals poseIntervals;
        hits.reserve(mesh.triangles.size());
        poseIntervals.reserve(8);
        std::size_t localUnbalanced = 0;

        for (int py = vBegin; py < vEnd; ++py) {
            for (int px = 0; px < roi.width; ++px) {
                // 射线原点:该 Dexel 网格中心,深度分量置 0;方向沿深度轴 +1。
                Vec3 origin;
                Vec3 dir;
                origin[pr.uAxis] = roi.uMin + (roi.u0 + px) * roi.du;
                origin[pr.vAxis] = roi.vMin + (roi.v0 + py) * roi.dv;
                dir[pr.depthAxis] = 1.0;

                DexelIntervals rayIntervals;
                for (std::size_t pi = 0; pi < poses.size(); ++pi) {
                    const ToolPose& pose = poses[pi];
                    const Mat4& inv = invPoses[pi];
                    const Vec3 oL = inv.transformPoint(origin);
                    const Vec3 dL = inv.transformDirection(dir).normalized();

                    hits.clear();
                    for (const auto& tri : mesh.triangles) {
                        const Vec3& a = mesh.vertices[tri[0]];
                        const Vec3& b = mesh.vertices[tri[1]];
                        const Vec3& c = mesh.vertices[tri[2]];
                        double t = 0.0;
                        if (!intersectRayTriangle(oL, dL, a, b, c,
                                                  tol_.intersectionEpsilon, t)) {
                            continue;
                        }
                        const Vec3 lp = oL + dL * t;
                        const Vec3 wp = pose.toolToWorld.transformPoint(lp);
                        const double depth = worldComp(wp, pr.depthAxis);

                        // 世界法线(归一化);朝向由网格绕序归一化后的外法线决定。
                        Vec3 nWorld =
                            pose.toolToWorld
                                .transformDirection((b - a).cross(c - a))
                                .normalized();
                        if (nWorld.lengthSq() <= 0.0) {
                            continue; // 退化三角形
                        }
                        nWorld = nWorld * outwardSign;
                        const double nd = nWorld.dot(dir);
                        if (std::fabs(nd) <= cfg_.tangentEpsilon) {
                            continue; // 相切:不参与配对
                        }
                        hits.push_back({depth, nd < 0.0});
                    }
                    if (hits.empty()) {
                        continue;
                    }

                    // 按深度排序 + 聚簇;簇内混有进入/离开 → 相切/共享边,丢弃该簇。
                    std::sort(hits.begin(), hits.end(),
                              [](const Hit& x, const Hit& y) { return x.depth < y.depth; });

                    poseIntervals.clear();
                    bool open = false;
                    double openDepth = 0.0;
                    int enterCount = 0;
                    int exitCount = 0;
                    double clusterDepth = 0.0;

                    auto flushCluster = [&]() {
                        if (enterCount > 0 && exitCount > 0) {
                            return; // 相切 / 共享边
                        }
                        if (enterCount > 0) {
                            if (!open) { // 未开区间遇进入 → 开;重复进入忽略
                                open = true;
                                openDepth = clusterDepth;
                            }
                        } else if (exitCount > 0) {
                            if (open) { // 开区间遇离开 → 关闭并推入
                                if (clusterDepth - openDepth > tol_.minIntervalLength) {
                                    poseIntervals.push_back({openDepth, clusterDepth});
                                }
                                open = false;
                            } else {
                                ++localUnbalanced; // 离开无对应进入
                            }
                        }
                    };

                    for (const Hit& h : hits) {
                        if (enterCount + exitCount == 0 ||
                            h.depth - clusterDepth > cfg_.hitClusterEpsilon) {
                            flushCluster();
                            clusterDepth = h.depth;
                            enterCount = 0;
                            exitCount = 0;
                        }
                        if (h.entering) {
                            ++enterCount;
                        } else {
                            ++exitCount;
                        }
                    }
                    flushCluster();
                    if (open) {
                        ++localUnbalanced; // 进入无对应离开(不闭合网格)
                    }

                    sortAndMerge(poseIntervals, tol_.intervalMergeEpsilon);
                    rayIntervals.insert(rayIntervals.end(), poseIntervals.begin(),
                                        poseIntervals.end());
                }

                // 跨位姿合并(离散扫掠并集近似)。
                sortAndMerge(rayIntervals, tol_.intervalMergeEpsilon);
                const std::size_t idx =
                    static_cast<std::size_t>(py) * static_cast<std::size_t>(roi.width) +
                    static_cast<std::size_t>(px);
                res.rays[idx] = std::move(rayIntervals);
            }
        }
        if (localUnbalanced > 0)
            unbalanced.fetch_add(localUnbalanced, std::memory_order_relaxed);
    };

    if (pool_ != nullptr && roi.height > 1) {
        pool_->parallelFor(0, roi.height, sampleRows);
    } else {
        sampleRows(0, roi.height);
    }

    if (unbalanced.load() > 0) {
        res.warnings.push_back(std::to_string(unbalanced.load()) +
                               " unbalanced crossings in CPU sweep depth sampling "
                               "(open or non-watertight tool mesh)");
    }
    return res;
}

} // namespace camx::sim
