#include "Sim/Sweep/swept_mesh_depth_sampler.h"

#include "Sim/Common/task_pool.h"
#include "Sim/Sweep/dexel_projection.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace camx::sim {
namespace {

bool intersectRayTriangle(const Vec3& o, const Vec3& d, const Vec3& a, const Vec3& b,
                          const Vec3& c, double eps, double& t) {
    const Vec3 e1 = b - a;
    const Vec3 e2 = c - a;
    const Vec3 p = d.cross(e2);
    const double det = e1.dot(p);
    if (std::fabs(det) < eps) return false;
    const double inv = 1.0 / det;
    const Vec3 s = o - a;
    const double u = inv * s.dot(p);
    if (u < -eps || u > 1.0 + eps) return false;
    const Vec3 q = s.cross(e1);
    const double v = inv * d.dot(q);
    if (v < -eps || u + v > 1.0 + eps) return false;
    t = inv * e2.dot(q);
    return true;
}

} // namespace

SweepDepthResult SweptMeshDepthSampler::sample(DexelAxis axis, const DexelGrid& modelGrid,
                                               const Aabb& sweptAabb,
                                               const TriMesh& mesh,
                                               const Vec3& openNormal, bool ballEnd) const {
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
    res.fallbackUsed = true; // 连续扫掠网格路径,不是 GPU 单区间
    if (roi.width <= 0 || roi.height <= 0 || mesh.triangles.empty()) return res;

    const std::size_t npix =
        static_cast<std::size_t>(roi.width) * static_cast<std::size_t>(roi.height);
    res.rays.assign(npix, DexelIntervals{});

    // 三角形在 (u,v) 平面的包围盒:逐射线先做二维剔除,避免对全部三角形求交。
    struct TriBox {
        double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
    };
    std::vector<TriBox> boxes(mesh.triangles.size());
    for (std::size_t t = 0; t < mesh.triangles.size(); ++t) {
        const auto& tri = mesh.triangles[t];
        const Vec3& a = mesh.vertices[tri[0]];
        const Vec3& b = mesh.vertices[tri[1]];
        const Vec3& c = mesh.vertices[tri[2]];
        TriBox& box = boxes[t];
        box.u0 = std::min({worldComp(a, pr.uAxis), worldComp(b, pr.uAxis),
                           worldComp(c, pr.uAxis)});
        box.u1 = std::max({worldComp(a, pr.uAxis), worldComp(b, pr.uAxis),
                           worldComp(c, pr.uAxis)});
        box.v0 = std::min({worldComp(a, pr.vAxis), worldComp(b, pr.vAxis),
                           worldComp(c, pr.vAxis)});
        box.v1 = std::max({worldComp(a, pr.vAxis), worldComp(b, pr.vAxis),
                           worldComp(c, pr.vAxis)});
    }
    const double bboxEps = 1e-9;

    // 2D 空间分箱:按 (u,v) 像素块建立三角形候选表,每条射线只检查同块内的
    // 候选三角形,避免逐射线遍历整张扫掠网格(五轴连续扫掠网格可达数千三角面)。
    // 球冠大量小三角形落在射线之间。小 ROI 直接建立逐射线候选表。
    const bool direct = ballEnd && npix <= 8192;
    const int kBinPixels = direct ? 1 : 4;
    constexpr std::size_t kMaxBinsPerTri = 256;
    const int binsU = std::max(1, (roi.width + kBinPixels - 1) / kBinPixels);
    const int binsH = std::max(1, (roi.height + kBinPixels - 1) / kBinPixels);
    const std::size_t binCount =
        static_cast<std::size_t>(binsU) * static_cast<std::size_t>(binsH);
    const double rayU0 = roi.uMin + static_cast<double>(roi.u0) * roi.du;
    const double rayV0 = roi.vMin + static_cast<double>(roi.v0) * roi.dv;
    std::vector<std::uint32_t> binOffsets(binCount + 1, 0);
    std::vector<std::uint32_t> binTris;
    std::vector<std::uint32_t> largeTris;
    bool useBins = mesh.triangles.size() >= 32;
    if (useBins) {
        struct TriRange {
            int px0 = 0, px1 = -1, py0 = 0, py1 = -1;
        };
        std::vector<TriRange> ranges(mesh.triangles.size());
        for (std::size_t t = 0; t < mesh.triangles.size(); ++t) {
            const TriBox& box = boxes[t];
            const double ux0 = (box.u0 - bboxEps - rayU0) / roi.du;
            const double ux1 = (box.u1 + bboxEps - rayU0) / roi.du;
            const double vy0 = (box.v0 - bboxEps - rayV0) / roi.dv;
            const double vy1 = (box.v1 + bboxEps - rayV0) / roi.dv;
            int px0 = static_cast<int>(std::floor(ux0));
            int px1 = static_cast<int>(std::floor(ux1));
            int py0 = static_cast<int>(std::floor(vy0));
            int py1 = static_cast<int>(std::floor(vy1));
            if (px1 < 0 || px0 >= roi.width || py1 < 0 || py0 >= roi.height) continue;
            px0 = std::max(0, std::min(roi.width - 1, px0));
            px1 = std::max(0, std::min(roi.width - 1, px1));
            py0 = std::max(0, std::min(roi.height - 1, py0));
            py1 = std::max(0, std::min(roi.height - 1, py1));
            if (direct) {
                // 与 testTriangle 使用完全相同的格点坐标和包含判定，保留切点。
                if (roi.uMin + (roi.u0 + px0) * roi.du < box.u0 - bboxEps) ++px0;
                if (roi.vMin + (roi.v0 + py0) * roi.dv < box.v0 - bboxEps) ++py0;
                if (px0 > px1 || py0 > py1) continue;
            }
            const int bx0 = px0 / kBinPixels;
            const int bx1 = px1 / kBinPixels;
            const int by0 = py0 / kBinPixels;
            const int by1 = py1 / kBinPixels;
            const std::size_t covered = static_cast<std::size_t>(bx1 - bx0 + 1) *
                                        static_cast<std::size_t>(by1 - by0 + 1);
            if (covered > kMaxBinsPerTri) {
                largeTris.push_back(static_cast<std::uint32_t>(t));
                continue;
            }
            ranges[t] = {px0, px1, py0, py1};
            for (int by = by0; by <= by1; ++by)
                for (int bx = bx0; bx <= bx1; ++bx)
                    ++binOffsets[static_cast<std::size_t>(by) * binsU + bx + 1];
        }
        for (std::size_t i = 0; i < binCount; ++i)
            binOffsets[i + 1] += binOffsets[i];
        binTris.resize(binOffsets[binCount]);
        std::vector<std::uint32_t> cursor(binOffsets.begin(), binOffsets.end() - 1);
        for (std::size_t t = 0; t < ranges.size(); ++t) {
            const TriRange& r = ranges[t];
            if (r.px1 < r.px0 || r.py1 < r.py0) continue;
            const int bx0 = r.px0 / kBinPixels;
            const int bx1 = r.px1 / kBinPixels;
            const int by0 = r.py0 / kBinPixels;
            const int by1 = r.py1 / kBinPixels;
            for (int by = by0; by <= by1; ++by)
                for (int bx = bx0; bx <= bx1; ++bx) {
                    const std::size_t bi = static_cast<std::size_t>(by) * binsU + bx;
                    binTris[cursor[bi]++] = static_cast<std::uint32_t>(t);
                }
        }
    }

    // 网格沿深度方向的最大值:顶部开放(顶面有意省略)时用它补远端,
    // 而不是无条件补 ROI 上界——X/Y 方向的掠射伪影补上界会误删材料。
    double meshDepthMax = -std::numeric_limits<double>::infinity();
    for (const Vec3& v : mesh.vertices) {
        meshDepthMax = std::max(meshDepthMax, worldComp(v, pr.depthAxis));
    }
    if (!std::isfinite(meshDepthMax)) meshDepthMax = roi.depthMax;
    const double farDepth = std::min(roi.depthMax, meshDepthMax);

    // 只有射线方向接近开放边界法矢(刀轴)时,"补远上界"才对应真实的开放顶面。
    Vec3 axisDir{0, 0, 0};
    axisDir[pr.depthAxis] = 1.0;
    const double openDot =
        openNormal.lengthSq() > 1e-20 ? std::fabs(axisDir.dot(openNormal.normalized()))
                                      : 0.0;
    const bool openAlongAxis = openDot >= 0.5;

    auto sampleRows = [&](int vBegin, int vEnd) {
        std::vector<double> depths;
        depths.reserve(16);
        for (int py = vBegin; py < vEnd; ++py) {
            for (int px = 0; px < roi.width; ++px) {
                Vec3 origin;
                Vec3 dir;
                const double u = roi.uMin + static_cast<double>(roi.u0 + px) * roi.du;
                const double v = roi.vMin + static_cast<double>(roi.v0 + py) * roi.dv;
                origin[pr.uAxis] = u;
                origin[pr.vAxis] = v;
                dir[pr.depthAxis] = 1.0;

                depths.clear();
                auto testTriangle = [&](std::uint32_t t) {
                    const TriBox& box = boxes[t];
                    if (u < box.u0 - bboxEps || u > box.u1 + bboxEps ||
                        v < box.v0 - bboxEps || v > box.v1 + bboxEps) {
                        return;
                    }
                    const auto& tri = mesh.triangles[t];
                    const Vec3& a = mesh.vertices[tri[0]];
                    const Vec3& b = mesh.vertices[tri[1]];
                    const Vec3& c = mesh.vertices[tri[2]];
                    double depth = 0.0;
                    if (!intersectRayTriangle(origin, dir, a, b, c,
                                              tol_.intersectionEpsilon, depth)) {
                        return;
                    }
                    depths.push_back(depth);
                };
                if (useBins) {
                    const std::size_t bi =
                        static_cast<std::size_t>(py / kBinPixels) * binsU +
                        static_cast<std::size_t>(px / kBinPixels);
                    for (std::uint32_t k = binOffsets[bi]; k < binOffsets[bi + 1]; ++k)
                        testTriangle(binTris[k]);
                    for (std::uint32_t t : largeTris) testTriangle(t);
                } else {
                    for (std::uint32_t t = 0; t < mesh.triangles.size(); ++t)
                        testTriangle(t);
                }
                if (depths.empty()) continue;

                std::sort(depths.begin(), depths.end());
                // 去重(论文 3.2.2):合并 epsilon 内的交点。
                const double eps = tol_.intervalMergeEpsilon;
                std::size_t w = 0;
                for (std::size_t i = 0; i < depths.size(); ++i) {
                    if (w == 0 || depths[i] - depths[w - 1] > eps) {
                        depths[w++] = depths[i];
                    }
                }
                depths.resize(w);

                // 顶部开放:奇数交点时在远端补"网格深度上界";若最远交点已经
                // 达到网格上界(掠射/数值伪影),或射线方向不沿开放边界法矢,
                // 则丢弃该交点,避免误删材料。
                if (depths.size() % 2 == 1) {
                    if (openAlongAxis &&
                        farDepth > depths.back() + tol_.minIntervalLength) {
                        depths.push_back(farDepth);
                        std::sort(depths.begin(), depths.end());
                    } else {
                        depths.pop_back();
                    }
                }

                DexelIntervals& out =
                    res.rays[static_cast<std::size_t>(py) * roi.width + px];
                for (std::size_t i = 0; i + 1 < depths.size(); i += 2) {
                    const double b = depths[i];
                    const double e = depths[i + 1];
                    if (e - b > tol_.minIntervalLength) out.push_back({b, e});
                }
                sortAndMerge(out, eps);
            }
        }
    };

    if (pool_ != nullptr && roi.height > 1) {
        pool_->parallelFor(0, roi.height, sampleRows);
    } else {
        sampleRows(0, roi.height);
    }
    return res;
}

} // namespace camx::sim
