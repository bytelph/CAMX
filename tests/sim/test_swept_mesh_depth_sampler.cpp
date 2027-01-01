// 连续扫掠网格 → Dexel 区间采样测试(论文算法 3-1)。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/NC/tool_pose_interpolator.h"
#include "Sim/Sweep/sweep_depth_sampler.h"
#include "Sim/Sweep/swept_mesh_depth_sampler.h"
#include "Sim/Sweep/swept_volume_builder.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"
#include "test_runner.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace {

using namespace camx::sim;

void addQuad(TriMesh& m, const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) {
    const std::uint32_t i = static_cast<std::uint32_t>(m.vertices.size());
    m.vertices.insert(m.vertices.end(), {a, b, c, d});
    m.triangles.push_back({i, i + 1, i + 2});
    m.triangles.push_back({i, i + 2, i + 3});
}

TriMesh boxMesh(const Vec3& lo, const Vec3& hi) {
    TriMesh m;
    const Vec3 p000{lo.x, lo.y, lo.z}, p100{hi.x, lo.y, lo.z};
    const Vec3 p010{lo.x, hi.y, lo.z}, p110{hi.x, hi.y, lo.z};
    const Vec3 p001{lo.x, lo.y, hi.z}, p101{hi.x, lo.y, hi.z};
    const Vec3 p011{lo.x, hi.y, hi.z}, p111{hi.x, hi.y, hi.z};
    addQuad(m, p000, p010, p011, p001);
    addQuad(m, p100, p101, p111, p110);
    addQuad(m, p000, p001, p101, p100);
    addQuad(m, p010, p110, p111, p011);
    addQuad(m, p000, p100, p110, p010);
    addQuad(m, p001, p011, p111, p101);
    return m;
}

} // namespace

int main() {
    using namespace camx::sim;
    const GeometryTolerance tol;

    // ---- 简单立方体网格:单区间 ----
    {
        const TriMesh box = boxMesh({0, 0, 0}, {1, 1, 1});
        DexelGrid g;
        g.configure(1, 1, 0.5, 0.5, 1.0, 1.0);
        SweptMeshDepthSampler sampler(tol);
        const SweepDepthResult r =
            sampler.sample(DexelAxis::Z, g, Aabb{{0, 0, 0}, {1, 1, 1}}, box);
        CHECK(r.width == 1 && r.height == 1);
        CHECK(r.hasCoverage(0, 0));
        const DexelIntervals& iv = r.intervalsAt(0, 0);
        CHECK(iv.size() == 1);
        if (!iv.empty()) {
            CHECK_NEAR(iv[0].begin, 0.0, 1e-9);
            CHECK_NEAR(iv[0].end, 1.0, 1e-9);
        }
    }

    // ---- 球头刀连续扫掠体 vs 离散采样 ----
    {
        const ToolProfile profile = makeBallEndProfile(6.0, 20.0);
        const ToolMesh tool = revolveProfile(profile, 48, 8);
        const ToolPose a = makeToolPose({0, 0, 35}, {0, 0, 1});
        const ToolPose b = makeToolPose({2, 0, 35}, {0, 0, 1});
        const ToolPoseSet set =
            ToolPoseInterpolator::interpolate(a, b, InterpolationConfig{1.0, 0.05});

        SweptVolumeConfig cfg;
        cfg.ringsPerSegment = 6;
        cfg.angularSubdiv = 32;
        const SweptVolumeMesh sv = SweptVolumeBuilder(cfg).build(profile, set.poses);
        CHECK(!sv.fallbackRecommended);
        if (sv.fallbackRecommended) {
            std::printf("fallback: %s\n", sv.fallbackReason.c_str());
            return camx::test::reportAndExit();
        }

        DexelGrid g;
        g.configure(11, 11, -5.0, -5.0, 1.0, 1.0); // Z: u=X, v=Y
        const Aabb swept = sv.mesh.boundingBox();

        SweptMeshDepthSampler meshSampler(tol);
        // 球冠逐射线分箱与原始通用分箱的端点逐位相同。
        for (auto axis : {DexelAxis::X, DexelAxis::Y, DexelAxis::Z}) {
            DexelGrid grid;
            grid.configure(42, 97, -6, axis == DexelAxis::Z ? -6 : 31, 0.375, 0.375);
            const auto ref = meshSampler.sample(axis, grid, swept, sv.mesh);
            const auto fast = meshSampler.sample(axis, grid, swept, sv.mesh, {0, 0, 1}, true);
            CHECK(ref.rays.size() == fast.rays.size());
            for (std::size_t j = 0; j < std::min(ref.rays.size(), fast.rays.size()); ++j) {
                const auto& a = ref.rays[j];
                const auto& b = fast.rays[j];
                CHECK(a.size() == b.size());
                for (std::size_t k = 0; k < std::min(a.size(), b.size()); ++k)
                    CHECK(a[k].begin == b[k].begin && a[k].end == b[k].end);
            }
        }
        const SweepDepthResult cont =
            meshSampler.sample(DexelAxis::Z, g, swept, sv.mesh);
        const SweepDepthResult disc =
            SweepDepthSampler(tol).sample(DexelAxis::Z, g, swept, tool, set.poses);

        const int px = 5; // x = 0
        const int py = 5; // y = 0 (result ROI 从 0 开始)
        CHECK(cont.hasCoverage(px, py));
        CHECK(disc.hasCoverage(px, py));
        if (cont.hasCoverage(px, py) && disc.hasCoverage(px, py)) {
            const double bErr = std::fabs(cont.bottomAt(px, py) - disc.bottomAt(px, py));
            const double tErr = std::fabs(cont.topAt(px, py) - disc.topAt(px, py));
            std::printf("continuous vs discrete: bottomErr=%.3g topErr=%.3g\n", bErr,
                        tErr);
            CHECK(bErr <= 0.5);
            CHECK(tErr <= 1.5); // 顶部开放 + ROI margin
        }

        // 远离刀具的射线无覆盖。
        const int outX = 0; // x = -5
        CHECK(!cont.hasCoverage(outX, py));
    }

    // ---- 平底刀连续扫掠体:底面扫描轮廓(胶囊形) ----
    {
        const ToolProfile profile = makeFlatEndProfile(6.0, 20.0);
        const ToolPose a = makeToolPose({0, 0, 10}, {0, 0, 1});
        const ToolPose b = makeToolPose({8, 0, 10}, {0, 0, 1});
        const ToolPoseSet set =
            ToolPoseInterpolator::interpolate(a, b, InterpolationConfig{1.0, 0.05});

        SweptVolumeConfig cfg;
        cfg.ringsPerSegment = 6;
        cfg.angularSubdiv = 32;
        const SweptVolumeMesh sv = SweptVolumeBuilder(cfg).build(profile, set.poses);
        CHECK(!sv.fallbackRecommended);
        if (!sv.fallbackRecommended) {
            DexelGrid g;
            g.configure(22, 14, -6.0, -6.0, 1.0, 1.0); // i→x=-6+i, j→y=-6+j
            SweptMeshDepthSampler sampler(tol);
            const SweepDepthResult r =
                sampler.sample(DexelAxis::Z, g, sv.mesh.boundingBox(), sv.mesh);

            // 逐格对比解析轮廓:到线段 [(0,0),(8,0)] 的距离 ≤ 3 即在底面轮廓内。
            int insideChecked = 0, outsideChecked = 0;
            for (int py = 0; py < r.height; ++py) {
                for (int px = 0; px < r.width; ++px) {
                    const double x = r.uMin + static_cast<double>(r.u0 + px) * r.du;
                    const double y = r.vMin + static_cast<double>(r.v0 + py) * r.dv;
                    const double cx = std::max(0.0, std::min(8.0, x));
                    const double dist = std::hypot(x - cx, y);
                    if (std::fabs(dist - 3.0) < 0.4) continue; // 轮廓边界带不判
                    const bool inside = dist < 3.0;
                    const bool covered = r.hasCoverage(px, py);
                    CHECK(covered == inside);
                    if (inside) {
                        ++insideChecked;
                        if (covered) CHECK_NEAR(r.bottomAt(px, py), 10.0, 0.05);
                    } else {
                        ++outsideChecked;
                    }
                }
            }
            // 覆盖了轮廓内外的足够样本。
            CHECK(insideChecked > 20);
            CHECK(outsideChecked > 20);
        }
    }

    // ---- 平底刀圆弧轨迹:底面轮廓 = 到圆弧曲线距离 ≤ R ----
    {
        const ToolProfile profile = makeFlatEndProfile(6.0, 20.0);
        constexpr double kPi = 3.14159265358979323846;
        constexpr double kRadius = 20.0;
        const int kSteps = 24;
        std::vector<ToolPose> poses;
        for (int k = 0; k <= kSteps; ++k) {
            const double a = 0.5 * kPi * static_cast<double>(k) / kSteps;
            poses.push_back(makeToolPose(
                {kRadius * std::sin(a), kRadius * (1.0 - std::cos(a)), 10.0}, {0, 0, 1}));
        }

        SweptVolumeConfig cfg;
        cfg.ringsPerSegment = 6;
        cfg.angularSubdiv = 32;
        const SweptVolumeMesh sv = SweptVolumeBuilder(cfg).build(profile, poses);
        CHECK(!sv.fallbackRecommended);
        if (!sv.fallbackRecommended) {
            DexelGrid g;
            g.configure(26, 30, -6.0, -6.0, 1.0, 1.0);
            SweptMeshDepthSampler sampler(tol);
            const SweepDepthResult r =
                sampler.sample(DexelAxis::Z, g, sv.mesh.boundingBox(), sv.mesh);

            // 圆弧:圆心 (0,20)、半径 20,方位角 [-90°, 0°]。
            auto distanceToArc = [&](double x, double y) {
                const double vx = x - 0.0;
                const double vy = y - kRadius;
                const double ang = std::atan2(vy, vx);
                if (ang >= -0.5 * kPi - 1e-9 && ang <= 1e-9) {
                    return std::fabs(std::hypot(vx, vy) - kRadius);
                }
                return std::min(std::hypot(x - 0.0, y - 0.0),
                                std::hypot(x - kRadius, y - kRadius));
            };
            int insideChecked = 0, outsideChecked = 0;
            for (int py = 0; py < r.height; ++py) {
                for (int px = 0; px < r.width; ++px) {
                    const double x = r.uMin + static_cast<double>(r.u0 + px) * r.du;
                    const double y = r.vMin + static_cast<double>(r.v0 + py) * r.dv;
                    const double dist = distanceToArc(x, y);
                    if (std::fabs(dist - 3.0) < 0.5) continue;
                    const bool inside = dist < 3.0;
                    const bool covered = r.hasCoverage(px, py);
                    CHECK(covered == inside);
                    if (inside) {
                        ++insideChecked;
                        if (covered) CHECK_NEAR(r.bottomAt(px, py), 10.0, 0.05);
                    } else {
                        ++outsideChecked;
                    }
                }
            }
            CHECK(insideChecked > 20);
            CHECK(outsideChecked > 20);
        }
    }

    // ---- 球头刀 3 轴直线:起/终点球冠必须是球面(不能是锥面) ----
    {
        const ToolProfile profile = makeBallEndProfile(6.0, 20.0);
        const ToolPose a = makeToolPose({0, 0, 0}, {0, 0, 1});
        const ToolPose b = makeToolPose({10, 0, 0}, {0, 0, 1});
        const ToolPoseSet set =
            ToolPoseInterpolator::interpolate(a, b, InterpolationConfig{1.0, 0.05});

        const SweptVolumeMesh sv =
            SweptVolumeBuilder(SweptVolumeConfig{}).build(profile, set.poses);
        CHECK(!sv.fallbackRecommended);
        if (!sv.fallbackRecommended) {
            // X 向射线的区间 = [-sqrt(R²-d²), 10+sqrt(R²-d²)],d 为射线到刀轴
            // 直线的垂距(R=3,球心位于该直线 z=+3 处)。球冠若被直纹成锥面,
            // 入点会明显偏浅。
            constexpr double kR = 3.0;
            DexelGrid g;
            g.configure(1, 13, 0.0, -6.0, 1.0, 1.0); // X 向:u=Y, v=Z
            SweptMeshDepthSampler sampler(tol);
            const SweepDepthResult r =
                sampler.sample(DexelAxis::X, g, sv.mesh.boundingBox(), sv.mesh);

            int checked = 0;
            for (int py = 0; py < r.height; ++py) {
                const double z = r.vMin + static_cast<double>(r.v0 + py) * r.dv;
                if (z > kR + 1e-9) continue; // z>球心:入点来自柱面,不是球冠
                const double d = std::fabs(z - kR); // y = 0
                if (d > kR - 0.3) continue;         // 球冠边缘不判(折线/边界)
                const double expected = -std::sqrt(kR * kR - d * d);
                for (int px = 0; px < r.width; ++px) {
                    if (!r.hasCoverage(px, py)) continue;
                    const DexelIntervals& iv = r.intervalsAt(px, py);
                    if (iv.empty()) continue;
                    const double err = std::fabs(iv.front().begin - expected);
                    CHECK(err <= 0.02);
                    ++checked;
                }
            }
            CHECK(checked >= 3);
        }
    }

    // ---- 近水平刀轴:封闭顶面后,穿过顶面的 Z 向射线不再漏切 ----
    {
        constexpr double kPi2 = 3.14159265358979323846;
        constexpr double kTheta = 73.467 * kPi2 / 180.0;
        const ToolProfile profile = makeFlatEndProfile(6.0, 20.0); // R=3, L=20
        const Vec3 axis{std::sin(kTheta), 0.0, std::cos(kTheta)};
        const ToolPose a = makeToolPose({0.0, -1.0, 0.0}, axis);
        const ToolPose b = makeToolPose({0.0, 1.0, 0.0}, axis);
        const ToolPoseSet set =
            ToolPoseInterpolator::interpolate(a, b, InterpolationConfig{1.0, 0.05});
        SweptVolumeConfig cfg;
        cfg.chordTolerance = 0.005;
        cfg.capTop = true;
        const SweptVolumeMesh sv = SweptVolumeBuilder(cfg).build(profile, set.poses);
        CHECK(!sv.fallbackRecommended);
        if (!sv.fallbackRecommended) {
            CHECK(sv.closed);
            // 刀具顶面中心 world x = L*sin(theta); 该射线从侧壁进入、从顶面穿出。
            const double topX = 20.0 * std::sin(kTheta);
            const double topZ = 20.0 * std::cos(kTheta);
            DexelGrid g;
            g.configure(201, 3, 14.0, -0.5, 0.05, 0.5);
            SweptMeshDepthSampler sampler(tol);
            const SweepDepthResult r =
                sampler.sample(DexelAxis::Z, g, sv.mesh.boundingBox(), sv.mesh);
            bool found = false;
            for (int py = 0; py < r.height && !found; ++py) {
                for (int px = 0; px < r.width && !found; ++px) {
                    const double x = r.uMin + (r.u0 + px) * r.du;
                    const double y = r.vMin + (r.v0 + py) * r.dv;
                    if (std::fabs(x - topX) > 0.1 || std::fabs(y) > 0.3) continue;
                    found = true;
                    CHECK(r.hasCoverage(px, py));
                    if (r.hasCoverage(px, py)) {
                        const DexelIntervals& iv = r.intervalsAt(px, py);
                        CHECK(!iv.empty());
                        if (!iv.empty()) {
                            // 近似区间:侧壁入点 topZ - R/sinθ 到顶面出点 topZ。
                            CHECK(iv.back().end > topZ - 1.2);
                            CHECK(iv.back().end < topZ + 0.3);
                            CHECK(iv.back().begin < topZ - 1.8);
                        }
                    }
                }
            }
            CHECK(found);
        }
    }

    // ---- 弦高容差:更细的 chordTolerance 应把球冠误差压得更小 ----
    {
        const ToolProfile profile = makeBallEndProfile(6.0, 20.0);
        const ToolPose a = makeToolPose({0, 0, 0}, {0, 0, 1});
        const ToolPose b = makeToolPose({10, 0, 0}, {0, 0, 1});
        const ToolPoseSet set =
            ToolPoseInterpolator::interpolate(a, b, InterpolationConfig{1.0, 0.05});
        constexpr double kR = 3.0;
        auto maxCapError = [&](double chordTol) {
            SweptVolumeConfig cfg;
            cfg.chordTolerance = chordTol;
            const SweptVolumeMesh sv =
                SweptVolumeBuilder(cfg).build(profile, set.poses);
            if (sv.fallbackRecommended) return 1.0;
            DexelGrid g;
            g.configure(1, 13, 0.0, -6.0, 1.0, 1.0);
            SweptMeshDepthSampler sampler(tol);
            const SweepDepthResult r =
                sampler.sample(DexelAxis::X, g, sv.mesh.boundingBox(), sv.mesh);
            double worst = 0.0;
            for (int py = 0; py < r.height; ++py) {
                const double z = r.vMin + static_cast<double>(r.v0 + py) * r.dv;
                if (z > kR + 1e-9) continue;
                const double d = std::fabs(z - kR);
                if (d > kR - 0.3) continue;
                if (!r.hasCoverage(0, py)) continue;
                const DexelIntervals& iv = r.intervalsAt(0, py);
                if (iv.empty()) continue;
                const double expected = -std::sqrt(kR * kR - d * d);
                worst = std::max(worst, std::fabs(iv.front().begin - expected));
            }
            return worst;
        };
        const double coarse = maxCapError(0.05);
        const double fine = maxCapError(0.002);
        std::printf("ball cap error: chordTol 0.05 -> %.4f, 0.002 -> %.4f\n", coarse,
                    fine);
        CHECK(coarse <= 0.06);
        CHECK(fine <= 0.01);
        CHECK(fine <= coarse + 1e-6);
    }

    return camx::test::reportAndExit();
}
