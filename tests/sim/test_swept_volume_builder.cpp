// 基于高斯映射的连续扫掠体构建测试(论文 2.2/2.3)。
//
// 验证:
//   - 球头刀 3 轴直线 / 5 轴倾斜;
//   - 平底刀、环形刀 3 轴直线(底面全切向,Z 向速度 0 与非 0);
// 检查网格非空、无退化/非流形、AABB 覆盖刀具运动范围。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/NC/tool_pose_interpolator.h"
#include "Sim/Sweep/swept_volume_builder.h"
#include "Sim/Surface/surface_mesh.h"
#include "Sim/Tool/tool_factory.h"
#include "test_runner.h"

#include <cmath>
#include <cstdio>
#include <vector>

namespace {

using namespace camx::sim;

SweptVolumeMesh buildSwept(const ToolProfile& profile, const ToolPose& a,
                           const ToolPose& b) {
    const ToolPoseSet set = ToolPoseInterpolator::interpolate(
        a, b, InterpolationConfig{1.0, 0.05});
    return SweptVolumeBuilder(SweptVolumeConfig{}).build(profile, set.poses); // 生产默认 8/48
}

void checkMesh(const SweptVolumeMesh& sv, const Aabb& expected) {
    CHECK(!sv.fallbackRecommended);
    if (sv.fallbackRecommended) {
        std::printf("fallback: %s\n", sv.fallbackReason.c_str());
        return;
    }
    CHECK(!sv.mesh.vertices.empty());
    CHECK(!sv.mesh.triangles.empty());

    SurfaceMesh sm;
    sm.positions = sv.mesh.vertices;
    sm.triangles = sv.mesh.triangles;
    sm.updateBounds();
    const MeshValidationReport report = validateMesh(sm, GeometryTolerance{});
    CHECK(report.degenerateTriangles == 0);
    CHECK(report.nonManifoldEdges == 0);
    CHECK(report.duplicateFaces == 0);

    // 网格应覆盖刀具运动范围(弧采样是折线近似,允许一个方位步长的误差)。
    constexpr double kBoundTol = 0.6;
    CHECK(sm.bounds.min.x <= expected.min.x + kBoundTol);
    CHECK(sm.bounds.max.x >= expected.max.x - kBoundTol);
    CHECK(sm.bounds.min.z <= expected.min.z + kBoundTol);
    CHECK(sm.bounds.max.z >= expected.max.z - kBoundTol);
}

} // namespace

int main() {
    using namespace camx::sim;

    const ToolProfile ball = makeBallEndProfile(6.0, 20.0);

    // 同一线程反复命中模板，再改变刀轴、半径和采样数，逐项对照无缓存路径。
    {
        SweptVolumeConfig cfg;
        cfg.capTop = true;
        const auto compare = [&](const ToolProfile& profile, const std::vector<ToolPose>& poses) {
            cfg.reuseBallTemplate = false;
            const auto ref = SweptVolumeBuilder(cfg).build(profile, poses);
            cfg.reuseBallTemplate = true;
            const auto fast = SweptVolumeBuilder(cfg).build(profile, poses);
            CHECK(ref.closed == fast.closed);
            CHECK(ref.fallbackRecommended == fast.fallbackRecommended);
            CHECK(ref.fallbackReason == fast.fallbackReason);
            CHECK(ref.warnings == fast.warnings);
            CHECK(ref.mesh.triangles == fast.mesh.triangles);
            CHECK(ref.mesh.vertices.size() == fast.mesh.vertices.size());
            if (ref.mesh.vertices.size() != fast.mesh.vertices.size()) return;
            for (std::size_t i = 0; i < ref.mesh.vertices.size(); ++i) {
                const auto& a = ref.mesh.vertices[i];
                const auto& b = fast.mesh.vertices[i];
                CHECK(a.x == b.x && a.y == b.y && a.z == b.z);
            }
        };
        const auto large = makeBallEndProfile(12.0, 50.0);
        for (int j = 0; j < 4; ++j) {
            const double x = j * 0.125;
            const Vec3 axis{0.2, 0.3, 0.9327379053};
            const auto a = makeToolPose({x, 0, 0}, axis);
            const auto b = makeToolPose({x + 0.125, 0, 0}, axis);
            compare(large, {a, b});
            compare(large, {a, b});
            compare(ball, {a, b, makeToolPose({x + 0.25, 0.1, 0.03}, {0.21, 0.28, 0.94})});
            compare(ball, {a, a});
            cfg.angularSubdiv += 3;
        }
    }

    // ---- 3 轴直线:球头刀沿 +X 平移 ----
    {
        const ToolPose a = makeToolPose({0, 0, 0}, {0, 0, 1});
        const ToolPose b = makeToolPose({10, 0, 0}, {0, 0, 1});
        const SweptVolumeMesh sv = buildSwept(ball, a, b);
        // 球头半径 3、刀长 20:扫掠体覆盖 x∈[-3,13], z∈[0,20]。
        checkMesh(sv, Aabb{{-3.0, -3.0, 0.0}, {13.0, 3.0, 20.0}});
    }

    // ---- 5 轴倾斜:球头刀平移 + 刀轴转动 ----
    {
        const ToolPose a = makeToolPose({0, 0, 0}, {0, 0, 1});
        const ToolPose b = makeToolPose({10, 4, 2}, {0.2, 0.3, 0.9327379053});
        const SweptVolumeMesh sv = buildSwept(ball, a, b);
        checkMesh(sv, Aabb{{-3.5, -3.5, 0.0}, {17.0, 13.0, 21.0}});
    }

    // ---- 3 轴直线:平底刀沿 +X 平移(底面全切向,论文 2.2.2 ①) ----
    {
        const ToolProfile flat = makeFlatEndProfile(6.0, 20.0);
        const ToolPose a = makeToolPose({0, 0, 0}, {0, 0, 1});
        const ToolPose b = makeToolPose({10, 0, 0}, {0, 0, 1});
        const SweptVolumeMesh sv = buildSwept(flat, a, b);
        // 底面扫描轮廓 = 半径 3 的圆沿 [0,10] 平移(胶囊形)。
        checkMesh(sv, Aabb{{-3.0, -3.0, 0.0}, {13.0, 3.0, 20.0}});
        if (!sv.fallbackRecommended) {
            const Aabb bb = sv.mesh.boundingBox();
            CHECK_NEAR(bb.min.z, 0.0, 1e-6); // 底面在刀具底平面
            // 顶部面被有意省略 → 只有顶部开放。
            CHECK(!sv.closed);
        }
    }

    // ---- 顶面封口选项:近水平刀轴(约 73.5°)平底刀扫掠体闭合、无开放边 ----
    {
        const ToolProfile flat = makeFlatEndProfile(6.0, 20.0);
        constexpr double theta = 73.467 * 3.14159265358979323846 / 180.0;
        const Vec3 axis{std::sin(theta), 0.0, std::cos(theta)};
        const ToolPose a = makeToolPose({0.0, -1.0, 0.0}, axis);
        const ToolPose b = makeToolPose({0.0, 1.0, 0.0}, axis);
        SweptVolumeConfig cfg;
        cfg.capTop = true;
        const ToolPoseSet set = ToolPoseInterpolator::interpolate(
            a, b, InterpolationConfig{1.0, 0.05});
        const SweptVolumeMesh sv = SweptVolumeBuilder(cfg).build(flat, set.poses);
        CHECK(!sv.fallbackRecommended);
        if (!sv.fallbackRecommended) {
            CHECK(sv.closed);
            SurfaceMesh sm;
            sm.positions = sv.mesh.vertices;
            sm.triangles = sv.mesh.triangles;
            sm.updateBounds();
            const MeshValidationReport report = validateMesh(sm, GeometryTolerance{});
            CHECK(report.openEdges == 0);
            CHECK(report.nonManifoldEdges == 0);
            CHECK(report.degenerateTriangles == 0);
        }
    }

    // ---- 3 轴直线:平底刀斜向下运动(Z 向速度 > 0) ----
    {
        const ToolProfile flat = makeFlatEndProfile(6.0, 20.0);
        const ToolPose a = makeToolPose({0, 0, 2}, {0, 0, 1});
        const ToolPose b = makeToolPose({10, 0, 0}, {0, 0, 1});
        const SweptVolumeMesh sv = buildSwept(flat, a, b);
        checkMesh(sv, Aabb{{-3.0, -3.0, 0.0}, {13.0, 3.0, 22.0}});
    }

    // ---- 3 轴直线:环形刀沿 +X 平移 ----
    {
        const ToolProfile bull = makeCornerRadiusProfile(6.0, 1.0, 20.0);
        const ToolPose a = makeToolPose({0, 0, 0}, {0, 0, 1});
        const ToolPose b = makeToolPose({10, 0, 0}, {0, 0, 1});
        const SweptVolumeMesh sv = buildSwept(bull, a, b);
        checkMesh(sv, Aabb{{-3.0, -3.0, 0.0}, {13.0, 3.0, 20.0}});
    }

    // ---- 3 轴直线:环形刀斜向下运动 → 角域不匹配,必须安全回退离散 ----
    {
        const ToolProfile bull = makeCornerRadiusProfile(6.0, 1.0, 20.0);
        const ToolPose a = makeToolPose({0, 0, 2}, {0, 0, 1});
        const ToolPose b = makeToolPose({10, 0, 0}, {0, 0, 1});
        const SweptVolumeMesh sv = buildSwept(bull, a, b);
        CHECK(sv.fallbackRecommended);
        CHECK(sv.fallbackReason.find("round bottom edge") != std::string::npos);
    }

    // ---- 3 轴圆弧轨迹:平底刀沿半径 20 的圆弧(跨 90° 速度方向) ----
    {
        const ToolProfile flat = makeFlatEndProfile(6.0, 20.0);
        constexpr double kPi = 3.14159265358979323846;
        auto arcPoses = [&](double a0, double a1, int steps, double z) {
            std::vector<ToolPose> poses;
            for (int k = 0; k <= steps; ++k) {
                const double a = a0 + (a1 - a0) * static_cast<double>(k) / steps;
                poses.push_back(makeToolPose(
                    {20.0 * std::cos(a), 20.0 * std::sin(a), z}, {0, 0, 1}));
            }
            return poses;
        };
        // (a) -45°…+45°:速度方向跨过 +90°(分支编号易翻转)
        {
            const SweptVolumeMesh sv =
                SweptVolumeBuilder(SweptVolumeConfig{}).build(flat, arcPoses(-0.25 * kPi, 0.25 * kPi, 24, 10.0));
            CHECK(!sv.fallbackRecommended);
            if (!sv.fallbackRecommended) {
                SurfaceMesh sm;
                sm.positions = sv.mesh.vertices;
                sm.triangles = sv.mesh.triangles;
                sm.updateBounds();
                const MeshValidationReport report = validateMesh(sm, GeometryTolerance{});
                CHECK(report.degenerateTriangles == 0);
                CHECK(report.nonManifoldEdges == 0);
                CHECK(report.duplicateFaces == 0);
            }
        }
        // (b) 整圆(论文图 2-15(d)),曲率半径 20 >> 刀半径 3
        {
            auto poses = arcPoses(0.0, 2.0 * kPi, 72, 10.0);
            poses.pop_back(); // 整圆:末点与首点重合,去掉重复位姿
            const SweptVolumeMesh sv =
                SweptVolumeBuilder(SweptVolumeConfig{}).build(flat, poses);
            CHECK(!sv.fallbackRecommended);
            if (!sv.fallbackRecommended) {
                SurfaceMesh sm;
                sm.positions = sv.mesh.vertices;
                sm.triangles = sv.mesh.triangles;
                sm.updateBounds();
                const MeshValidationReport report = validateMesh(sm, GeometryTolerance{});
                CHECK(report.degenerateTriangles == 0);
                CHECK(report.nonManifoldEdges == 0);
            }
        }
        // (c) 曲率半径 1 < 刀半径 3:自相交,必须回退(论文 2.2.2 ②)
        {
            std::vector<ToolPose> poses;
            for (int k = 0; k <= 16; ++k) {
                const double a = 0.5 * kPi * static_cast<double>(k) / 16.0;
                poses.push_back(
                    makeToolPose({std::cos(a), std::sin(a), 10.0}, {0, 0, 1}));
            }
            const SweptVolumeMesh sv =
                SweptVolumeBuilder(SweptVolumeConfig{}).build(flat, poses);
            CHECK(sv.fallbackRecommended);
            CHECK(sv.fallbackReason.find("folds back") != std::string::npos);
        }
    }

    // ---- 急转向(自相交):必须回退离散而不是产生错误网格 ----
    {
        const ToolProfile flat = makeFlatEndProfile(6.0, 20.0);
        std::vector<ToolPose> poses;
        for (int k = 0; k <= 5; ++k) {
            poses.push_back(makeToolPose({static_cast<double>(k), 0.0, 0.0}, {0, 0, 1}));
        }
        for (int k = 5; k >= 0; --k) {
            poses.push_back(makeToolPose({static_cast<double>(k), 0.0, 0.0}, {0, 0, 1}));
        }
        SweptVolumeConfig cfg;
        const SweptVolumeMesh sv = SweptVolumeBuilder(cfg).build(flat, poses);
        CHECK(sv.fallbackRecommended);
    }


    // ---- 单一位姿无法构成扫掠体 ----
    {
        SweptVolumeConfig cfg;
        const SweptVolumeMesh sv =
            SweptVolumeBuilder(cfg).build(ball, {makeToolPose({0, 0, 0}, {0, 0, 1})});
        CHECK(sv.fallbackRecommended);
        CHECK(sv.mesh.triangles.empty());
    }

    return camx::test::reportAndExit();
}
