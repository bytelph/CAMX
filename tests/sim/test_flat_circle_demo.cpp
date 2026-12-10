// 三轴整圆铣削(平底刀)集成测试。
// 场景:100×60×20 毛坯,Φ6 平底刀沿圆心 (50,30)、半径 15 的整圆走一圈,
// 刀尖 z=18(切深 2 mm),刀轴 +Z,48 段。
// 验证:闭圆位姿、逐段 Applied、环形槽底 z=18、中心岛/外圈保持 z=20、无扇贝纹。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Demo/three_axis_demo.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Pipeline/motion_segment_processor.h"
#include "Sim/Surface/dexel_surface_reconstructor.h"
#include "Sim/Surface/surface_mesh.h"
#include "Sim/Tool/tool_mesh.h"
#include "test_runner.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace {

using namespace camx::sim;

struct Probe {
    bool hit = false;
    double top = 0.0;
};

Probe probeZ(const DexelGrid& grid, double x, double y) {
    if (grid.du <= 0.0 || grid.dv <= 0.0) return {};
    const int u = static_cast<int>(std::lround((x - grid.uMin) / grid.du));
    const int v = static_cast<int>(std::lround((y - grid.vMin) / grid.dv));
    if (!grid.inRange(u, v)) return {};
    const DexelIntervals& ray = grid.ray(u, v);
    if (ray.empty()) return {};
    return {true, ray.back().end};
}

} // namespace

int main() {
    using namespace camx::sim;

    constexpr double kStep = 0.5;
    constexpr double kCx = 50.0, kCy = 30.0;
    constexpr double kPathR = 15.0, kCutZ = 18.0, kTopZ = 20.0;
    constexpr int kSegments = 48;
    constexpr double kPi = 3.14159265358979323846;

    FlatCircleDemo demo = buildFlatCircleDemo(kStep, kSegments);

    // ---- 场景与位姿:48 段 => 49 点,全部在圆上、z=18、刀轴 +Z ----
    CHECK(demo.op.tool == DemoOperation::ToolKind::FlatEndMill);
    CHECK(demo.op.poses.size() == static_cast<std::size_t>(kSegments) + 1);
    for (const ToolPose& p : demo.op.poses) {
        CHECK_NEAR(std::hypot(p.tipPosition.x - kCx, p.tipPosition.y - kCy), kPathR, 1e-9);
        CHECK_NEAR(p.tipPosition.z, kCutZ, 1e-9);
        CHECK_NEAR(p.toolAxis.x, 0.0, 1e-9);
        CHECK_NEAR(p.toolAxis.y, 0.0, 1e-9);
        CHECK_NEAR(p.toolAxis.z, 1.0, 1e-9);
    }
    CHECK_NEAR(demo.op.poses.front().tipPosition.x, kCx + kPathR, 1e-9); // (65,30)
    CHECK_NEAR(demo.op.poses.front().tipPosition.y, kCy, 1e-9);
    CHECK_NEAR(demo.op.poses.back().tipPosition.x, kCx + kPathR, 1e-9);  // 闭合圆
    CHECK_NEAR(demo.op.poses.back().tipPosition.y, kCy, 1e-9);

    // ---- 逐段切削:全部 Applied,走连续扫掠 ----
    MotionSegmentOptions opts;
    opts.useGpu = false;
    opts.sweepGeometry = SweepGeometry::Continuous;
    MotionSegmentProcessor proc(GeometryTolerance{}, opts);

    const ToolMesh tool = revolveProfileWithTolerance(demo.op.profile, 0.005);

    // ---- 刀具半径 = 3(Φ6):槽宽必须等于刀径 ----
    {
        double maxR = 0.0;
        for (const Vec3& v : tool.mesh.vertices)
            maxR = std::max(maxR, std::hypot(v.x, v.y));
        CHECK_NEAR(maxR, 3.0, 1e-6);
    }
    std::uint64_t segmentId = 0;
    for (std::size_t i = 0; i + 1 < demo.op.poses.size(); ++i) {
        const MotionSegmentResult r =
            proc.process(demo.stock, demo.op.profile, tool, demo.op.poses[i],
                         demo.op.poses[i + 1], ++segmentId);
        CHECK(r.status == MotionSegmentStatus::Applied);
        CHECK(r.stats.continuous[0] && r.stats.continuous[1] && r.stats.continuous[2]);
    }
    CHECK(demo.stock.version == static_cast<std::uint64_t>(kSegments));

    // ---- 环形槽底:半径 12..18 内 z=18 ----
    for (int k = 0; k < 4; ++k) {
        const double a = 0.5 * kPi * k;
        for (double r : {12.5, 15.0, 17.5}) {
            const Probe p = probeZ(demo.stock.zGrid, kCx + r * std::cos(a),
                                   kCy + r * std::sin(a));
            CHECK(p.hit);
            CHECK_NEAR(p.top, kCutZ, 0.06);
        }
    }

    // ---- 槽宽 = Φ6:刀径外沿 0.5 mm 处(11.5 / 18.5)未切,顶面保持 z=20 ----
    for (int k = 0; k < 4; ++k) {
        const double a = 0.5 * kPi * k;
        for (double r : {11.5, 18.5}) {
            const Probe p = probeZ(demo.stock.zGrid, kCx + r * std::cos(a),
                                   kCy + r * std::sin(a));
            CHECK(p.hit);
            CHECK_NEAR(p.top, kTopZ, 1e-9);
        }
    }

    // ---- 中心岛与外圈未被切 ----
    {
        const Probe center = probeZ(demo.stock.zGrid, kCx, kCy);
        CHECK(center.hit);
        CHECK_NEAR(center.top, kTopZ, 1e-9);
        const Probe outside = probeZ(demo.stock.zGrid, kCx + 20.0, kCy);
        CHECK(outside.hit);
        CHECK_NEAR(outside.top, kTopZ, 1e-9);
    }

    // ---- 无扇贝纹:同一半径 8 个角度槽底一致 ----
    {
        double worst = 0.0;
        for (int k = 0; k < 8; ++k) {
            const double a = 0.25 * kPi * k;
            const Probe p = probeZ(demo.stock.zGrid, kCx + kPathR * std::cos(a),
                                   kCy + kPathR * std::sin(a));
            CHECK(p.hit);
            worst = std::max(worst, std::fabs(p.top - kCutZ));
        }
        std::printf("ring r=15: max deviation = %.4f\n", worst);
        CHECK(worst <= 0.06);
    }

    // ---- 1.0 mm 粗网格回归:混合单元不得把 z=20 上表面与 z=18 槽底连成斜 quad ----
    // 外圈 r=18 与网格线 x=68 相交,cells [67,68]×[29,30] 是 2+2(或 3+1)混合单元。
    // 旧判据 matchEps = 2.0 × 1.0 = 2.0 恰好等于台阶深度,会把四角并成一簇。
    {
        FlatCircleDemo coarse = buildFlatCircleDemo(1.0, kSegments);
        MotionSegmentProcessor coarseProc(GeometryTolerance{}, opts);
        std::uint64_t coarseId = 0;
        for (std::size_t i = 0; i + 1 < coarse.op.poses.size(); ++i) {
            const MotionSegmentResult r =
                coarseProc.process(coarse.stock, coarse.op.profile, tool,
                                   coarse.op.poses[i], coarse.op.poses[i + 1], ++coarseId);
            CHECK(r.status == MotionSegmentStatus::Applied);
        }

        SurfaceReconstructionConfig capCfg; // 显式走四棱柱 cap 基线
        capCfg.extraction = SurfaceExtractionMode::PillarCaps;
        const DexelSurfaceReconstructor rec(GeometryTolerance{}, capCfg);
        const Aabb clip{{66.5, 28.5, 17.0}, {68.5, 30.5, 21.0}};
        const ReconstructionResult rr = rec.reconstruct(coarse.stock, &clip);
        std::size_t bridging = 0;
        for (std::size_t i = 0; i < rr.mesh.triangles.size(); ++i) {
            const auto& t = rr.mesh.triangles[i];
            const Vec3 &a = rr.mesh.positions[t[0]], &b = rr.mesh.positions[t[1]],
                       &c = rr.mesh.positions[t[2]];
            const double zmin = std::min({a.z, b.z, c.z});
            const double zmax = std::max({a.z, b.z, c.z});
            if (zmax - zmin > 1.75 && std::fabs(rr.mesh.faceNormals[i].z) > 0.3) ++bridging;
        }
        CHECK(bridging == 0);

        // 统一边界拓扑路径(算法文档 V1.0):同一个粗网格切片不得把 20/18 连成斜坡,
        // 也不得产生非流形/重复面。
        SurfaceReconstructionConfig unifiedCfg;
        unifiedCfg.extraction = SurfaceExtractionMode::UnifiedBoundaryLoop;
        const DexelSurfaceReconstructor unifiedRec(GeometryTolerance{}, unifiedCfg);
        const ReconstructionResult ur = unifiedRec.reconstruct(coarse.stock, &clip);
        const MeshValidationReport urep = validateMesh(ur.mesh, GeometryTolerance{});
        std::size_t uBridging = 0;
        for (std::size_t i = 0; i < ur.mesh.triangles.size(); ++i) {
            const auto& t = ur.mesh.triangles[i];
            const Vec3 &a = ur.mesh.positions[t[0]], &b = ur.mesh.positions[t[1]],
                       &c = ur.mesh.positions[t[2]];
            const double zmin = std::min({a.z, b.z, c.z});
            const double zmax = std::max({a.z, b.z, c.z});
            if (zmin < 18.9 && zmax > 19.1 && std::fabs(ur.mesh.faceNormals[i].z) > 0.3)
                ++uBridging;
        }
        CHECK(!ur.mesh.triangles.empty());
        CHECK(uBridging == 0);
        CHECK(urep.nonManifoldEdges == 0);
        CHECK(urep.duplicateFaces == 0);
    }

    return camx::test::reportAndExit();
}
