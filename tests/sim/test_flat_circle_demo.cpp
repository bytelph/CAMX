// 三轴整圆铣削（两层分层，Z-MAP 高度场）集成测试。
// 场景：100×60×20 毛坯，Φ6 平底刀沿中心 (50,30)、半径 15 走两层：
//   z=18（第一层，切深 2 mm）→ 起点竖直下刀到 z=16 → 第二层整圈（总切深 4 mm）。

#include "Sim/Demo/three_axis_demo.h"
#include "Sim/Surface/surface_mesh.h"
#include "Sim/ZMap/zmap_model.h"
#include "Sim/ZMap/zmap_surface.h"
#include "Sim/ZMap/zmap_sweep.h"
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

Probe probeZ(const ZMapModel& model, double x, double y) {
    double h = 0.0;
    if (!model.sampleHeight(x, y, h)) return {};
    return {true, h};
}

} // namespace

int main() {
    using namespace camx::sim;

    constexpr double kStep = 0.5;
    constexpr double kCx = 50.0, kCy = 30.0;
    constexpr double kPathR = 15.0;
    constexpr double kLayer1Z = 18.0, kLayer2Z = 16.0, kTopZ = 20.0;
    constexpr int kPerLayer = 48;
    constexpr int kSegments = 2 * kPerLayer + 1;
    constexpr double kPi = 3.14159265358979323846;

    FlatCircleDemo demo = buildFlatCircleDemo(kStep, kPerLayer);

    CHECK(demo.op.tool == DemoOperation::ToolKind::FlatEndMill);
    CHECK(demo.segmentsPerLayer == kPerLayer);
    CHECK(demo.op.poses.size() == static_cast<std::size_t>(2 * kPerLayer + 2));
    for (std::size_t idx = 0; idx < demo.op.poses.size(); ++idx) {
        const ToolPose& p = demo.op.poses[idx];
        CHECK_NEAR(std::hypot(p.tipPosition.x - kCx, p.tipPosition.y - kCy), kPathR, 1e-9);
        const double expectZ =
            idx <= static_cast<std::size_t>(kPerLayer) ? kLayer1Z : kLayer2Z;
        CHECK_NEAR(p.tipPosition.z, expectZ, 1e-9);
        CHECK_NEAR(p.toolAxis.x, 0.0, 1e-9);
        CHECK_NEAR(p.toolAxis.y, 0.0, 1e-9);
        CHECK_NEAR(p.toolAxis.z, 1.0, 1e-9);
    }
    // 第一层终点与第二层起点同 XY，构成竖直下刀
    {
        const ToolPose& a = demo.op.poses[static_cast<std::size_t>(kPerLayer)];
        const ToolPose& b = demo.op.poses[static_cast<std::size_t>(kPerLayer) + 1];
        CHECK_NEAR(a.tipPosition.x, b.tipPosition.x, 1e-9);
        CHECK_NEAR(a.tipPosition.y, b.tipPosition.y, 1e-9);
        CHECK_NEAR(a.tipPosition.z, kLayer1Z, 1e-9);
        CHECK_NEAR(b.tipPosition.z, kLayer2Z, 1e-9);
    }
    CHECK_NEAR(demo.op.poses.front().tipPosition.x, kCx + kPathR, 1e-9);
    CHECK_NEAR(demo.op.poses.front().tipPosition.y, kCy, 1e-9);
    CHECK_NEAR(demo.op.poses.back().tipPosition.x, kCx + kPathR, 1e-9);
    CHECK_NEAR(demo.op.poses.back().tipPosition.y, kCy, 1e-9);

    // ---- 第一层单独切削后槽底为 z=18 ----
    {
        ZMapModel layer1Stock = makeBoxZMapStock(100.0, 60.0, 20.0, kStep);
        ZMapSweepProcessor proc1;
        std::uint64_t sid = 0;
        for (std::size_t i = 0; i < static_cast<std::size_t>(kPerLayer); ++i) {
            const ZMapSweepResult r =
                proc1.process(layer1Stock, demo.op.profile, demo.op.poses[i],
                              demo.op.poses[i + 1], ++sid);
            CHECK(r.status == ZMapSweepStatus::Applied);
        }
        const Probe p = probeZ(layer1Stock, kCx + kPathR, kCy);
        CHECK(p.hit);
        CHECK_NEAR(p.top, kLayer1Z, 0.06);
    }

    ZMapSweepProcessor proc;
    std::uint64_t segmentId = 0;
    for (std::size_t i = 0; i + 1 < demo.op.poses.size(); ++i) {
        const ZMapSweepResult r =
            proc.process(demo.stock, demo.op.profile, demo.op.poses[i],
                         demo.op.poses[i + 1], ++segmentId);
        CHECK(r.status == ZMapSweepStatus::Applied);
    }
    CHECK(demo.stock.version == static_cast<std::uint64_t>(kSegments));

    // ---- 最终环形槽底：两层后半径 12..18 内 z=16 ----
    for (int k = 0; k < 4; ++k) {
        const double a = 0.5 * kPi * k;
        for (double r : {12.5, 15.0, 17.5}) {
            const Probe p = probeZ(demo.stock, kCx + r * std::cos(a),
                                   kCy + r * std::sin(a));
            CHECK(p.hit);
            CHECK_NEAR(p.top, kLayer2Z, 0.06);
        }
    }

    // ---- 槽宽 = Φ6：刀径外沿 0.5 mm 处（11.5 / 18.5）未切 ----
    for (int k = 0; k < 4; ++k) {
        const double a = 0.5 * kPi * k;
        for (double r : {11.5, 18.5}) {
            const Probe p = probeZ(demo.stock, kCx + r * std::cos(a),
                                   kCy + r * std::sin(a));
            CHECK(p.hit);
            CHECK_NEAR(p.top, kTopZ, 1e-9);
        }
    }

    // ---- 中心岛与外圈未被切 ----
    {
        const Probe center = probeZ(demo.stock, kCx, kCy);
        CHECK(center.hit);
        CHECK_NEAR(center.top, kTopZ, 1e-9);
        const Probe outside = probeZ(demo.stock, kCx + 20.0, kCy);
        CHECK(outside.hit);
        CHECK_NEAR(outside.top, kTopZ, 1e-9);
    }

    // ---- 无扇贝纹：同一半径 8 个角度槽底一致 ----
    {
        double worst = 0.0;
        for (int k = 0; k < 8; ++k) {
            const double a = 0.25 * kPi * k;
            const Probe p = probeZ(demo.stock, kCx + kPathR * std::cos(a),
                                   kCy + kPathR * std::sin(a));
            CHECK(p.hit);
            worst = std::max(worst, std::fabs(p.top - kLayer2Z));
        }
        std::printf("ring r=15: max deviation = %.4f\n", worst);
        CHECK(worst <= 0.06);
    }

    // ---- Z-MAP 表面网格：台阶处生成竖直壁，不能把槽壁画成斜三角锯齿 ----
    {
        const TriMesh mesh = buildZMapSurfaceMesh(demo.stock);
        CHECK(!mesh.triangles.empty());
        std::uint64_t expectedTopBottom = 2ull * 2ull * 200ull * 120ull; // 0.5mm: 200x120 单元
        CHECK(mesh.triangles.size() >= expectedTopBottom);

        std::size_t verticalWalls = 0;
        std::size_t slopedTops = 0;
        for (const auto& t : mesh.triangles) {
            const Vec3& a = mesh.vertices[t[0]];
            const Vec3& b = mesh.vertices[t[1]];
            const Vec3& c = mesh.vertices[t[2]];
            const Vec3 n = (b - a).cross(c - a);
            const double len = n.length();
            if (len <= 1e-12) continue;
            const double nz = std::fabs(n.z / len);
            const double zmin = std::min({a.z, b.z, c.z});
            const double zmax = std::max({a.z, b.z, c.z});
            if (nz < 0.2 && zmax - zmin > 3.5 && zmax - zmin < 6.0) ++verticalWalls;
            if (nz > 0.5 && zmin < kTopZ - 0.1 && zmax > kLayer2Z + 0.1) ++slopedTops;
        }
        CHECK(verticalWalls > 50); // 圆形槽壁应有连续竖直壁
        CHECK(slopedTops == 0);    // 槽壁不得退化为横跨 18..20 的斜三角锯齿
    }

    return camx::test::reportAndExit();
}
