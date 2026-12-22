// Phase 2 单元测试:回转刀具表面网格(技术方案 §6.2)。
// 覆盖:顶点/三角形计数、AABB、无退化三角形、每三角形携带 segmentId。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Tool/revolved_profile.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_display_mesh.h"
#include "Sim/Tool/tool_mesh.h"
#include "test_runner.h"

#include <cmath>

namespace {

using camx::sim::ToolMesh;
using camx::sim::TriMesh;
using camx::sim::Vec3;

double triArea(const TriMesh& m, const std::array<std::uint32_t, 3>& t) {
    const Vec3 a = m.vertices[t[0]];
    const Vec3 b = m.vertices[t[1]];
    const Vec3 c = m.vertices[t[2]];
    return 0.5 * (b - a).cross(c - a).length();
}

bool noDegenerate(const TriMesh& m, double minArea) {
    for (const auto& t : m.triangles) {
        if (triArea(m, t) < minArea) return false;
    }
    return true;
}

} // namespace

int main() {
    using namespace camx::sim;

    // ---- 平底刀 D=10, L=20 ----
    {
        const ToolProfile p = makeFlatEndProfile(10.0, 20.0);
        const ToolMesh m = revolveProfile(p, 32, 8);
        CHECK(m.mesh.vertices.size() == 4u * 32u); // 4 母线点 × 32 角向
        CHECK(!m.mesh.triangles.empty());
        CHECK(m.vertexSegmentId.size() == m.mesh.vertices.size());

        // AABB:r ∈ [-5,5], z ∈ [0,20]
        CHECK(std::fabs(m.bounds.min.x + 5.0) < 1e-9);
        CHECK(std::fabs(m.bounds.max.x - 5.0) < 1e-9);
        CHECK(std::fabs(m.bounds.min.z - 0.0) < 1e-9);
        CHECK(std::fabs(m.bounds.max.z - 20.0) < 1e-9);

        CHECK(noDegenerate(m.mesh, 1e-9));
    }

    // ---- 球头刀 D=10, L=20:顶点数 = 母线点 × 角向,无退化 ----
    {
        const ToolProfile p = makeBallEndProfile(10.0, 20.0);
        const Generatrix g = buildGeneratrix(p, 8);
        const ToolMesh m = revolveProfile(p, 48, 8);
        CHECK(m.mesh.vertices.size() == g.points.size() * 48u);
        CHECK(m.vertexSegmentId.size() == m.mesh.vertices.size());
        CHECK(noDegenerate(m.mesh, 1e-9));
        CHECK(std::fabs(m.bounds.max.z - 20.0) < 1e-9);
    }

    // ---- 圆角刀 D=10, R=2.5:侧刃半径 5,底平面半径 2.5 ----
    {
        const ToolProfile p = makeCornerRadiusProfile(10.0, 2.5, 20.0);
        const ToolMesh m = revolveProfile(p, 48, 16);
        CHECK(std::fabs(m.bounds.max.x - 5.0) < 1e-9);
        CHECK(noDegenerate(m.mesh, 1e-9));
        // 顶点 segmentId 覆盖 0..3(底面/圆角/侧面/顶面四个母线段)
        std::uint32_t mx = 0;
        for (auto s : m.vertexSegmentId) { CHECK(s <= 3); mx = s > mx ? s : mx; }
        CHECK(mx == 3);
    }

    // ---- 刀具显示网格：切削部分 + 非切削刀杆 + 刀柄 ----
    {
        const ToolProfile p = makeCornerRadiusProfile(6.0, 1.0, 20.0);
        const ToolMesh cutting = revolveProfileWithTolerance(p, 0.01);
        const TriMesh display = buildToolDisplayMesh(cutting.mesh);
        // 原切削部分三角形原样保留
        CHECK(display.triangles.size() > cutting.mesh.triangles.size());
        CHECK(display.vertices.size() > cutting.mesh.vertices.size());
        bool cuttingPreserved = true;
        for (std::size_t i = 0; i < cutting.mesh.triangles.size(); ++i) {
            if (display.triangles[i] != cutting.mesh.triangles[i]) { cuttingPreserved = false; break; }
        }
        CHECK(cuttingPreserved);
        // 刀杆/刀柄向上延伸且刀柄半径大于切削半径
        const Aabb b = display.boundingBox();
        CHECK(b.max.z > cutting.bounds.max.z + 30.0);
        CHECK_NEAR(b.min.z, cutting.bounds.min.z, 1e-9);
        double maxR = 0.0;
        for (const Vec3& v : display.vertices) maxR = std::max(maxR, std::hypot(v.x, v.y));
        CHECK(maxR > 3.0 * 2.0); // 刀柄半径 > 2 * 切削半径（3mm）
        CHECK(noDegenerate(display, 1e-9));
        // 刀杆比切削部分略细（可辨识台阶）
        bool sawShankStep = false;
        for (const Vec3& v : display.vertices) {
            const double r = std::hypot(v.x, v.y);
            const double z = v.z;
            if (z > cutting.bounds.max.z + 1e-6 && std::fabs(r - 0.85 * 3.0) < 0.05)
                sawShankStep = true;
        }
        CHECK(sawShankStep);
        bool shankTopAtAutoLen = false;
        for (const Vec3& v : display.vertices) {
            if (std::fabs(v.z - (cutting.bounds.max.z + 20.0)) < 1e-6 &&
                std::fabs(std::hypot(v.x, v.y) - 0.85 * 3.0) < 0.05)
                shankTopAtAutoLen = true;
        }
        CHECK(shankTopAtAutoLen);
        // 显式 0 刀杆、指定刀柄长度/半径
        const TriMesh noShank = buildToolDisplayMesh(cutting.mesh, 0.0, 10.0, 2.0, 5.0);
        const Aabb b2 = noShank.boundingBox();
        CHECK_NEAR(b2.max.z, cutting.bounds.max.z + 10.0, 1e-9);
        // 刀柄向下覆盖(holderOverlap)会降低最高点
        const TriMesh overlap = buildToolDisplayMesh(cutting.mesh, 10.0, 10.0, 2.0, 5.0, 4.0);
        CHECK_NEAR(overlap.boundingBox().max.z, cutting.bounds.max.z + 16.0, 1e-9);
    }

    return camx::test::reportAndExit();
}
