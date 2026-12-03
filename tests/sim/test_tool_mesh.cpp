// Phase 2 单元测试:回转刀具表面网格(技术方案 §6.2)。
// 覆盖:顶点/三角形计数、AABB、无退化三角形、每三角形携带 segmentId。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Tool/revolved_profile.h"
#include "Sim/Tool/tool_factory.h"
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

    return camx::test::reportAndExit();
}
