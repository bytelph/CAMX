// 两个分离的闭合盒体放在同一 ToolMesh 中；沿 +Z 的射线应得到两个区间。
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Sweep/sweep_depth_sampler.h"
#include "test_runner.h"

#include <vector>

namespace {
using namespace camx::sim;

void addQuad(TriMesh& m, const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) {
    const std::uint32_t i = static_cast<std::uint32_t>(m.vertices.size());
    m.vertices.insert(m.vertices.end(), {a, b, c, d});
    m.triangles.push_back({i, i + 1, i + 2});
    m.triangles.push_back({i, i + 2, i + 3});
}

// 外向绕序的轴对齐盒体。
void addBox(TriMesh& m, const Vec3& lo, const Vec3& hi) {
    const Vec3 p000{lo.x, lo.y, lo.z}, p100{hi.x, lo.y, lo.z};
    const Vec3 p010{lo.x, hi.y, lo.z}, p110{hi.x, hi.y, lo.z};
    const Vec3 p001{lo.x, lo.y, hi.z}, p101{hi.x, lo.y, hi.z};
    const Vec3 p011{lo.x, hi.y, hi.z}, p111{hi.x, hi.y, hi.z};
    addQuad(m, p000, p010, p011, p001); // -X
    addQuad(m, p100, p101, p111, p110); // +X
    addQuad(m, p000, p001, p101, p100); // -Y
    addQuad(m, p010, p110, p111, p011); // +Y
    addQuad(m, p000, p100, p110, p010); // -Z
    addQuad(m, p001, p011, p111, p101); // +Z
}
} // namespace

int main() {
    using namespace camx::sim;
    TriMesh mesh;
    addBox(mesh, {-1, -1, 0}, {1, 1, 1});
    addBox(mesh, {-1, -1, 2}, {1, 1, 3});
    ToolMesh tool;
    tool.mesh = mesh;
    tool.bounds = mesh.boundingBox();
    tool.vertexSegmentId.assign(mesh.vertices.size(), 0);

    const std::vector<ToolPose> poses{makeToolPose({0, 0, 0}, {0, 0, 1})};
    DexelGrid grid;
    grid.configure(3, 3, 0.0, 0.0, 1.0, 1.0);
    const Aabb swept{{-1, -1, 0}, {1, 1, 3}};
    const SweepDepthResult r =
        SweepDepthSampler(GeometryTolerance{}).sample(DexelAxis::Z, grid, swept, tool, poses);

    const DexelIntervals& iv = r.intervalsAt(0, 0);
    CHECK(iv.size() == 2);
    CHECK_NEAR(iv[0].begin, 0.0, 1e-9);
    CHECK_NEAR(iv[0].end, 1.0, 1e-9);
    CHECK_NEAR(iv[1].begin, 2.0, 1e-9);
    CHECK_NEAR(iv[1].end, 3.0, 1e-9);
    CHECK(!r.hasCoverage(2, 2));

    const DexelGrid sweepGrid = r.toSweepGrid(grid, GeometryTolerance{});
    CHECK(sweepGrid.ray(0, 0).size() == 2);

    // 不闭合网格：删除 +Z 顶面后，本应配对的离开缺失，必须只产生 warning，不猜测区间。
    TriMesh open;
    addBox(open, {-1, -1, 0}, {1, 1, 1});
    open.triangles.resize(open.triangles.size() - 2);
    ToolMesh openTool;
    openTool.mesh = open;
    openTool.bounds = open.boundingBox();
    const SweepDepthResult ro =
        SweepDepthSampler(GeometryTolerance{}).sample(DexelAxis::Z, grid, swept, openTool, poses);
    CHECK(!ro.warnings.empty());
    return camx::test::reportAndExit();
}
