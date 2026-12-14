// 毛坯显示网格：长方体按 Chunk 裁剪后面积守恒、顶点不出 Chunk。

#include "Sim/Render/stock_display_mesh.h"
#include "test_runner.h"

#include <cmath>
#include <map>

namespace {
using namespace camx::sim;

double triArea(const Vec3& a, const Vec3& b, const Vec3& c) {
    const Vec3 ab = b - a;
    const Vec3 ac = c - a;
    return 0.5 * ab.cross(ac).length();
}

double meshArea(const TriMesh& m) {
    double area = 0.0;
    for (const auto& t : m.triangles)
        area += triArea(m.vertices[t[0]], m.vertices[t[1]], m.vertices[t[2]]);
    return area;
}
} // namespace

int main() {
    using namespace camx::sim;

    const Aabb box{{0, 0, 0}, {20, 10, 10}};
    const TriMesh stock = makeBoxStockMesh(box);
    CHECK(stock.triangles.size() == 12);
    CHECK_NEAR(meshArea(stock), 2.0 * (20 * 10 + 20 * 10 + 10 * 10), 1e-9);

    const auto chunks = buildStockChunkMeshes(stock, Vec3{0, 0, 0}, 10.0);
    CHECK(!chunks.empty());

    double area = 0.0;
    for (const auto& kv : chunks) {
        const Aabb b{{kv.first.x * 10.0, kv.first.y * 10.0, kv.first.z * 10.0},
                     {(kv.first.x + 1) * 10.0, (kv.first.y + 1) * 10.0,
                      (kv.first.z + 1) * 10.0}};
        const double eps = 1e-9;
        for (const MeshVertex& v : kv.second.vertices) {
            CHECK(v.px >= b.min.x - eps && v.px <= b.max.x + eps);
            CHECK(v.py >= b.min.y - eps && v.py <= b.max.y + eps);
            CHECK(v.pz >= b.min.z - eps && v.pz <= b.max.z + eps);
        }
        for (std::size_t i = 0; i + 2 < kv.second.indices.size(); i += 3) {
            const MeshVertex& a = kv.second.vertices[kv.second.indices[i]];
            const MeshVertex& bb = kv.second.vertices[kv.second.indices[i + 1]];
            const MeshVertex& c = kv.second.vertices[kv.second.indices[i + 2]];
            area += triArea({a.px, a.py, a.pz}, {bb.px, bb.py, bb.pz},
                            {c.px, c.py, c.pz});
        }
    }
    CHECK_NEAR(area, 2.0 * (20 * 10 + 20 * 10 + 10 * 10), 1e-6);

    return camx::test::reportAndExit();
}
