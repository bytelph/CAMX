// 单元测试:M3 VDB 静态细分 sweptId 去重(论文 4.3.2.2)。
// 验收:
//   1) VDB 布尔(式 4-26)同时更新 StockGrid(double)与 SweptGrid(Vec3i 扫掠属性)。
//   2) 静态细分以 staticVoxelSize 重建高精度模型,对每个微体素取 27 邻域 swept 属性去重,
//      按式 4-26 重算 SDF,不回放全部 cuts —— 两把重叠钻孔的并集被正确重构(去重不丢扫掠体)。
// 运行:cmake --build build --target test_sim_vdb_subdivide 后执行,或 ctest -R sim.vdb_subdivide。
// 仅 CAMX_WITH_OPENVDB=ON 时构建。

#include "Sim/instruction.h"
#include "Sim/sim_types.h"
#include "Sim/static_subdivide.h"
#include "Sim/tool_profile.h"
#include "Sim/vdb_model.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace {

int g_failures = 0;
int g_checks = 0;

void check(bool cond, const char* file, int line, const char* expr) {
    ++g_checks;
    if (!cond) {
        ++g_failures;
        std::printf("FAIL %s:%d: %s\n", file, line, expr);
    }
}

// 网格顶点到目标点的最近距离(近似网格几何)。
double minDistTo(const camx::sim::TriMesh& mesh, const camx::sim::Vec3& p) {
    double d = 1e30;
    for (const camx::sim::Vec3& v : mesh.vertices)
        d = std::min(d, (v - p).length());
    return d;
}

} // namespace

#define CHECK(c) check((c), __FILE__, __LINE__, #c)

namespace camx {
namespace sim {

TriMesh makeCube(const Vec3& mn, const Vec3& mx) {
    TriMesh m;
    for (int i = 0; i < 8; ++i)
        m.vertices.push_back({(i & 1) ? mx.x : mn.x, (i & 2) ? mx.y : mn.y,
                              (i & 4) ? mx.z : mn.z});
    auto face = [&](int a, int b, int c, int d) {
        m.triangles.push_back({uint32_t(a), uint32_t(b), uint32_t(c)});
        m.triangles.push_back({uint32_t(a), uint32_t(c), uint32_t(d)});
    };
    face(0, 1, 3, 2);
    face(4, 6, 7, 5);
    face(0, 4, 5, 1);
    face(2, 3, 7, 6);
    face(0, 2, 6, 4);
    face(1, 5, 7, 3);
    return m;
}

} // namespace sim
} // namespace camx

int main() {
    using namespace camx::sim;

    // 工件 [0,10]³,maxDepth=4 → 体素 10/2^4 = 0.625mm。
    const TriMesh cube = makeCube({0, 0, 0}, {10, 10, 10});
    const Tool tool = makeTool(4.0, 0.0, 0.0, 10.0, 10.0);  // 平底刀 φ4(R=2)

    // 两把重叠钻孔:孔 A 中心 (5,5)、孔 B 中心 (5,7),沿 +Z 钻穿,圆心距 2 < 2R=4。
    // 并集跨 y ∈ [3,9]:孔 A 底壁 y=3,孔 B 顶壁 y=9。
    const Vec3 z{0, 0, 1};
    const SweptCut cutA{tool, {{5, 5, 12}, z}, {{5, 5, 0}, z}, /*toolId*/ 0, /*insIdLast*/ -1, /*insIdEnd*/ 0};
    const SweptCut cutB{tool, {{5, 7, 12}, z}, {{5, 7, 0}, z}, /*toolId*/ 0, /*insIdLast*/ -1, /*insIdEnd*/ 1};

    VdbStockModel vdb;
    vdb.initialize(cube, /*maxDepth*/ 4);
    CHECK(!vdb.empty());
    CHECK(vdb.cutCount() == 0);

    vdb.subtractSweptTool(cutA, 0.5);
    vdb.subtractSweptTool(cutB, 0.5);

    // 1) 布尔写入了 SweptGrid 扫掠属性(Vec3i)。
    CHECK(vdb.cutCount() == 2);
    CHECK(vdb.sweptGrid().activeVoxelCount() > 0);

    // 2) 低精度布尔结果:孔中心与重叠区为空气。
    CHECK(vdb.sampleSdf({5, 5, 5}) > 0.0);  // 孔 A 中心(空)
    CHECK(vdb.sampleSdf({5, 7, 5}) > 0.0);  // 孔 B 中心(空)

    // 3) 静态细分(0.625 → 0.2mm,论文 0.48→0.16 的 ÷3 同尺度)。
    vdb.staticSubdivide(0.2);
    CHECK(vdb.staticReady());
    CHECK(vdb.staticVoxelSize() < vdb.voxelSize());

    // 4) 高精度静态结果:并集孔洞(去重不丢扫掠体)。
    CHECK(vdb.sampleStaticSdf({5, 5, 5}) > 0.0);    // 孔 A 中心(空)
    CHECK(vdb.sampleStaticSdf({5, 7, 5}) > 0.0);    // 孔 B 中心(空)
    CHECK(vdb.sampleStaticSdf({5, 6, 5}) > 0.0);    // 重叠区(空)
    CHECK(vdb.sampleStaticSdf({5, 2, 5}) < 0.0);    // 孔 A 下壁外(y=2 < 3,材料)
    CHECK(vdb.sampleStaticSdf({5, 9.5, 5}) < 0.0);  // 孔 B 上壁外(y=9.5 > 9,材料)

    // 5) 重构表面:并集孔洞顶壁(y=9)与底壁(y=3)都必须出现。
    //    若去重丢失孔 B(仅回放孔 A),顶壁会停在 y≈7,minDistTo({5,9,5}) 会远大于微体素。
    const TriMesh m = vdb.reconstructSurface();
    CHECK(!m.triangles.empty());
    CHECK(minDistTo(m, {5, 9, 5}) < 0.4);  // 孔 B 顶壁(去重未丢孔 B)
    CHECK(minDistTo(m, {5, 3, 5}) < 0.4);  // 孔 A 底壁(去重未丢孔 A)
    CHECK(minDistTo(m, {5, 6, 5}) > 0.3);  // 重叠区中心为空洞(非实体表面)

    std::printf("  VDB: voxel=%.4f static=%.4f, sweptActive=%llu, mesh=%zu tris\n",
                vdb.voxelSize(), vdb.staticVoxelSize(),
                (unsigned long long)vdb.sweptGrid().activeVoxelCount(),
                m.triangles.size());
    std::printf("  minDist top(5,9,5)=%.4f bottom(5,3,5)=%.4f mid(5,6,5)=%.4f\n",
                minDistTo(m, {5, 9, 5}), minDistTo(m, {5, 3, 5}),
                minDistTo(m, {5, 6, 5}));

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
