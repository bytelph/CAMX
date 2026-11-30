// 单元测试:增量表面重建(reconstructSurfaceIncremental / dirty-leaf 集合,优化 #2)。
// 验收:在初始化、逐段布尔、静态细分、清除细分等多个检查点,增量重建出的网格与全量
// reconstructSurface() 几何一致(三角形作为「三顶点坐标的多重集」比较,顺序/绕向无关)。
// 这同时覆盖脏叶子的重提取、干净叶子的缓存复制与顶点索引平移(细分/合并使叶子身份变化)。
// 注意:全量重建现走 GPU marching cubes(P4,float 插值),增量重建仍走 CPU(double 插值),
// 故两网格顶点有 ~1e-6 级 float 差异;比较前先把顶点坐标快照到 1e-4 网格,使近并点坍缩
// 为同一桶,避免 exact 排序把 float 噪声放大成 O(1) 级的错位(真实缓存 bug 是 O(0.1) 级)。
// 运行:cmake --build build --target test_sim_incremental_surface 后执行,或 ctest -R sim.incremental_surface。

#include "Sim/octree_stock.h"
#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;

int g_failures = 0;
int g_checks = 0;

void check(bool cond, const char* file, int line, const char* expr) {
    ++g_checks;
    if (!cond) {
        ++g_failures;
        std::printf("FAIL %s:%d: %s\n", file, line, expr);
    }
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

namespace {

bool vecLess(const camx::sim::Vec3& a, const camx::sim::Vec3& b) {
    if (a.x != b.x) return a.x < b.x;
    if (a.y != b.y) return a.y < b.y;
    return a.z < b.z;
}

// 快照步长:全量重建(GPU float 插值)与增量重建(CPU double 插值)的顶点有 ~1e-6 级
// float 差异;把坐标快照到 kSnap 网格,近并点坍缩为同一桶,使排序稳定。
constexpr double kSnap = 1e-4;

camx::sim::Vec3 snapped(const camx::sim::Vec3& v) {
    return {std::round(v.x / kSnap) * kSnap, std::round(v.y / kSnap) * kSnap,
            std::round(v.z / kSnap) * kSnap};
}

// 把网格归一化为「三角形多重集」:每三角形取 3 顶点坐标(先快照)并排序(绕向/顺序无关),
// 再对所有三角形排序。两网格几何+连通性一致 ⇔ canon 结果逐位相等。
std::vector<std::array<camx::sim::Vec3, 3>> canon(const camx::sim::TriMesh& m) {
    std::vector<std::array<camx::sim::Vec3, 3>> out;
    out.reserve(m.triangles.size());
    for (const auto& t : m.triangles) {
        std::array<camx::sim::Vec3, 3> v = {snapped(m.vertices[t[0]]),
                                            snapped(m.vertices[t[1]]),
                                            snapped(m.vertices[t[2]])};
        std::sort(v.begin(), v.end(), vecLess);
        out.push_back(v);
    }
    std::sort(out.begin(), out.end(), [](const auto& a, const auto& b) {
        for (int i = 0; i < 3; ++i)
            if (vecLess(a[i], b[i])) return true;
            else if (vecLess(b[i], a[i])) return false;
        return false;
    });
    return out;
}

// 已快照到 kSnap 网格,逐项精确比较即可;任何真实差异 ≥ kSnap。
bool canonEq(const std::vector<std::array<camx::sim::Vec3, 3>>& a,
             const std::vector<std::array<camx::sim::Vec3, 3>>& b) {
    if (a.size() != b.size()) return false;
    for (std::size_t i = 0; i < a.size(); ++i)
        for (int k = 0; k < 3; ++k)
            if (a[i][k].x != b[i][k].x || a[i][k].y != b[i][k].y ||
                a[i][k].z != b[i][k].z)
                return false;
    return true;
}

// 检查点:全量重建(参考) vs 增量重建(被测),两者几何必须一致。
void checkpoint(camx::sim::OctreeStock& oct, const char* label) {
    using namespace camx::sim;
    const TriMesh full = oct.reconstructSurface();                 // 全量(参考)
    const std::shared_ptr<const TriMesh> incr = oct.reconstructSurfaceIncremental();  // 增量
    const auto cf = canon(full), ci = canon(*incr);
    const bool ok = full.vertices.size() == incr->vertices.size() &&
                    full.triangles.size() == incr->triangles.size() &&
                    canonEq(cf, ci);
    std::printf("  %-22s full %6zu tri / incr %6zu tri  ->  %s\n", label,
                full.triangles.size(), incr->triangles.size(), ok ? "OK" : "MISMATCH");
    CHECK(ok);
}

} // namespace

int main() {
    using namespace camx::sim;

    // 场景:20³ 毛坯 + Φ4 平底刀钻两孔 + 走一条槽,制造细分/合并/窄带变化。
    const TriMesh cube = makeCube({0, 0, 0}, {20, 20, 20});
    const Tool tool = makeTool(4.0, 0.0, 0.0, 10.0, 10.0);

    OctreeStock oct;
    oct.initialize(cube, 5);
    checkpoint(oct, "init");

    // 钻孔 1
    oct.subtractSweptTool(tool, {{5, 5, 15}, {0, 0, 1}}, {{5, 5, 0}, {0, 0, 1}}, 0.5);
    checkpoint(oct, "after drill #1");

    // 钻孔 2
    oct.subtractSweptTool(tool, {{15, 15, 15}, {0, 0, 1}}, {{15, 15, 0}, {0, 0, 1}}, 0.5);
    checkpoint(oct, "after drill #2");

    // 走槽(沿 +X,制造一条 Face 带)
    oct.subtractSweptTool(tool, {{2, 10, 15}, {0, 0, 1}}, {{18, 10, 12}, {0, 0, 1}}, 0.5);
    checkpoint(oct, "after slot");

    // 静态细分(挂 Bricks,表面细化)
    oct.staticSubdivide(2);
    checkpoint(oct, "after staticSubdivide(2)");

    // 清除细分(回到粗模)
    oct.clearSubdivision();
    checkpoint(oct, "after clearSubdivision");

    std::printf("\n%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
