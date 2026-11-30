// P6 单元测试:静态细分(Bricks)重构。
// 验收:细分后比基础分辨率更细腻(三角形更多);球面最大半径偏差显著减小;
//       钻孔后的毛坯经细分仍保持正确包络与孔洞;空毛坯(无切削)细分亦正确。
// 运行:cmake --build build --target test_sim_subdivide 后执行,或 ctest -R sim.static_subdivide。

#include "Sim/instruction.h"
#include "Sim/simulation.h"
#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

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

void checkNear(double a, double b, double tol, const char* file, int line,
               const char* exprA, const char* exprB) {
    ++g_checks;
    if (std::fabs(a - b) > tol) {
        ++g_failures;
        std::printf("FAIL %s:%d: |%s - %s| = |%.6f - %.6f| > %.1e\n", file,
                    line, exprA, exprB, a, b, tol);
    }
}

} // namespace

#define CHECK(c) check((c), __FILE__, __LINE__, #c)
#define CHECK_NEAR(a, b, tol) \
    checkNear((a), (b), (tol), __FILE__, __LINE__, #a, #b)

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

TriMesh makeSphere(const Vec3& center, double radius, int stacks, int sectors) {
    TriMesh m;
    for (int i = 0; i <= stacks; ++i) {
        const double phi = kPi * double(i) / double(stacks);
        const double sp = std::sin(phi), cp = std::cos(phi);
        for (int j = 0; j <= sectors; ++j) {
            const double theta = 2.0 * kPi * double(j) / double(sectors);
            m.vertices.push_back(center + Vec3(radius * sp * std::cos(theta),
                                               radius * sp * std::sin(theta),
                                               radius * cp));
        }
    }
    for (int i = 0; i < stacks; ++i)
        for (int j = 0; j < sectors; ++j) {
            const int a = i * (sectors + 1) + j;
            const int b = a + 1;
            const int c = a + (sectors + 1);
            const int d = c + 1;
            m.triangles.push_back({uint32_t(a), uint32_t(c), uint32_t(b)});
            m.triangles.push_back({uint32_t(b), uint32_t(c), uint32_t(d)});
        }
    return m;
}

} // namespace sim
} // namespace camx

int main() {
    using namespace camx::sim;

    // 1) 球面细分:细分后三角形更多、最大半径偏差更小
    {
        const TriMesh sphere = makeSphere({0, 0, 0}, 1.0, 32, 32);

        SimOptions coarse;
        coarse.maxDepth = 3;     // 低分辨率基础网格(粗,2^3=8 体素/轴)
        coarse.subdivN = 0;
        SimOptions fine = coarse;
        fine.subdivN = 3;        // 每个表面单元细分 3×3×3

        const SimResult r0 = simulate(sphere, {}, {}, coarse);
        const SimResult r3 = simulate(sphere, {}, {}, fine);

        double dev0 = 0.0, dev3 = 0.0;
        for (const Vec3& p : r0.mesh.vertices) dev0 = std::max(dev0, std::fabs(p.length() - 1.0));
        for (const Vec3& p : r3.mesh.vertices) dev3 = std::max(dev3, std::fabs(p.length() - 1.0));

        CHECK(r3.mesh.triangles.size() > r0.mesh.triangles.size());
        CHECK(dev3 < dev0);
        std::printf("  sphere: base %zu tris dev %.5f -> subdiv3 %zu tris dev %.5f\n",
                    r0.mesh.triangles.size(), dev0, r3.mesh.triangles.size(), dev3);
    }

    // 2) 钻孔 + 细分:包络正确、孔洞保留、远处完好
    {
        const TriMesh cube = makeCube({0, 0, 0}, {10, 10, 10});
        const std::vector<Tool> tools = {makeTool(4.0, 0.0, 0.0, 10.0, 10.0)};
        const std::vector<Instruction> program = {
            {InstructionType::ChangeTool, {}, 0.0, 0},
            {InstructionType::RapidMove, {{5, 5, 12}, {0, 0, 1}}, 0.0, -1},
            {InstructionType::LinearInterp, {{5, 5, 0}, {0, 0, 1}}, 0.0, -1},
        };

        SimOptions opt;
        opt.maxDepth = 5;
        opt.stepSize = 0.5;
        opt.subdivN = 2;
        const SimResult r = simulate(cube, tools, program, opt);

        CHECK(r.mesh.triangles.size() > 0u);
        const Aabb bb = r.mesh.boundingBox();
        CHECK_NEAR(bb.min.x, 0.0, 0.2);
        CHECK_NEAR(bb.min.y, 0.0, 0.2);
        CHECK_NEAR(bb.min.z, 0.0, 0.2);
        CHECK_NEAR(bb.max.x, 10.0, 0.2);
        CHECK_NEAR(bb.max.y, 10.0, 0.2);
        CHECK_NEAR(bb.max.z, 10.0, 0.2);
        CHECK(r.octree.sampleSdf({5, 5, 5}) > 0.0);              // 孔中心(空)
        CHECK(r.octree.sampleSdf({0.25, 0.25, 0.25}) < 0.0);    // 远处完好(材料)
        std::printf("  drilled subdiv2: %zu triangles\n", r.mesh.triangles.size());
    }

    // 3) 空毛坯(无切削)细分:仍能重建立方体表面(窄带跳过只处理表面单元)
    {
        const TriMesh cube = makeCube({0, 0, 0}, {10, 10, 10});
        SimOptions opt;
        opt.maxDepth = 4;
        opt.subdivN = 2;
        const SimResult r = simulate(cube, {}, {}, opt);

        CHECK(r.mesh.triangles.size() > 0u);
        const Aabb bb = r.mesh.boundingBox();
        CHECK_NEAR(bb.min.x, 0.0, 0.05);
        CHECK_NEAR(bb.max.x, 10.0, 0.05);
        std::printf("  cube subdiv2: %zu triangles\n", r.mesh.triangles.size());
    }

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
