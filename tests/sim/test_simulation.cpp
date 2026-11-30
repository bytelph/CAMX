// P5 单元测试:仿真编排器(CLData 指令 → 逐段切除 → 重建网格),基于自适应八叉树。
// 验收:换刀 + 空移 + 直线切削的完整流程;空移不切除;多段刀路切出槽;重建网格非空。
// 运行:cmake --build build --target test_sim_simulate 后执行,或 ctest -R sim.simulation。

#include "Sim/instruction.h"
#include "Sim/simulation.h"
#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"

#include <cmath>
#include <cstdio>
#include <cstdint>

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

} // namespace

#define CHECK(c) check((c), __FILE__, __LINE__, #c)

namespace camx {
namespace sim {

TriMesh makeCube(const Vec3& mn, const Vec3& mx) {
    TriMesh m;
    for (int i = 0; i < 8; ++i) {
        m.vertices.push_back({(i & 1) ? mx.x : mn.x, (i & 2) ? mx.y : mn.y,
                              (i & 4) ? mx.z : mn.z});
    }
    auto face = [&](int a, int b, int c, int d) {
        m.triangles.push_back({uint32_t(a), uint32_t(b), uint32_t(c)});
        m.triangles.push_back({uint32_t(a), uint32_t(c), uint32_t(d)});
    };
    face(0, 1, 3, 2);  // z=0
    face(4, 6, 7, 5);  // z=1
    face(0, 4, 5, 1);  // y=0
    face(2, 3, 7, 6);  // y=1
    face(0, 2, 6, 4);  // x=0
    face(1, 5, 7, 3);  // x=1
    return m;
}

} // namespace sim
} // namespace camx

int main() {
    using namespace camx::sim;

    const std::vector<Tool> tools = {makeTool(4.0, 0.0, 0.0, 10.0, 10.0)};

    // 1) 钻孔:换刀 + 空移到刀位 + 直线下钻(贯穿)
    {
        const TriMesh stock = makeCube({0, 0, 0}, {10, 10, 10});
        const std::vector<Instruction> program = {
            {InstructionType::ChangeTool, {}, 0.0, 0},
            {InstructionType::RapidMove, {{5, 5, 12}, {0, 0, 1}}, 0.0, -1},
            {InstructionType::LinearInterp, {{5, 5, 0}, {0, 0, 1}}, 0.0, -1},
        };
        SimOptions opt;
        opt.maxDepth = 6;   // 2^6 = 64 体素/轴
        opt.stepSize = 0.5;
        const SimResult r = simulate(stock, tools, program, opt);

        CHECK(r.mesh.triangles.size() > 0u);
        CHECK(r.octree.sampleSdf({5, 5, 5}) > 0.0);          // 孔中心(空)
        CHECK(r.octree.sampleSdf({5, 6.5, 5}) > 0.0);        // 孔内 r=1.5(空)
        CHECK(r.octree.sampleSdf({5, 7.5, 5}) < 0.0);        // 孔外 r=2.5(材料)
        CHECK(r.octree.sampleSdf({0.25, 0.25, 0.25}) < 0.0); // 远处完好
        std::printf("  drill: %zu triangles, %zu leaves\n",
                    r.mesh.triangles.size(), r.octree.leafCount());
    }

    // 2) 空移不切除:换刀后仅 RapidMove 穿过毛坯,材料应完好
    {
        const TriMesh stock = makeCube({0, 0, 0}, {10, 10, 10});
        const std::vector<Instruction> program = {
            {InstructionType::ChangeTool, {}, 0.0, 0},
            {InstructionType::RapidMove, {{5, 5, 5}, {0, 0, 1}}, 0.0, -1},
        };
        SimOptions opt;
        opt.maxDepth = 5;
        const SimResult r = simulate(stock, tools, program, opt);
        CHECK(r.octree.sampleSdf({5, 5, 5}) < 0.0);  // 中心仍是材料
    }

    // 3) 未装刀不切削:无 ChangeTool,仅直线插补,材料应完好
    {
        const TriMesh stock = makeCube({0, 0, 0}, {10, 10, 10});
        const std::vector<Instruction> program = {
            {InstructionType::LinearInterp, {{5, 5, 0}, {0, 0, 1}}, 0.0, -1},
        };
        SimOptions opt;
        opt.maxDepth = 5;
        const SimResult r = simulate(stock, tools, program, opt);
        CHECK(r.octree.sampleSdf({5, 5, 5}) < 0.0);  // 未装刀,不切除
    }

    // 4) 多段刀路切槽:下刀 + 沿 +X 铣槽
    {
        const TriMesh stock = makeCube({0, 0, 0}, {10, 10, 10});
        const std::vector<Instruction> program = {
            {InstructionType::ChangeTool, {}, 0.0, 0},
            {InstructionType::RapidMove, {{2, 5, 12}, {0, 0, 1}}, 0.0, -1},
            {InstructionType::LinearInterp, {{2, 5, 8}, {0, 0, 1}}, 0.0, -1},
            {InstructionType::LinearInterp, {{8, 5, 8}, {0, 0, 1}}, 0.0, -1},
            {InstructionType::RapidMove, {{8, 5, 12}, {0, 0, 1}}, 0.0, -1},
        };
        SimOptions opt;
        opt.maxDepth = 6;
        opt.stepSize = 0.5;
        const SimResult r = simulate(stock, tools, program, opt);

        CHECK(r.mesh.triangles.size() > 0u);
        CHECK(r.octree.sampleSdf({5, 5, 9}) > 0.0);     // 槽内(空)
        CHECK(r.octree.sampleSdf({5, 7.5, 9}) < 0.0);   // 槽侧壁外(材料)
        CHECK(r.octree.sampleSdf({5, 5, 5}) < 0.0);     // 槽底下方(材料)
        std::printf("  slot: %zu triangles\n", r.mesh.triangles.size());
    }

    // 5) buildCutPath 扫掠属性(论文 SweptAttribute = {IDtool, InsIDlast, InsIDend})
    {
        const std::vector<Tool> two = {makeTool(4.0, 0.0, 0.0, 10.0, 10.0),
                                       makeTool(6.0, 0.0, 0.0, 10.0, 10.0)};
        const std::vector<Instruction> program = {
            {InstructionType::ChangeTool, {}, 0.0, 0},
            {InstructionType::RapidMove, {{0, 0, 10}, {0, 0, 1}}, 0.0, -1},
            {InstructionType::LinearInterp, {{10, 0, 10}, {0, 0, 1}}, 0.0, -1},
            {InstructionType::LinearInterp, {{10, 10, 10}, {0, 0, 1}}, 0.0, -1},
            {InstructionType::ChangeTool, {}, 0.0, 1},
            {InstructionType::LinearInterp, {{10, 10, 0}, {0, 0, 1}}, 0.0, -1},
        };
        const std::vector<SweptCut> cuts = buildCutPath(two, program);

        CHECK(cuts.size() == 3u);  // 换刀/空移不产生切削段

        if (cuts.size() == 3u) {
            CHECK(cuts[0].toolId == 0);      // 第一把刀(tools[0])
            CHECK(cuts[0].insIdLast == 1);   // 上一条 RapidMove(提供起始位姿)
            CHECK(cuts[0].insIdEnd == 2);    // 当前直线指令

            CHECK(cuts[1].toolId == 0);
            CHECK(cuts[1].insIdLast == 2);   // 上一条直线指令
            CHECK(cuts[1].insIdEnd == 3);

            CHECK(cuts[2].toolId == 1);      // 换刀后第二把刀
            CHECK(cuts[2].insIdLast == 3);   // 换刀不改变刀位,起始位姿仍来自指令 3
            CHECK(cuts[2].insIdEnd == 5);
        }
        std::printf("  buildCutPath sweptAttr: %zu cuts\n", cuts.size());
    }

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
