// D3 论文案例对标基准(复现论文第 5.5 节三轴/五轴案例的毛坯+刀具+刀路)。
// 论文原始 NC 程序(三轴 235351 行 / 五轴 19853 行)不在仓库中,这里用**代表性刀路**
// 对标其性能基线(八叉树距离场模型):
//   三轴:130x70x30 毛坯 + Φ6 平底刀 FL15 → 单步布尔 1.43ms、单步表面重构 14ms;
//   五轴:116x102x46 毛坯 + Φ6 球头刀 FL10 → 单步布尔 1.67ms、单步表面重构 34ms。
// 三轴刀路 = 直线往复挖槽 + 一段 Φ20 圆弧;五轴刀路 = 球头刀斜置(B 摆角)五轴直线。
// 默认(quick)只跑三轴小规模做正确性 + 粗测;--bench 跑三轴+五轴全量做性能基线。
// 运行:ctest -R sim.paper_case(quick);test_sim_paper_case --bench(全量)。

#include "Sim/instruction.h"
#include "Sim/rotary.h"
#include "Sim/simulation.h"
#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <utility>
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

namespace {

using Clock = std::chrono::high_resolution_clock;

double ms(Clock::time_point a, Clock::time_point b) {
    return std::chrono::duration<double, std::milli>(b - a).count();
}

camx::sim::TriMesh makeBox(const camx::sim::Vec3& mn, const camx::sim::Vec3& mx) {
    camx::sim::TriMesh m;
    for (int i = 0; i < 8; ++i)
        m.vertices.push_back({(i & 1) ? mx.x : mn.x, (i & 2) ? mx.y : mn.y,
                              (i & 4) ? mx.z : mn.z});
    auto face = [&](int a, int b, int c, int d) {
        m.triangles.push_back({uint32_t(a), uint32_t(b), uint32_t(c)});
        m.triangles.push_back({uint32_t(a), uint32_t(c), uint32_t(d)});
    };
    face(0, 1, 3, 2);  // z=mn
    face(4, 6, 7, 5);  // z=mx
    face(0, 4, 5, 1);  // y=mn
    face(2, 3, 7, 6);  // y=mx
    face(0, 2, 6, 4);  // x=mn
    face(1, 5, 7, 3);  // x=mx
    return m;
}

using namespace camx::sim;

// 三轴刀路:直线往复挖槽(毛坯 130x70x30,顶面 z=30,切深到 z=25)+ 一段 Φ20 圆弧槽。
// nPasses:往复遍数(步距 4mm);segLen:每段直线长度(mm,越小指令越多)。
std::vector<Instruction> make3AxisPocket(int nPasses, double segLen) {
    const Vec3 z{0, 0, 1};
    const double x0 = 18.0, x1 = 112.0;   // 槽 X 范围(刀心),刀具半径 3 → 铣出 [15,115]
    const double zcut = 25.0;             // 切深(顶面 30 → 5mm)
    const double y0 = 18.0, stepY = 4.0;

    std::vector<Instruction> prog;
    prog.push_back({InstructionType::ChangeTool, {}, 0.0, 0});
    prog.push_back({InstructionType::RapidMove, {{x0, y0, 32.0}, z}, 0.0, -1});
    prog.push_back({InstructionType::LinearInterp, {{x0, y0, zcut}, z}, 0.0, -1});

    for (int pass = 0; pass < nPasses; ++pass) {
        const double y = y0 + pass * stepY;
        const bool fwd = (pass % 2 == 0);
        const double xs = fwd ? x0 : x1;
        const double xe = fwd ? x1 : x0;
        const double span = xe - xs;
        const int nSeg = std::max(1, int(std::ceil(std::fabs(span) / segLen)));
        for (int s = 1; s <= nSeg; ++s) {
            const double x = xs + span * (double(s) / double(nSeg));
            prog.push_back({InstructionType::LinearInterp, {{x, y, zcut}, z}, 0.0, -1});
        }
    }

    // 圆弧:围绕 (65,35) 在 z=20 铣一圈 Φ20 圆槽(4 个 90° 圆弧),验证圆弧指令端到端。
    const Vec3 c{65, 35, 20};
    const double R = 10.0;
    prog.push_back({InstructionType::RapidMove, {{c.x + R, c.y, 32.0}, z}, 0.0, -1});
    prog.push_back({InstructionType::LinearInterp, {{c.x + R, c.y, 20.0}, z}, 0.0, -1});
    for (int q = 0; q < 4; ++q) {
        const double a0 = 2.0 * kPi * double(q) / 4.0;
        const double a1 = 2.0 * kPi * double(q + 1) / 4.0;
        const Vec3 s{c.x + R * std::cos(a0), c.y + R * std::sin(a0), 20.0};
        const Vec3 e{c.x + R * std::cos(a1), c.y + R * std::sin(a1), 20.0};
        prog.push_back({InstructionType::CircularInterp, {e, z}, 0.0, -1, c, R, false});
    }
    prog.push_back({InstructionType::RapidMove, {{65, 35, 32.0}, z}, 0.0, -1});
    return prog;
}

// 五轴刀路:球头刀沿 +X 斜置(B 摆角从 0 线性到 tiltMaxDeg)铣一条斜槽。
// nSeg:直线段数;毛坯 116x102x46,顶面 z=46,切深到 z=40。
std::vector<Instruction> make5AxisSweep(int nSeg, double tiltMaxDeg) {
    const double x0 = 10.0, x1 = 106.0;
    const double y = 51.0;
    const double zcut = 40.0;
    const double tiltMax = tiltMaxDeg * kPi / 180.0;
    const Vec3 dir0 = rotaryToDirection(0.0, 0.0, 0.0);  // +Z

    std::vector<Instruction> prog;
    prog.push_back({InstructionType::ChangeTool, {}, 0.0, 0});
    prog.push_back({InstructionType::RapidMove, {{x0, y, 50.0}, dir0}, 0.0, -1});
    prog.push_back({InstructionType::LinearInterp, {{x0, y, zcut}, dir0}, 0.0, -1});

    for (int i = 1; i <= nSeg; ++i) {
        const double t = double(i) / double(nSeg);
        const double x = x0 + (x1 - x0) * t;
        const double b = tiltMax * t;
        const Vec3 dir = rotaryToDirection(0.0, b, 0.0);
        prog.push_back({InstructionType::LinearInterp, {{x, y, zcut}, dir}, 0.0, -1});
    }

    prog.push_back({InstructionType::RapidMove, {{x1, y, 50.0}, dir0}, 0.0, -1});
    return prog;
}

// 跑一个案例:初始化 → 逐段切除(计时)→ 每 reconInterval 段重构一次(计时,论文每 100 步)。
// probes 为 (点, 期望为空) 列表,用于正确性校验。
void runCase(const char* name, const TriMesh& stock,
             const std::vector<Tool>& tools, const std::vector<Instruction>& program,
             SimOptions opt, double paperBoolMs, double paperSurfMs, int reconInterval,
             const std::vector<std::pair<Vec3, bool>>& probes) {
    std::printf("\n=== %s ===\n", name);

    const auto t0 = Clock::now();
    OctreeStock oct;
    oct.initialize(stock, opt.maxDepth, opt.errorK);
    const auto t1 = Clock::now();

    const std::vector<SweptCut> cuts = buildCutPath(tools, program, opt);
    std::printf("  program %zu instructions -> %zu cuts | maxDepth=%d voxel=%.3f mm\n",
                program.size(), cuts.size(), opt.maxDepth, oct.voxelSize());

    double boolMs = 0.0;
    std::vector<double> cutMs;
    cutMs.reserve(cuts.size());
    double surfMs = 0.0;
    int nRecon = 0;
    std::size_t step = 0;
    for (const SweptCut& c : cuts) {
        const auto b0 = Clock::now();
        oct.subtractSweptTool(c, opt.stepSize);
        const auto b1 = Clock::now();
        const double dms = ms(b0, b1);
        boolMs += dms;
        cutMs.push_back(dms);

        if (reconInterval > 0 && (++step % reconInterval == 0)) {
            const auto s0 = Clock::now();
            TriMesh m = oct.reconstructSurface();
            const auto s1 = Clock::now();
            surfMs += ms(s0, s1);
            ++nRecon;
        }
    }
    // 末尾再重构一次,取最终表面
    const auto s0 = Clock::now();
    TriMesh finalMesh = oct.reconstructSurface();
    const auto s1 = Clock::now();
    surfMs += ms(s0, s1);
    ++nRecon;

    // 首/末 10 步平均(时序,观察 O(N^2) 增长) + 中位/最大
    double first10 = 0.0, last10 = 0.0;
    if (cutMs.size() >= 10) {
        for (std::size_t i = 0; i < 10; ++i) first10 += cutMs[i];
        for (std::size_t i = cutMs.size() - 10; i < cutMs.size(); ++i) last10 += cutMs[i];
        first10 /= 10.0;
        last10 /= 10.0;
    }
    std::sort(cutMs.begin(), cutMs.end());
    const double mean = cutMs.empty() ? 0.0 : boolMs / double(cutMs.size());
    const double median = cutMs.empty() ? 0.0 : cutMs[cutMs.size() / 2];
    const double maxc = cutMs.empty() ? 0.0 : cutMs.back();

    std::printf("  init: %.1f ms\n", ms(t0, t1));
    std::printf("  boolean : %zu steps, %.1f ms total | mean %.3f  median %.3f  max %.3f ms/step   (paper %.2f ms)\n",
                cuts.size(), boolMs, mean, median, maxc, paperBoolMs);
    if (cutMs.size() >= 10)
        std::printf("           first10 avg %.2f ms -> last10 avg %.2f ms (O(N^2) 增长?)\n",
                    first10, last10);
    std::printf("  surface : %d reconstructions, %.1f ms total, %.1f ms/recon (paper %.1f ms)\n",
                nRecon, surfMs, nRecon ? surfMs / double(nRecon) : 0.0, paperSurfMs);
    std::printf("  final   : %zu leaves, %zu triangles\n",
                oct.leafCount(), finalMesh.triangles.size());

    CHECK(finalMesh.triangles.size() > 0u);
    for (const auto& pr : probes) {
        const double d = oct.sampleSdf(pr.first);
        std::printf("  probe (%.1f,%.1f,%.1f) sdf=%+.4f expect %s\n",
                    pr.first.x, pr.first.y, pr.first.z, d,
                    pr.second ? "EMPTY" : "MATERIAL");
        if (pr.second) CHECK(d > 0.0); else CHECK(d < 0.0);
    }
}

} // namespace

int main(int argc, char** argv) {
    const bool bench = (argc > 1 && std::strcmp(argv[1], "--bench") == 0);

    if (bench) {
        // ---- 三轴(中等规模):130x70x30 + Φ6 平底刀 ----
        SimOptions o3;
        o3.maxDepth = 6;
        o3.stepSize = 0.5;
        o3.arcSegments = 24;
        runCase("3-axis paper case (flat D6, stock 130x70x30)",
                makeBox({0, 0, 0}, {130, 70, 30}),
                {makeTool(6.0, 0.0, 0.0, 15.0, 20.0)},
                make3AxisPocket(4, 2.0), o3, 1.43, 14.0, 100,
                {{Vec3{30, 20, 28}, true}, {Vec3{30, 20, 20}, false},
                 {Vec3{5, 5, 15}, false}});

        // ---- 五轴(中等规模):116x102x46 + Φ6 球头刀,斜置直线 ----
        SimOptions o5;
        o5.maxDepth = 6;
        o5.stepSize = 0.5;
        o5.arcSegments = 24;
        runCase("5-axis paper case (ball D6, stock 116x102x46)",
                makeBox({0, 0, 0}, {116, 102, 46}),
                {makeTool(6.0, 3.0, 0.0, 10.0, 20.0)},
                make5AxisSweep(80, 40.0), o5, 1.67, 34.0, 100,
                {{Vec3{10, 51, 41}, true}, {Vec3{10, 51, 20}, false},
                 {Vec3{5, 5, 5}, false}});
    } else {
        // ---- quick:三轴小规模(ctest 默认) ----
        SimOptions o;
        o.maxDepth = 6;
        o.stepSize = 0.5;
        o.arcSegments = 24;
        runCase("3-axis paper case (quick)", makeBox({0, 0, 0}, {130, 70, 30}),
                {makeTool(6.0, 0.0, 0.0, 15.0, 20.0)},
                make3AxisPocket(3, 5.0), o, 1.43, 14.0, 100,
                {{Vec3{30, 20, 28}, true}, {Vec3{30, 20, 20}, false},
                 {Vec3{5, 5, 15}, false}});
    }

    std::printf("\n%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
