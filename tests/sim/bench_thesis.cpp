// M6 论文案例对标与性能基准(ch5):三轴/五轴案例的毛坯 + 刀具 + 刀路,
// 在论文分辨率(八叉树粗体素 → 静态细分细体素)下跑通完整流程并记录性能基线。
//
// 论文参数(表 5-1 / 5-2):
//   三轴:130x70x30 长方体 + Φ6 平底刀 FL15,NC 235351 行(直线+圆弧),细分前 0.8mm → 细分后 0.13mm;
//   五轴:116x102x46 毛坯 + Φ6 球头刀 FL10,NC 19853 行(五轴直线),细分前 0.45mm → 细分后 0.11mm。
//   每 100 步一次表面重构;单步布尔 1.43/1.67ms,单步表面生成 14/34ms。
//
// 本基准对齐「细分后」分辨率(论文校验精度的核心量):
//   maxDepth=8 → 三轴 130/256 = 0.508mm / 五轴 116/256 = 0.453mm;
//   nBrick=4  静态细分 → 0.127mm / 0.113mm(≈ 论文 0.13 / 0.11mm)。
// 三轴细分前 0.508mm 比论文「约 0.8mm」更细(更保守、算更多),五轴 0.453mm 与论文 0.45mm 一致。
// 论文原始 NC 程序不在仓库,用代表性刀路(三轴往复挖槽 + 圆弧槽;五轴斜置直线)对标其性能基线。
//
// 8 探针 SDF 逐位回归:每个案例 8 个探针,断言 (1) 符号(空/材料)正确,(2) 静态细分前后逐位一致
// (staticSubdivide 只精化表面网格、不动粗 SDF 场),并打印全精度值作为 golden 基线。
//
// 运行:ctest -R sim.thesis_case(quick,maxDepth=6);test_sim_thesis_case --bench(全分辨率)。

#include "Sim/instruction.h"
#include "Sim/mesh_lod.h"
#include "Sim/octree_stock.h"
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

using namespace camx::sim;

TriMesh makeBox(const Vec3& mn, const Vec3& mx) {
    TriMesh m;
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

// 三轴刀路:直线往复挖槽(毛坯 130x70x30,顶面 z=30,切深到 z=25)+ 一段 Φ20 圆弧槽。
std::vector<Instruction> make3AxisPocket(int nPasses, double segLen) {
    const Vec3 z{0, 0, 1};
    const double x0 = 18.0, x1 = 112.0;
    const double zcut = 25.0;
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

// 五轴刀路:球头刀沿 +X 斜置(B 摆角 0→tiltMaxDeg)铣一条斜槽(毛坯 116x102x46,切深到 z=40)。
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

// 经典 S 试件(S 件)五轴刀路:球头刀沿 S 形中心线(一个完整正弦周期)铣一条曲面槽,
// 刀轴随曲线斜率连续摆动(A 绕 X / B 绕 Y 各 ±20°),覆盖五轴连续变轴(论文表 5-2 同类型)。
// 毛坯 200x80x40;球头 Φ6(R=3),槽底 z=35(槽深 5),中心线 y=40+18·sin(2π(x-20)/160)。
std::vector<Instruction> make5AxisS(int nSeg) {
    const double x0 = 20.0, x1 = 180.0;
    const double L = x1 - x0;
    const double Yc = 40.0, Amp = 18.0;
    const double zcut = 35.0;                       // 槽底(毛坯顶面 40)
    const double k = 2.0 * kPi / L;                 // 空间角频率(一个完整 S)
    const Vec3 dir0 = rotaryToDirection(0.0, 0.0, 0.0);  // +Z

    std::vector<Instruction> prog;
    prog.push_back({InstructionType::ChangeTool, {}, 0.0, 0});
    prog.push_back({InstructionType::RapidMove, {{x0, Yc, 46.0}, dir0}, 0.0, -1});
    prog.push_back({InstructionType::LinearInterp, {{x0, Yc, zcut}, dir0}, 0.0, -1});

    for (int i = 1; i <= nSeg; ++i) {
        const double t = double(i) / double(nSeg);
        const double x = x0 + L * t;
        const double y = Yc + Amp * std::sin(k * (x - x0));
        // 刀轴随曲线斜率连续摆动:dy/dx = Amp·k·cos(kx) 驱动 A 倾角(Y 向),
        // 相移的 B 倾角(X 向)构成连续五轴姿态,最大 ~±20°。
        const double a = -0.35 * std::cos(k * (x - x0));
        const double b =  0.35 * std::sin(k * (x - x0));
        const Vec3 dir = rotaryToDirection(a, b, 0.0);
        prog.push_back({InstructionType::LinearInterp, {{x, y, zcut}, dir}, 0.0, -1});
    }

    prog.push_back({InstructionType::RapidMove, {{x1, Yc, 46.0}, dir0}, 0.0, -1});
    return prog;
}

struct Probe {
    Vec3 p;
    bool empty;  // true=期望为空(SDF>0), false=期望材料(SDF<0)
};

// 跑一个案例:初始化 → 逐段布尔切除(计时)→ 粗表面 → 8 探针 → 静态细分 → 8 探针逐位回归 → 细表面。
void runThesisCase(const char* name, const TriMesh& stock,
                   const std::vector<Tool>& tools, const std::vector<Instruction>& program,
                   SimOptions opt, int nBrick, int reconInterval, double paperBoolMs,
                   double paperSurfMs, const std::vector<Probe>& probes) {
    std::printf("\n=== %s ===\n", name);

    // 1) 初始化
    const auto t0 = Clock::now();
    OctreeStock oct;
    oct.initialize(stock, opt.maxDepth, opt.errorK);
    const auto t1 = Clock::now();

    // 2) 逐段布尔
    const std::vector<SweptCut> cuts = buildCutPath(tools, program, opt);
    std::printf("  program %zu instructions -> %zu cuts | maxDepth=%d voxel=%.4f mm\n",
                program.size(), cuts.size(), opt.maxDepth, oct.voxelSize());

    double boolMs = 0.0;
    std::vector<double> cutMs;
    cutMs.reserve(cuts.size());
    double surfMsCoarse = 0.0;
    int nRecon = 0;
    std::size_t step = 0;
    for (const SweptCut& c : cuts) {
        const auto b0 = Clock::now();
        oct.subtractSweptTool(c, opt.stepSize, opt.slerpDirections);
        const auto b1 = Clock::now();
        const double dms = ms(b0, b1);
        boolMs += dms;
        cutMs.push_back(dms);

        if (reconInterval > 0 && (++step % reconInterval == 0)) {
            const auto s0 = Clock::now();
            TriMesh m = oct.reconstructSurface();
            const auto s1 = Clock::now();
            surfMsCoarse += ms(s0, s1);
            ++nRecon;
        }
    }

    // 3) 粗表面(论文「动态低模」)
    const auto s0 = Clock::now();
    TriMesh coarseMesh = oct.reconstructSurface();
    const auto s1 = Clock::now();
    surfMsCoarse += ms(s0, s1);
    ++nRecon;

    // 4) 8 探针(静态细分前)
    std::vector<double> probeBefore;
    probeBefore.reserve(probes.size());
    for (const Probe& pr : probes) probeBefore.push_back(oct.sampleSdf(pr.p));

    // 5) 静态细分(论文「静态高模」:动态低模 - 静态高模)
    const auto d0 = Clock::now();
    oct.staticSubdivide(nBrick);
    const auto d1 = Clock::now();

    // 6) 8 探针(静态细分后):逐位一致(sampleSdf 读叶子角点 SDF,staticSubdivide 不重写 sdf[])
    std::vector<double> probeAfter;
    probeAfter.reserve(probes.size());
    for (const Probe& pr : probes) probeAfter.push_back(oct.sampleSdf(pr.p));

    // 7) 细表面(论文「静态高模」:带 Bricks 的 marching cubes)
    const auto f0 = Clock::now();
    TriMesh fineMesh = oct.reconstructSurface();
    const auto f1 = Clock::now();

    // —— 统计 ——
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

    std::printf("  init     : %.1f ms\n", ms(t0, t1));
    std::printf("  boolean  : %zu steps, %.1f ms total | mean %.3f  median %.3f  max %.3f ms/step   (paper %.2f ms)\n",
                cuts.size(), boolMs, mean, median, maxc, paperBoolMs);
    if (cutMs.size() >= 10)
        std::printf("             first10 avg %.2f ms -> last10 avg %.2f ms\n", first10, last10);
    std::printf("  surface  : %d reconstructions, %.1f ms total, %.1f ms/recon (paper %.1f ms)\n",
                nRecon, surfMsCoarse, nRecon ? surfMsCoarse / double(nRecon) : 0.0, paperSurfMs);
    std::printf("  subdiv   : nBrick=%d, %.1f ms (静态细分,微体素 %.4f mm)\n",
                nBrick, ms(d0, d1), oct.voxelSize() / double(nBrick));
    std::printf("  mesh     : coarse %zu tri -> fine %zu tri | leaves %zu\n",
                coarseMesh.triangles.size(), fineMesh.triangles.size(), oct.leafCount());

    CHECK(coarseMesh.triangles.size() > 0u);
    CHECK(fineMesh.triangles.size() >= coarseMesh.triangles.size());

    // 8 探针:符号正确 + 静态细分前后逐位一致。
    std::printf("  probes   : (%.17g-bit regression; empty=SDF>0)\n", 1.0);
    for (std::size_t i = 0; i < probes.size(); ++i) {
        const Probe& pr = probes[i];
        const double b = probeBefore[i], a = probeAfter[i];
        std::printf("    #%zu (%.1f,%.1f,%.1f) sdf=%+.6f  expect %s\n",
                    i, pr.p.x, pr.p.y, pr.p.z, b, pr.empty ? "EMPTY" : "MATERIAL");
        if (pr.empty) CHECK(b > 0.0); else CHECK(b < 0.0);
        // 逐位回归:静态细分不改变粗 SDF 场(同一叶子角点内存,必须逐位相等)。
        CHECK(a == b);
    }
}

} // namespace

int main(int argc, char** argv) {
    const bool bench = (argc > 1 && std::strcmp(argv[1], "--bench") == 0);
    const bool bench5 = (argc > 1 && std::strcmp(argv[1], "--bench5") == 0);
    const bool bench3 = (argc > 1 && std::strcmp(argv[1], "--bench3") == 0);
    const bool benchS = (argc > 1 && std::strcmp(argv[1], "--benchS") == 0);
    const bool quickS = (argc > 1 && std::strcmp(argv[1], "--quickS") == 0);
    const bool guiStep = (argc > 1 && std::strcmp(argv[1], "--guiStep") == 0);
    const bool guiStepInc = (argc > 1 && std::strcmp(argv[1], "--guiStepInc") == 0);
    const bool guiStepLod = (argc > 1 && std::strcmp(argv[1], "--guiStepLod") == 0);

    if (guiStep) {
        // ---- GUI 逐帧拆解:S 试件 maxDepth=7 无细分,布尔 + 全量 MC 重建(每步都重建,与 SimulationController 一致) ----
        SimOptions os;
        os.maxDepth = 7;
        os.stepSize = 0.5;
        os.arcSegments = 12;
        os.subdivN = 0;
        const TriMesh stock = makeBox({0, 0, 0}, {200, 80, 40});
        const std::vector<Tool> tools = {makeTool(6.0, 3.0, 0.0, 10.0, 20.0)};
        const std::vector<Instruction> program = make5AxisS(60);
        OctreeStock oct;
        const auto i0 = Clock::now();
        oct.initialize(stock, os.maxDepth, os.errorK);
        const auto i1 = Clock::now();
        const std::vector<SweptCut> cuts = buildCutPath(tools, program, os);
        std::printf("guiStep: %zu cuts | init %.1f ms | leaves %zu | voxel %.4f\n",
                    cuts.size(), ms(i0, i1), oct.leafCount(), oct.voxelSize());

        double boolTot = 0, reconTot = 0;
        std::vector<double> boolMs, reconMs;
        boolMs.reserve(cuts.size()); reconMs.reserve(cuts.size());
        for (const SweptCut& c : cuts) {
            const auto b0 = Clock::now();
            oct.subtractSweptTool(c, os.stepSize, os.slerpDirections);
            const auto b1 = Clock::now();
            boolMs.push_back(ms(b0, b1)); boolTot += boolMs.back();

            const auto r0 = Clock::now();
            TriMesh m = oct.reconstructSurface();
            const auto r1 = Clock::now();
            reconMs.push_back(ms(r0, r1)); reconTot += reconMs.back();
            if (cuts.size() <= 62)
                std::printf("  step %2zu: bool %.2f ms  recon %.2f ms  tri %zu\n",
                            boolMs.size(), boolMs.back(), reconMs.back(), m.triangles.size());
        }
        auto stat = [](std::vector<double>& v) {
            std::sort(v.begin(), v.end());
            return std::make_pair(v[v.size() / 2], v.back());
        };
        const auto bs = stat(boolMs), rs = stat(reconMs);
        std::printf("  boolean : total %.1f ms | median %.2f  max %.2f ms/step\n",
                    boolTot, bs.first, bs.second);
        std::printf("  recon   : total %.1f ms | median %.2f  max %.2f ms/step\n",
                    reconTot, rs.first, rs.second);
        return 0;
    }

    if (guiStepInc) {
        // ---- GUI 逐帧拆解(增量重建 / 优化 #2):S 试件 maxDepth=7 无细分,布尔 + dirty-leaf 增量表面更新 ----
        SimOptions os;
        os.maxDepth = 7;
        os.stepSize = 0.5;
        os.arcSegments = 12;
        os.subdivN = 0;
        const TriMesh stock = makeBox({0, 0, 0}, {200, 80, 40});
        const std::vector<Tool> tools = {makeTool(6.0, 3.0, 0.0, 10.0, 20.0)};
        const std::vector<Instruction> program = make5AxisS(60);
        OctreeStock oct;
        const auto i0 = Clock::now();
        oct.initialize(stock, os.maxDepth, os.errorK);
        const auto i1 = Clock::now();
        const std::vector<SweptCut> cuts = buildCutPath(tools, program, os);
        std::printf("guiStepInc: %zu cuts | init %.1f ms | leaves %zu | voxel %.4f\n",
                    cuts.size(), ms(i0, i1), oct.leafCount(), oct.voxelSize());

        double boolTot = 0, reconTot = 0;
        std::vector<double> boolMs, reconMs;
        boolMs.reserve(cuts.size()); reconMs.reserve(cuts.size());
        std::size_t lastTri = 0;
        for (const SweptCut& c : cuts) {
            const auto b0 = Clock::now();
            oct.subtractSweptTool(c, os.stepSize, os.slerpDirections);
            const auto b1 = Clock::now();
            boolMs.push_back(ms(b0, b1)); boolTot += boolMs.back();

            const auto r0 = Clock::now();
            auto m = oct.reconstructSurfaceIncremental();
            const auto r1 = Clock::now();
            reconMs.push_back(ms(r0, r1)); reconTot += reconMs.back();
            lastTri = m->triangles.size();
            if (cuts.size() <= 62)
                std::printf("  step %2zu: bool %.2f ms  recon %.2f ms  tri %zu\n",
                            boolMs.size(), boolMs.back(), reconMs.back(), lastTri);
        }
        auto stat = [](std::vector<double>& v) {
            std::sort(v.begin(), v.end());
            return std::make_pair(v[v.size() / 2], v.back());
        };
        const auto bs = stat(boolMs), rs = stat(reconMs);
        std::printf("  boolean : total %.1f ms | median %.2f  max %.2f ms/step\n",
                    boolTot, bs.first, bs.second);
        std::printf("  recon   : total %.1f ms | median %.2f  max %.2f ms/step  (增量/dirty-leaf)\n",
                    reconTot, rs.first, rs.second);

        // 正确性:增量最终网格三角形数与全量重建一致(几何逐位一致由 test_incremental_surface 覆盖)。
        OctreeStock ref;
        ref.initialize(stock, os.maxDepth, os.errorK);
        for (const SweptCut& c : cuts)
            ref.subtractSweptTool(c, os.stepSize, os.slerpDirections);
        const TriMesh full = ref.reconstructSurface();
        std::printf("  mesh    : incremental %zu tri vs full %zu tri (leaves %zu)\n",
                    lastTri, full.triangles.size(), oct.leafCount());
        CHECK(lastTri == full.triangles.size());
        return 0;
    }

    if (guiStepLod) {
        // ---- GUI 逐帧拆解(增量重建 + 视口 LOD / 优化 #4):S 试件 maxDepth=7,布尔 + 增量重建 +
        //      顶点聚类抽稀。度量抽稀后的三角形/顶点缩减量与抽稀单次成本(渲染线程上传成本 ∝ 顶点+三角形数)。 ----
        SimOptions os;
        os.maxDepth = 7;
        os.stepSize = 0.5;
        os.arcSegments = 12;
        os.subdivN = 0;
        const TriMesh stock = makeBox({0, 0, 0}, {200, 80, 40});
        const std::vector<Tool> tools = {makeTool(6.0, 3.0, 0.0, 10.0, 20.0)};
        const std::vector<Instruction> program = make5AxisS(60);
        OctreeStock oct;
        const auto i0 = Clock::now();
        oct.initialize(stock, os.maxDepth, os.errorK);
        const auto i1 = Clock::now();
        const std::vector<SweptCut> cuts = buildCutPath(tools, program, os);
        std::printf("guiStepLod: %zu cuts | init %.1f ms | leaves %zu | voxel %.4f\n",
                    cuts.size(), ms(i0, i1), oct.leafCount(), oct.voxelSize());

        double boolTot = 0, reconTot = 0, lodTot = 0;
        std::vector<double> boolMs, reconMs, lodMs;
        boolMs.reserve(cuts.size()); reconMs.reserve(cuts.size()); lodMs.reserve(cuts.size());
        std::size_t fullTri = 0, fullVert = 0, lodTri = 0, lodVert = 0;
        for (const SweptCut& c : cuts) {
            const auto b0 = Clock::now();
            oct.subtractSweptTool(c, os.stepSize, os.slerpDirections);
            const auto b1 = Clock::now();
            boolMs.push_back(ms(b0, b1)); boolTot += boolMs.back();

            const auto r0 = Clock::now();
            auto m = oct.reconstructSurfaceIncremental();
            const auto r1 = Clock::now();
            reconMs.push_back(ms(r0, r1)); reconTot += reconMs.back();

            const auto l0 = Clock::now();
            TriMesh lod = decimateMesh(*m, 2.0 * oct.voxelSize());
            const auto l1 = Clock::now();
            lodMs.push_back(ms(l0, l1)); lodTot += lodMs.back();

            fullTri = m->triangles.size(); fullVert = m->vertices.size();
            lodTri = lod.triangles.size(); lodVert = lod.vertices.size();
            if (cuts.size() <= 62)
                std::printf("  step %2zu: bool %.2f ms  recon %.2f ms  lod %.2f ms  tri %zu->%zu  vert %zu->%zu\n",
                            boolMs.size(), boolMs.back(), reconMs.back(), lodMs.back(),
                            fullTri, lodTri, fullVert, lodVert);
        }
        auto stat = [](std::vector<double>& v) {
            std::sort(v.begin(), v.end());
            return std::make_pair(v[v.size() / 2], v.back());
        };
        const auto bs = stat(boolMs), rs = stat(reconMs), ls = stat(lodMs);
        std::printf("  boolean : total %.1f ms | median %.2f  max %.2f ms/step\n",
                    boolTot, bs.first, bs.second);
        std::printf("  recon   : total %.1f ms | median %.2f  max %.2f ms/step  (增量/dirty-leaf)\n",
                    reconTot, rs.first, rs.second);
        std::printf("  lod     : total %.1f ms | median %.2f  max %.2f ms/step  (顶点聚类抽稀,2×voxel)\n",
                    lodTot, ls.first, ls.second);
        std::printf("  mesh    : 最终 full %zu tri / %zu vert  ->  lod %zu tri / %zu vert  (tri %.1f%% / vert %.1f%%)\n",
                    fullTri, fullVert, lodTri, lodVert,
                    fullTri ? 100.0 * double(lodTri) / double(fullTri) : 0.0,
                    fullVert ? 100.0 * double(lodVert) / double(fullVert) : 0.0);
        return 0;
    }

    if (bench || bench3) {
        // ---- 三轴:130x70x30 + Φ6 平底刀 FL15,论文分辨率(粗 0.508mm → 细 0.127mm) ----
        SimOptions o3;
        o3.maxDepth = 8;
        o3.stepSize = 0.5;
        o3.arcSegments = 12;
        runThesisCase("3-axis thesis case (flat D6, 130x70x30, 0.508->0.127mm)",
                      makeBox({0, 0, 0}, {130, 70, 30}),
                      {makeTool(6.0, 0.0, 0.0, 15.0, 20.0)},
                      make3AxisPocket(3, 4.0), o3, 4, 100, 1.43, 14.0,
                      {{Vec3{30, 20, 28}, true}, {Vec3{100, 20, 28}, true},
                       {Vec3{65, 25, 22}, true}, {Vec3{30, 18, 26}, true},
                       {Vec3{30, 20, 24}, false}, {Vec3{5, 5, 15}, false},
                       {Vec3{65, 35, 22}, false}, {Vec3{120, 60, 28}, false}});
    }

    if (bench || bench5) {
        // ---- 五轴:116x102x46 + Φ6 球头刀 FL10,论文分辨率(粗 0.453mm → 细 0.113mm) ----
        SimOptions o5;
        o5.maxDepth = 8;
        o5.stepSize = 0.5;
        o5.arcSegments = 12;
        // #1 (58,51,42) 与 #3 (30,51,42) 位于斜置球头扫掠体内部(精确 sweptToolSdf ≈ -2.17),
        // 经 applyCut 内部扫掠体细分(interior-cut 修复)后必须为空。
        runThesisCase("5-axis thesis case (ball D6, 116x102x46, 0.453->0.113mm)",
                      makeBox({0, 0, 0}, {116, 102, 46}),
                      {makeTool(6.0, 3.0, 0.0, 10.0, 20.0)},
                      make5AxisSweep(60, 40.0), o5, 4, 100, 1.67, 34.0,
                      {{Vec3{10, 51, 41}, true}, {Vec3{58, 51, 42}, true},
                       {Vec3{106, 51, 41}, true}, {Vec3{30, 51, 42}, true},
                       {Vec3{10, 51, 20}, false}, {Vec3{5, 5, 5}, false},
                       {Vec3{10, 20, 20}, false}, {Vec3{20, 51, 38}, false}});
    }

    if (benchS || quickS) {
        // ---- 经典 S 试件(S 件)五轴:200x80x40 + Φ6 球头刀,沿 S 形中心线铣曲面槽,刀轴连续摆动 ----
        SimOptions os;
        os.maxDepth = benchS ? 8 : 7;
        os.stepSize = 0.5;
        os.arcSegments = 12;
        const int nBrick = benchS ? 4 : 2;
        runThesisCase(benchS ? "S-specimen 5-axis (ball D6, 200x80x40, S-slot)"
                             : "S-specimen 5-axis (quick, maxDepth=7)",
                      makeBox({0, 0, 0}, {200, 80, 40}),
                      {makeTool(6.0, 3.0, 0.0, 10.0, 20.0)},
                      make5AxisS(benchS ? 120 : 60), os, nBrick, 100, 1.67, 34.0,
                      {{Vec3{100, 40, 37}, true}, {Vec3{60, 58, 37}, true},
                       {Vec3{140, 22, 37}, true}, {Vec3{100, 40, 30}, false},
                       {Vec3{100, 8, 37}, false}, {Vec3{100, 72, 37}, false},
                       {Vec3{10, 40, 37}, false}, {Vec3{190, 40, 37}, false}});
    }

    if (!bench && !bench3 && !bench5 && !benchS && !quickS) {
        // ---- quick:三轴小规模(ctest 默认,maxDepth=6) ----
        SimOptions o;
        o.maxDepth = 6;
        o.stepSize = 0.5;
        o.arcSegments = 12;
        runThesisCase("3-axis thesis case (quick, maxDepth=6)", makeBox({0, 0, 0}, {130, 70, 30}),
                      {makeTool(6.0, 0.0, 0.0, 15.0, 20.0)},
                      make3AxisPocket(2, 5.0), o, 2, 100, 1.43, 14.0,
                      {{Vec3{30, 20, 28}, true}, {Vec3{100, 20, 28}, true},
                       {Vec3{65, 25, 22}, true}, {Vec3{30, 18, 26}, true},
                       {Vec3{30, 20, 24}, false}, {Vec3{5, 5, 15}, false},
                       {Vec3{65, 35, 22}, false}, {Vec3{120, 60, 28}, false}});
    }

    std::printf("\n%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
