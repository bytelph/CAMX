// M1 数据模型单元测试:TriDexel 三向初始化 + 刀具库/表面网格 + 位姿 LERP + 一体化数据管理层。
// 运行:cmake --build build --target test_sim_data_model 后执行,或 ctest -R sim.data_model。

#include "Sim/instruction.h"
#include "Sim/sim_data_model.h"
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

    // 1) TriDexel:20³ 立方体,N=16(DexelLength=20,UL=1.25)
    {
        const TriMesh box = makeCube({0, 0, 0}, {20, 20, 20});
        TriDexelModel m;
        m.init(box, 16);

        // Z 向中心射线 (i=8→x=10, j=8→y=10):深度应为 [0,20]
        const DexelNode* nz = m.node(Dir::Z, 8, 8);
        CHECK(nz != nullptr);
        if (nz) {
            CHECK(std::fabs(nz->start - 0.0) < 1e-6);
            CHECK(std::fabs(nz->end - 20.0) < 1e-6);
            CHECK(nz->next == nullptr);
        }
        CHECK(m.isInside(Dir::Z, 8, 8, 10.0));
        CHECK(!m.isInside(Dir::Z, 8, 8, -1.0));
        CHECK(!m.isInside(Dir::Z, 8, 8, 25.0));

        // X/Y 向中心也应内部(三向互补)
        CHECK(m.isInside(Dir::X, 8, 8, 10.0));
        CHECK(m.isInside(Dir::Y, 8, 8, 10.0));

        // 体积:对齐立方体时 Σ(end-start)·UL² 精确等于 20³
        const double vol = m.volume();
        CHECK(std::fabs(vol - 8000.0) < 80.0);
        std::printf("  TriDexel volume = %.2f (expect 8000)\n", vol);
    }

    // 2) 刀具:五参数 → 回转母线 → 表面网格(五种形态均闭合)
    {
        const Tool flat = makeTool(4.0, 0.0, 0.0, 10.0, 12.0);      // 平底
        const Tool corner = makeTool(4.0, 0.5, 0.0, 10.0, 12.0);    // 圆角
        const Tool ball = makeTool(4.0, 2.0, 0.0, 2.0, 8.0);        // 球头(2R=D)
        const Tool taper = makeTool(4.0, 0.5, 0.2, 8.0, 12.0);      // 锥度圆角
        const Tool taperFlat = makeTool(4.0, 0.0, 0.2, 8.0, 12.0);  // 平底锥形
        CHECK(!flat.profile.empty());
        CHECK(!corner.profile.empty());
        CHECK(!ball.profile.empty());
        CHECK(!taper.profile.empty());
        CHECK(!taperFlat.profile.empty());

        // 圆角铣刀(A=0):底平面半径 = D/2 - R = 1.5
        CHECK(std::fabs(corner.profile.front().p1.x - 1.5) < 1e-9);

        // 表面网格非空且含三角形
        const TriMesh surf = generateToolSurfaceMesh(taper, 24);
        CHECK(surf.vertices.size() > 0u);
        CHECK(surf.triangles.size() > 0u);
        std::printf("  taper tool surface: %zu verts, %zu tris\n",
                    surf.vertices.size(), surf.triangles.size());
    }

    // 3) 位姿 LERP(式 3-20)与 MRR
    {
        const Posture a{{0, 0, 0}, {0, 0, 1}};
        const Posture b{{10, 0, 0}, {1, 0, 0}};
        const Posture mid = lerpPosture(a, b, 0.5);
        CHECK(std::fabs(mid.position.x - 5.0) < 1e-9);
        const double invSqrt2 = 1.0 / std::sqrt(2.0);
        CHECK(std::fabs(mid.direction.x - invSqrt2) < 1e-9);  // (1,0,1) 归一化
        CHECK(std::fabs(mid.direction.z - invSqrt2) < 1e-9);

        CHECK(std::fabs(materialRemovalRate(100.0, 5.0) - 20.0) < 1e-9);
    }

    // 4) 一体化数据管理层
    {
        SimDataModel model;
        const TriMesh stock = makeCube({0, 0, 0}, {20, 20, 20});
        model.initStock(stock, 5, 16);

        std::vector<Tool> tools = {makeTool(4.0, 0.0, 0.0, 10.0, 10.0),
                                   makeTool(6.0, 0.0, 0.0, 10.0, 10.0)};
        tools[0].toolNumber = 1;
        tools[1].toolNumber = 7;
        model.setTools(std::move(tools));

        CHECK(model.toolIndexByNumber(1) == 0);
        CHECK(model.toolIndexByNumber(7) == 1);
        CHECK(model.toolIndexByNumber(3) == -1);
        CHECK(model.tools().byNumber(7) != nullptr);
        CHECK(model.tools().byNumber(7)->diameter == 6.0);

        model.setProgram({{InstructionType::ChangeTool, {}, 0.0, 1}});
        CHECK(model.program().size() == 1u);
        CHECK(model.program()[0].toolNo == 1);

        CHECK(std::fabs(model.stockVolume() - 8000.0) < 80.0);
    }

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
