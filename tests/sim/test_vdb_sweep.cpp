// M2.3 VDB 扫掠体距离场测试:体素对齐(式4-24/4-25)+ 窄带填充 + 内部洪泛。
// 仅 CAMX_WITH_OPENVDB=ON 时构建;运行:ctest -R sim.vdb_sweep。

#include "Sim/instruction.h"
#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"
#include "Sim/vdb_sweep.h"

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

int main() {
    using namespace camx::sim;

    // 工件 [0,32]³,maxDepth=5 → 体素 32/2^5 = 1.0mm。
    const Aabb stock{{0, 0, 0}, {32, 32, 32}};

    // 平底铣刀:直径 12(R=6)、长 12;沿 +X 从 x=8 扫到 x=20,刀轴 +Z。
    // 扫掠体 = 圆柱:中心线 (y=16,z=16),半径 6,x∈[8,20]。
    const Tool tool = makeTool(12.0, 0.0, 0.0, 12.0, 12.0);
    const Posture from{{8, 16, 10}, {0, 0, 1}};
    const Posture to{{20, 16, 10}, {0, 0, 1}};

    VdbSweptVolume sv;
    sv.build(tool, from, to, stock, 5, /*stepSize*/0.5, /*narrowBandVoxels*/3.0);

    CHECK(!sv.empty());
    CHECK(std::fabs(sv.voxelSize() - 1.0) < 1e-12);

    // SVboundBox 对齐(式 4-25):raw 扫掠盒 x∈[2,26] → 对齐盒向外扩半体素 x∈[1.5,27.5]。
    CHECK(sv.bounds().min.x < 2.0);   // 1.5
    CHECK(sv.bounds().max.x > 26.0);  // 27.5

    // 扫掠体表面(z=16+6=22):距离 ≈ 0
    const double dSurf = sv.sampleSdf({14, 16, 22});
    CHECK(std::fabs(dSurf) < 1.0);

    // 表面内侧 1mm(z=21):SDF ≈ -1(窄带内精确值)
    const double dNearIn = sv.sampleSdf({14, 16, 21});
    CHECK(dNearIn < 0.0);
    CHECK(dNearIn > -2.0);

    // 深内部(中心线,距表面 6mm > 窄带 3mm):经内部洪泛应为负背景
    const double dCore = sv.sampleSdf({14, 16, 16});
    CHECK(dCore < -2.0);

    // 远外部(z=30,距表面 8mm):正值(背景)
    const double dOut = sv.sampleSdf({14, 16, 30});
    CHECK(dOut > 0.0);

    std::printf("  VDB swept: voxelSize=%.3f activeVoxels=%llu, SDF(surf)=%.4f, "
                "SDF(nearIn)=%.4f, SDF(core)=%.4f, SDF(out)=%.4f\n",
                sv.voxelSize(), (unsigned long long)sv.grid().activeVoxelCount(),
                dSurf, dNearIn, dCore, dOut);

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
