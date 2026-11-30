// M1.3 VDB 工件模型测试:STL → meshToLevelSet 体素化 + 距离场填充 + 与一体化数据管理层集成。
// 仅 CAMX_WITH_OPENVDB=ON 时构建;运行:ctest -R sim.vdb。

#include "Sim/sim_data_model.h"
#include "Sim/sim_types.h"
#include "Sim/vdb_model.h"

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

    // 1) 20³ 立方体,体素 0.5mm → meshToLevelSet 窄带距离场
    {
        const TriMesh box = makeCube({0, 0, 0}, {20, 20, 20});
        VdbStockModel vdb;
        vdb.initialize(box, 0.5);

        CHECK(!vdb.empty());
        CHECK(std::fabs(vdb.voxelSize() - 0.5) < 1e-12);
        CHECK(vdb.grid().activeVoxelCount() > 0);

        // 深内部:负距离
        const double dIn = vdb.sampleSdf({10, 10, 10});
        CHECK(dIn < 0.0);

        // 表面附近(z=0 面):距离接近 0(体素 0.5,容差取半体素)
        const double dSurf = vdb.sampleSdf({10, 10, 0.0});
        CHECK(std::fabs(dSurf) < 0.5);

        // 远外部:正值(窄带外为背景值 > 0)
        const double dOut = vdb.sampleSdf({30, 10, 10});
        CHECK(dOut > 0.0);

        std::printf("  VDB: activeVoxels=%llu, SDF(in)=%.4f, SDF(surf)=%.4f, SDF(out)=%.4f\n",
                    (unsigned long long)vdb.grid().activeVoxelCount(),
                    dIn, dSurf, dOut);
    }

    // 2) 一体化数据管理层集成:initStock 同时构建 VDB 模型
    {
        SimDataModel model;
        const TriMesh stock = makeCube({0, 0, 0}, {20, 20, 20});
        model.initStock(stock, 5, 16);

        CHECK(!model.vdb().empty());
        CHECK(model.vdb().sampleSdf({10, 10, 10}) < 0.0);
    }

    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
