#include "Sim/static_subdivide.h"

#include "Sim/bvh.h"
#include "Sim/distance_field.h"
#include "Sim/marching_cubes.h"
#include "Sim/sweep.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>

namespace camx::sim {

namespace {

// 在点 p 重算精确 SDF:max(毛坯 SDF, 各切削段的最大切入)。
// 即 SDF(p) = max(signedDistance(stock,p), max_i(-sweptToolSdf(cut_i,p)))。
// 等价于论文式 4-26 逐段累积 + 式 4-27 的 min_i(−SDF_SV)。
double refineSdf(const Vec3& p, const TriangleBvh& stockBvh,
                 const std::vector<SweptCut>& cuts, double stepSize,
                 bool slerpDirections) {
    double d = stockBvh.signedDistance(p);
    for (const SweptCut& c : cuts) {
        const double cut = sweptToolSdf(c.tool, c.from, c.to, stepSize, p, slerpDirections);
        d = std::max(d, -cut);
    }
    return d;
}

// 基础网格单元 (i,j,k) 是否为表面单元:8 角 SDF 既有内(v<0)又有外/表面(v>=0)。
// 判定与 marching cubes 的 cubeIndex 位测试完全一致(v=0 视作外/表面),
// 否则位于网格边界上的毛坯外表面(角点 SDF 恰为 0)会被漏掉。
bool isSurfaceCell(const SdfGrid& grid, int i, int j, int k) {
    bool hasIn = false, hasOut = false;
    for (int dz = 0; dz <= 1; ++dz)
        for (int dy = 0; dy <= 1; ++dy)
            for (int dx = 0; dx <= 1; ++dx) {
                const double v = grid.value(i + dx, j + dy, k + dz);
                if (v < 0.0) hasIn = true;
                else hasOut = true;
            }
    return hasIn && hasOut;
}

} // namespace

TriMesh staticSubdivide(const SdfGrid& baseGrid, const TriMesh& stock,
                        const std::vector<SweptCut>& cuts, int subdivN,
                        double stepSize, bool slerpDirections) {
    TriMesh out;
    const int res = baseGrid.resolution();
    if (res <= 0 || subdivN < 2) return out;

    const double cell = baseGrid.cellSize();
    const int np = subdivN + 1;
    const TriangleBvh stockBvh(stock);  // 预建 BVH 加速毛坯精确 SDF 重算

    // 只细分窄带内的表面单元(Empty/Solid 单元不产生表面,跳过 —— 窄带跳过)。
    // 各表面单元相互独立,扁平化后并行(OpenMP 可选);合并写入用临界区保护。
    const std::ptrdiff_t resN = std::ptrdiff_t(res);
    const std::ptrdiff_t totalCells = resN * resN * resN;
#ifdef _OPENMP
#pragma omp parallel for schedule(dynamic)
#endif
    for (std::ptrdiff_t cellIdx = 0; cellIdx < totalCells; ++cellIdx) {
        const int i = int(cellIdx / (resN * resN));
        const int j = int((cellIdx / resN) % resN);
        const int k = int(cellIdx % resN);
        if (!isSurfaceCell(baseGrid, i, j, k))
            continue;

        const Vec3 brickOrigin = baseGrid.gridPoint(i, j, k);
        // 每单元独立缓冲(并行时线程安全,避免共享写)
        std::vector<double> brick(std::size_t(np) * np * np);
        for (int mi = 0; mi <= subdivN; ++mi)
            for (int mj = 0; mj <= subdivN; ++mj)
                for (int mk = 0; mk <= subdivN; ++mk) {
                    const Vec3 p = brickOrigin +
                        Vec3(cell * double(mi) / double(subdivN),
                             cell * double(mj) / double(subdivN),
                             cell * double(mk) / double(subdivN));
                    brick[(std::size_t(mi) * np + mj) * np + mk] =
                        refineSdf(p, stockBvh, cuts, stepSize, slerpDirections);
                }

        TriMesh part = marchingCubes(brick, subdivN, brickOrigin,
                                     cell / double(subdivN), 0.0);
#ifdef _OPENMP
#pragma omp critical
#endif
        {
            const uint32_t base = uint32_t(out.vertices.size());
            for (const Vec3& v : part.vertices)
                out.vertices.push_back(v);
            for (const auto& t : part.triangles)
                out.triangles.push_back({base + t[0], base + t[1], base + t[2]});
        }
    }
    return out;
}

} // namespace camx::sim
