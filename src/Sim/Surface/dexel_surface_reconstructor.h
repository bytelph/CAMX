#pragma once

// 三向 Dexel 四棱柱表面重建(技术方案 §9 / 论文 2.4.1)。Phase 4。
//
// 流程:对每个方向独立执行「端点提取(§9.2)+ 相邻射线区间匹配(§9.3)+ 候选四棱柱
// 顶/底面片生成」,再按面片法向与采样方向夹角的可靠性阈值筛选(§9.5),最后三向补片
// 焊接顶点、去重、计算法向(§9.6)并输出 SurfaceMesh 供拓扑校验(§9.7)。
//
// 关键设计(见 .cpp 注释):
//  - 每方向只生成「顶(end)/底(begin)」cap 面片,不生成侧面;侧面由其余两向互补(论文 2.4.1)。
//  - 区间匹配按**端点深度聚类**而非区间序号(§9.3),能正确处理某角区间缺失 / 多区间
//    导致的序号错位;匹配容差 = max(intervalMatchEpsilon, matchSlopeTolerance * 单元格边长)。
// Qt-free / 无 OCCT / 无第三方依赖。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Surface/surface_mesh.h"

#include <string>
#include <vector>

namespace camx::sim {

struct SurfaceReconstructionConfig {
    // 相邻射线区间端点匹配的绝对容差(§9.3)。轴对齐面片端点深度完全一致时由此容差匹配。
    double intervalMatchEpsilon = 1e-9;

    // 端点匹配的坡度容差:同一连续面片在单个单元格内端点深度差
    // ≤ matchSlopeTolerance * 单元格边长。默认 2.0(坡度 ≤ tan(arctan 2)≈63°):
    // 对光滑曲面,任一点至少有一个方向 |dot(n,axis)| ≥ 1/√3 ≈ 0.577(坡度 ≈1.41 < 2),
    // 故三向互补可保证无裂缝;超过该坡度的面片由更接近法向的另一方向补片捕获。
    double matchSlopeTolerance = 2.0;
};

struct ReconstructionResult {
    SurfaceMesh mesh;
    std::vector<std::string> warnings; // 复杂拓扑 / 匹配歧义 / 网格过小等诊断(§9.9)
};

class DexelSurfaceReconstructor {
public:
    explicit DexelSurfaceReconstructor(const GeometryTolerance& tol = {},
                                       const SurfaceReconstructionConfig& cfg = {});

    // 三向互补重建(§9.4/§9.5):X/Y/Z 各向顶/底面片 → 可靠性筛选 → 焊接去重合并。
    // clipBounds 非空时,只保留质心落在该 AABB 内的候选面片(Chunk 局部重建用;调用方
    // 通常把 Chunk AABB 外扩一个采样单元,避免边界面片丢失)。
    ReconstructionResult reconstruct(const TriDexelModel& model) const;
    ReconstructionResult reconstruct(const TriDexelModel& model,
                                     const Aabb* clipBounds) const;

    // 仅单方向重建(含筛选),便于单元测试逐轴验证补片与法线筛选(§9.5)。
    ReconstructionResult reconstructAxis(const DexelGrid& grid, DexelAxis axis) const;

private:
    GeometryTolerance tol_;
    SurfaceReconstructionConfig cfg_;
};

} // namespace camx::sim
