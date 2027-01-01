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
//    同簇四角还必须与同一平面相容:四条 cell 边的深度差与双线性扭曲(d0+d3−d1−d2)
//    都不超过该容差。真实台阶(如 1.0 mm 网格上的 2 mm 槽壁)违反该条件,不连成斜
//    quad,该单元此方向不出 cap,由更接近法向的方向补片;45° 对角平面(四角深度跨度
//    可达 2×cell,但每条边差只有 1×cell)仍正常成面。
// Qt-free / 无 OCCT / 无第三方依赖。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Surface/surface_mesh.h"

#include <memory>
#include <string>
#include <vector>

namespace camx::sim {

// 表面提取路径。PillarCaps:现有「三向 cap 端点匹配 + 合并」基线;
// UnifiedBoundaryLoop:统一网格边拓扑 + 边界环重建(算法文档 V1.0)。
enum class SurfaceExtractionMode {
    PillarCaps,
    UnifiedBoundaryLoop,
    // 连续曲面刀路：仅连接共享 Dexel 交点，禁止逐格推断台阶和锐棱。
    SmoothBoundaryLoop,
    // 机床预览：保留可信的法向交线，简化块内平坦区域。
    MachineBoundaryLoop,
};

class StockSurfaceIndex;

struct SurfaceReconstructionConfig {
    // 提取路径。默认使用统一网格边拓扑 + 边界环(FastPath 的共享顶点/边界一致性
    // 尚未接入,故当前所有边界单元都走边界环);统一 lattice 不可派生时保留警告并
    // 回退到四棱柱 cap 基线。PillarCaps 保留为对照/回退路径。
    SurfaceExtractionMode extraction = SurfaceExtractionMode::UnifiedBoundaryLoop;
    // 相邻射线区间端点匹配的绝对容差(§9.3)。轴对齐面片端点深度完全一致时由此容差匹配。
    double intervalMatchEpsilon = 1e-9;

    // 端点匹配的坡度容差:同一连续面片在单元内相邻射线(即 cell 边)上的深度差
    // ≤ matchSlopeTolerance * 单元格边长;双线性扭曲 d0+d3−d1−d2 也用同一容差。
    //
    // 默认 1.5:对任意平面,取法向最大的分量作为采样轴时,两条切向坡度都 ≤ 1,
    // 即每条 cell 边差 ≤ 1×cell,故 1.5 已保证三向互补覆盖所有平面并留 50% 余量;
    // 而 2.0 会把深度差 2×cell 的真实台阶(如 1.0 mm 网格上 2 mm 铣槽壁)当成
    // 63° 斜面连成跨台阶 quad。只按「四角总跨度」收紧会误伤 45° 对角平面
    // (其跨度天然可达 2×cell),所以判据落在边差 + 扭曲上,而不是 max−min。
    double matchSlopeTolerance = 1.5;
    std::shared_ptr<const StockSurfaceIndex> stockReference;
};

struct ReconstructionResult {
    SurfaceMesh mesh;
    std::vector<std::string> warnings; // 复杂拓扑 / 匹配歧义 / 网格过小等诊断(§9.9)
};

struct BoundaryCellCache;

class DexelSurfaceReconstructor {
public:
    explicit DexelSurfaceReconstructor(const GeometryTolerance& tol = {},
                                       const SurfaceReconstructionConfig& cfg = {});

    // 三向互补重建(§9.4/§9.5):X/Y/Z 各向顶/底面片 → 可靠性筛选 → 焊接去重合并。
    // clipBounds 非空时,只保留质心落在该 AABB 内的候选面片(Chunk 局部重建用;调用方
    // 通常把 Chunk AABB 外扩一个采样单元,避免边界面片丢失)。
    ReconstructionResult reconstruct(const TriDexelModel& model) const;
    ReconstructionResult reconstruct(const TriDexelModel& model,
                                     const Aabb* clipBounds,
                                     const Aabb* stockBounds = nullptr,
                                     BoundaryCellCache* cache = nullptr) const;

    // 仅单方向重建(含筛选),便于单元测试逐轴验证补片与法线筛选(§9.5)。
    ReconstructionResult reconstructAxis(const DexelGrid& grid, DexelAxis axis) const;

private:
    ReconstructionResult reconstructPillarCaps(const TriDexelModel& model,
                                               const Aabb* clipBounds) const;

    GeometryTolerance tol_;
    SurfaceReconstructionConfig cfg_;
};

} // namespace camx::sim
