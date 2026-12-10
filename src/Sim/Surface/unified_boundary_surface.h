#pragma once

// Tri-Dexel 统一边界拓扑驱动的表面重建(算法文档 V1.0)。
//
// 与现有「各方向端点深度聚类 cap」路径并列的一条提取路径:
//   - X/Y/Z 三组 Dexel 不再各自输出完整表面,而是只在各自方向的网格边上提供
//     边界交点(算法文档 §6.1/§6.2);
//   - 交点以统一整数网格边 + 归一化参数唯一定位,进入同一个顶点缓存,跨单元共享
//     (§3.5/§6.4);
//   - 8 角占用混合的网格单元识别为边界单元(§5.2),按 6 个面的角点占用提取边界
//     线段,追踪成闭合边界环(§7),再做约束三角剖分(§9)。
//
// 当前实现范围(V1.0 第一版,对应文档 §10.4 阶段 A):
//   - 边界单元全部走边界环路径;正常单元(8 角占用一致)不生成表面。暂不实现
//     PillarFastPath 融合;
//   - 数据规则化用最小实现:OCCUPIED = 任一方向 Dexel 区间穿过的并集(§4.1);
//     混合边交点取朝向空气一侧的端点,端点恰在网格节点时按相邻边共享;三向占用
//     不一致且该边无端点时钳制到占用侧网格节点(对应 Rule 1/3 的零长度延伸);
//   - 暂不实现文档 §8 的 Normal Refinement(当前 Dexel 节点没有法向量):顶点沿用
//     Dexel 端点原始位置,三角形外法向由 8 角占用场的三线性梯度显式定向。重合于
//     网格节点的交点通过最终顶点缓存按位置归并,满足「同一几何交点一个顶点 ID」
//     (§11.1);4 交叉面用面法向方向 Dexel 标量的双线性鞍点判决(§7.4)。
//
// Qt-free / 无 OCCT / 无第三方依赖。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Surface/surface_mesh.h"

#include <cstddef>
#include <string>

namespace camx::sim {

struct ReconstructionResult; // dexel_surface_reconstructor.h

struct UnifiedBoundaryStats {
    std::size_t candidateCells = 0;   // 参与检测的网格单元数
    std::size_t boundaryCells = 0;    // 8 角占用混合的边界单元
    std::size_t invalidCells = 0;     // 边交点缺失 / 环不闭合 / 剖分失败而跳过的单元
    std::size_t ambiguousFaces = 0;   // 4 交叉面走渐近判决的数量
    std::size_t clampedEdgeNodes = 0; // 占用不一致时钳制到网格节点的交点
    std::size_t boundaryLoops = 0;
    std::size_t triangles = 0;
};

class UnifiedBoundaryReconstructor {
public:
    explicit UnifiedBoundaryReconstructor(const GeometryTolerance& tol = {});

    // 成功返回 true 并填充 out(含 warnings/诊断)。返回 false 表示统一网格无法从
    // 现有三向 Dexel 派生(原点/步长/计数不一致)或输入退化;out.warnings 给出原因,
    // 调用方应回退到四棱柱 cap 路径。
    bool build(const TriDexelModel& model, const Aabb* clipBounds,
               ReconstructionResult& out, UnifiedBoundaryStats* stats = nullptr) const;

private:
    GeometryTolerance tol_;
};

} // namespace camx::sim
