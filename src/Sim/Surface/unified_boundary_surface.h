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
//     数值误差内(1e-9)落在网格平面上的端点先吸附到平面——布尔/扫掠会把本应在
//     z=18 的端点算成 18±4e-15,不吸附会在平面内侧多出一层占用,使槽底与壁面
//     交界出现多余 Z 交点/斜向凸起面片;混合边交点取朝向空气一侧的端点,端点恰在
//     网格节点时按相邻边共享;三向占用不一致且该边无端点时钳制到占用侧网格节点
//     (对应 Rule 1/3 的零长度延伸);
//   - 轴对齐材料凸角的占用补齐:若一个 raw-air 的 lattice 点同时被相邻射线上的
//     X 向壁面与 Y 向壁面证实(壁面位置等于该点坐标),且材料象限对角点及至少一条
//     相邻边在材料中,则补为 OCCUPIED。布尔/扫掠在壁线上采样时会把恰好落在壁线
//     上的方岛顶角判成空气,补齐后边界单元/交点自然包含该尖角,不需要逐环猜面;
//   - 文档 §8 的 Normal Refinement 实现两部分:①「竖壁尖角恢复」:相邻 X/Y 竖壁
//     交点用同方向 Dexel 相邻射线的端点拟合壁线(要求连续三根射线共线),两壁线求交
//     得到尖角;竖直棱作为强制对角线。②锐棱恢复:用 Dexel 相邻射线的同侧端点做
//     局部二次曲面拟合得到边界节点切平面法向,对法向夹角 > 60° 的相邻边界节点,
//     将两法向平面与所在 cell 面三面求交插入锐棱点,并以同一对平面匹配的细化点
//     连成强制对角线。拟合残差过大/点数不足时保持原始交点;共线退化由局部 T 型
//     接点拆分兜底(§11.3)。当前 Dexel 节点没有持久法向量,不做通用 Apex 平滑;
//   - 顶点沿用 Dexel 端点原始位置,三角形外法向由 8 角占用场的三线性梯度显式定向。
//     重合于网格节点的交点通过最终顶点缓存按位置归并,满足「同一几何交点一个顶点
//     ID」(§11.1);4 交叉面用面法向方向 Dexel 标量的双线性鞍点判决(§7.4)。
//
// Qt-free / 无 OCCT / 无第三方依赖。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Surface/surface_mesh.h"

#include <cstddef>
#include <string>

namespace camx::sim {

class StockSurfaceIndex;
struct ReconstructionResult; // dexel_surface_reconstructor.h

// 单个分块的未焊接三角形。仅在同一任务、同一重建配置下独占复用。
struct BoundaryCellCache {
    struct Cell {
        std::size_t index, end;
    };
    std::vector<double> layout;
    std::vector<std::size_t> ends;
    std::vector<DexelInterval> intervals;
    std::vector<Cell> cells;
    std::vector<Vec3> positions;
    std::size_t reused = 0;
};

struct UnifiedBoundaryStats {
    std::size_t candidateCells = 0;   // 参与检测的网格单元数
    std::size_t boundaryCells = 0;    // 8 角占用混合的边界单元
    std::size_t invalidCells = 0;     // 边交点缺失 / 环不闭合 / 剖分失败而跳过的单元
    std::size_t ambiguousFaces = 0;   // 4 交叉面走渐近判决的数量
    std::size_t clampedEdgeNodes = 0; // 占用不一致时钳制到网格节点的交点
    std::size_t boundaryLoops = 0;
    std::size_t triangles = 0;
    // 失效原因细分(诊断用)
    std::size_t invalidMissingNode = 0; // 边交点缺失/多值/歧义
    std::size_t invalidCrossing = 0;    // 面交点个数异常(非 0/2/4)
    std::size_t invalidDegree = 0;      // 边界邻接度数非 2
    std::size_t invalidLoop = 0;        // 边界环不闭合
    std::size_t invalidTriangulate = 0; // 耳切/剖分失败
    std::size_t refinedCreasePoints = 0; // 法向三面求交恢复的锐棱点数量
    std::size_t normalValidNodes = 0;    // 成功估计局部法向的边界节点
    std::size_t normalInvalidNodes = 0;  // 无法可靠估计法向的边界节点
    std::size_t creaseCandidates = 0;    // 法向强折角候选边
    std::size_t creaseRejected = 0;      // 三面求交被拒绝的候选边
    std::size_t creaseRejectDet = 0;
    std::size_t creaseRejectBounds = 0;
    std::size_t creaseRejectClose = 0;
};

class UnifiedBoundaryReconstructor {
public:
    explicit UnifiedBoundaryReconstructor(const GeometryTolerance& tol = {});

    // 成功返回 true 并填充 out(含 warnings/诊断)。返回 false 表示统一网格无法从
    // 现有三向 Dexel 派生(原点/步长/计数不一致)或输入退化;out.warnings 给出原因,
    // 调用方应回退到四棱柱 cap 路径。
    // stockBounds: 毛坯全局 AABB(可选，chunk 快照裁剪后用于识别毛坯外边界退化 cell)
    bool build(const TriDexelModel& model, const Aabb* clipBounds,
               ReconstructionResult& out, UnifiedBoundaryStats* stats = nullptr,
               const Aabb* stockBounds = nullptr, bool recoverFeatures = true,
               bool machinePreview = false, BoundaryCellCache* cache = nullptr,
               const StockSurfaceIndex* reference = nullptr) const;

private:
    GeometryTolerance tol_;
};

} // namespace camx::sim
