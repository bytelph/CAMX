#pragma once

// Dexel 一维布尔(论文 4.2.1.4, 图 4-9)。
// TriDexel 模型沿固定采样方向的布尔运算可简化为:扫掠体在该方向上的深度区间
// (Hbot, Htop) 与 Dexel 链表节点 (start, end) 的一维线段差运算(减材)。
// 5 类情况(图 4-9):
//   1. 节点被扫掠体区间完全覆盖 → 整段删除;
//   2. 左端被覆盖(截断 start)→ [Htop, end];
//   3. 右端被覆盖(截断 end)  → [start, Hbot];
//   4. 中间被挖空(分裂)      → [start, Hbot] + [Htop, end];
//   5. 无交集                 → 原样保留。
// 保持 Qt-free / 无 OCCT / 无 OpenVDB。

#include "Sim/tri_dexel.h"

#include <utility>
#include <vector>

namespace camx::sim {

// 对一条升序、互不重叠的 Dexel 区间链执行差运算:从实体区间中减去 [hbot, htop]。
// hbot >= htop 视为空切段(不变)。返回差运算后的区间集合(仍升序、互不重叠)。
std::vector<std::pair<double, double>> dexelSubtractSegments(
    const std::vector<std::pair<double, double>>& segments,
    double hbot, double htop);

// 对 DexelArray 的 (i,j) 射线执行差运算并就地重建该射线链表(利用链表 O(1) 增删:
// 复用已有节点重写 start/end 与 next,仅在「分裂」等需要更多节点时追加新节点)。
// 返回值:true 表示该射线链表发生了实际变化(有节点被删除/截断/分裂)。
// 说明:被删除的节点保留在 owned 池中直到下一次 clear(),不产生悬垂指针。
bool dexelArraySubtract(DexelArray& arr, int i, int j, double hbot, double htop);

} // namespace camx::sim
