#pragma once

// Dexel 一维材料区间与区间集合操作(技术方案 §3.2、§8.2)。
// 一条 Dexel 射线上,材料以零个或多个「进入/离开」深度区间表示;所有区间按起点
// 升序排列且互不重叠(允许在 mergeEpsilon 内相邻)。

#include "Sim/Common/geometry_tolerance.h"

#include <vector>

namespace camx::sim {

// 单个材料区间:沿 Dexel 射线的进入深度 begin 与离开深度 end,不变量 begin < end。
struct DexelInterval {
    double begin = 0.0;
    double end = 0.0;
};

using DexelIntervals = std::vector<DexelInterval>;

// 是否为合法区间(有限且 begin < end)。
bool isValidInterval(const DexelInterval& iv);

// 排序并按 mergeEps 归并相邻 / 重叠区间;原地修改。丢弃非法区间。
void sortAndMerge(DexelIntervals& intervals, double mergeEps);

// 校验区间集合:已按 begin 升序、无非法区间、无重叠(允许 mergeEps 容差)。
bool validateIntervals(const DexelIntervals& intervals, const GeometryTolerance& tol);

// 一维区间差:workpiece \ sweep(减材,技术方案 §8.2 双指针算法)。
// 前置条件:workpiece 与 sweep 均已排序 / 归并(否则结果未定义)。
// 返回差运算后的区间集合(已排序 / 归并,短于 minIntervalLength 的碎片被丢弃)。
DexelIntervals subtractIntervals(const DexelIntervals& workpiece,
                                 const DexelIntervals& sweep,
                                 const GeometryTolerance& tol);

// 两个区间集合在 eps 容差内是否一致(用于判定射线是否「实际变化」)。
bool intervalsEqual(const DexelIntervals& a, const DexelIntervals& b, double eps);

} // namespace camx::sim
