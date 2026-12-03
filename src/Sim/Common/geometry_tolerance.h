#pragma once

// 全局几何 / 数值容差集中配置(技术方案 §3.4)。
// 所有阈值集中于此,禁止在各算法中散落魔法数。Phase 1 仅使用区间相关字段;
// 其余字段供后续表面重建 / 求交阶段使用。

namespace camx::sim {

struct GeometryTolerance {
    // 射线 / 曲面求交的接触判定容差(Phase 2 GPU 深度、Phase 4 求交使用)
    double intersectionEpsilon = 1e-9;

    // Dexel 区间归并 / 相邻判定容差(Phase 1 布尔差使用)
    double intervalMergeEpsilon = 1e-9;

    // 区间最小有效长度:差运算后短于该长度的碎片被丢弃(Phase 1)
    double minIntervalLength = 1e-9;

    // 跨方向 / 同方向边界顶点焊接容差(Phase 4 使用)
    double vertexWeldEpsilon = 1e-6;

    // 面片可靠性法线夹角余弦阈值(Phase 4 使用)。
    // 技术方案 §9.5:当 abs(dot(n, 采样方向 d)) < 该值时,面片法线与该采样方向近似
    // 垂直,该方向采样对该面不可靠。§3.4 中的 normalAngleThreshold 在此以明确的
    // 余弦量表达,避免语义模糊的「角度阈值」。
    double faceReliabilityCosThreshold = 0.2;

    // 退化三角形面积阈值(Phase 4 使用)
    double degenerateTriangleArea = 1e-12;
};

} // namespace camx::sim
