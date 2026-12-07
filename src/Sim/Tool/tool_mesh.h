#pragma once

// 刀具表面三角网格(技术方案 §6.2):把回转母线绕 +Z 等角回转生成(含底/顶封盖)。
// 每个顶点携带其所属母线段 segmentId(方案 §6.2「网格顶点应携带 segmentId」),
// Phase 3 回转母线解析修正使用。

#include "Sim/Common/sim_types.h"
#include "Sim/Tool/revolved_profile.h"

#include <cstdint>
#include <vector>

namespace camx::sim {

struct ToolMesh {
    TriMesh mesh;                             // 顶点 + 三角形
    std::vector<std::uint32_t> vertexSegmentId; // 每顶点所属母线段 id
    Aabb bounds;                              // 网格 AABB(工件局部=ToolLocal)
};

// 绕 +Z 回转母线。angularSubdiv = 回转等分数;arcSubdiv = 圆弧段采样数。
ToolMesh revolveProfile(const ToolProfile& profile, int angularSubdiv, int arcSubdiv);

// 按弦高容差(mm)自动确定方位 / 圆弧离散:球头、圆角等圆弧部分的偏差不超过
// chordTolerance。用于显示与 CPU 离散采样,避免固定 32/8 带来的棱面。
ToolMesh revolveProfileWithTolerance(const ToolProfile& profile, double chordTolerance);

} // namespace camx::sim
