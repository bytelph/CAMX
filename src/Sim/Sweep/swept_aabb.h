#pragma once

// 扫掠体包围盒(技术方案 §5.4):刀具局部 AABB 的 8 个角点经各位姿变换后的并集。

#include "Sim/Common/sim_types.h"
#include "Sim/NC/tool_pose.h"

#include <vector>

namespace camx::sim {

// toolLocalAabb:刀具在 ToolLocal 下的 AABB(通常取 ToolMesh::bounds)。
// margin:向外扩展的安全余量(mm)。
Aabb computeSweptAabb(const Aabb& toolLocalAabb, const std::vector<ToolPose>& poses,
                      double margin = 0.0);

} // namespace camx::sim
