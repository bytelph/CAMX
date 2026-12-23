#pragma once

// 单/多区间分类器(设计 §5)。
//
// 判定一段扫掠是否可以「证明」为单区间,从而安全地走 GPU 单区间路径:
//   - 刀具回转母线与轴闭合成凸多边形(profileConvex);
//   - 所有位姿刀轴方向不变(orientationConstant);
//   - 位姿集非空。
//
// 正确性依据:凸刀具 + 姿态不变时,连续扫掠体是凸体沿直线段的 Minkowski 和,
// 仍为凸体,任一射线交为单区间。任一条件不满足都必须保守地走 CPU 精确多区间
// fallback(规则 #7:不得静默用 Bottom/Top 填满中间空隙)。

#include "Sim/NC/tool_pose.h"
#include "Sim/Tool/revolved_profile.h"

#include <string>
#include <vector>

namespace camx::sim {

struct SweepIntervalAnalysis {
    bool singleIntervalProven = false;
    bool profileConvex = false;
    bool orientationConstant = false;
    bool collinearPath = false; // 刀尖路径共线(凸体沿直线 Minkowski 和仍凸)
    std::string reason;         // 第一个失败原因;证明成功时为空。
};

// 回转母线凸性:把母线按弧段细分后与轴闭合成多边形,统一为正向绕序后,
// 检查所有相邻边叉积 >= -turnTolerance 且所有半径 >= -turnTolerance。
// 退化输入(点数 < 3 或面积为 0)返回 false。
bool isProfileConvex(const ToolProfile& profile, double turnTolerance = 1e-9);

// 刀尖位置是否共线(到首尾连线的垂距 <= collinearEpsilon);零长度路径视为共线。
bool isCollinearPosePath(const std::vector<ToolPose>& poses,
                         double collinearEpsilon = 1e-6);

// 仅对一段位姿集有效:凸母线 + 姿态不变 + 刀尖路径共线才证明单区间。
SweepIntervalAnalysis analyzeSweepIntervals(const ToolProfile& profile,
                                            const std::vector<ToolPose>& poses,
                                            double angleEpsilon = 1e-6,
                                            double collinearEpsilon = 1e-6);

} // namespace camx::sim
