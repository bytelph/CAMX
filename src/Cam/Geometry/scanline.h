#pragma once

// 扫描线（平行）刀路生成（方案 §7.2）。
//
// 输入：一组闭合环（外环 + 孔，方向不限，按奇偶规则求内部区间）。
// 输出：按顺序排列的 2D 线段；zigzag=true 时相邻行方向交替。

#include "Cam/Core/cam_math.h"

#include <vector>

namespace camx::cam {

struct ScanSegment {
    Vec2 start;
    Vec2 end;
};

std::vector<ScanSegment> scanlinePasses (const std::vector<std::vector<Vec2>>& loops,
                                         double angleRad, double spacing, bool zigzag);

bool pointInLoops(const Vec2& p, const std::vector<std::vector<Vec2>>& loops);

double loopArea(const std::vector<std::vector<Vec2>>& loops);

} // namespace camx::cam
