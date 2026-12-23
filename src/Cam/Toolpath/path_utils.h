#pragma once

// 刀路公共处理链（方案 §9.2 / §9.3）：
//   去重、共线合并、连接（抬刀到安全平面）、进给规划。
// 进退刀由各策略在生成阶段插入（LeadIn/LeadOut 段），这里统一处理跨区域/跨层连接。

#include "Cam/Toolpath/toolpath.h"

#include <string>
#include <vector>

namespace camx::cam {

struct LinkOptions {
    double safeZ = 10.0;        // 安全平面（绝对 Z，工件坐标系）
    double clearanceZ = 20.0;   // 初始/最终退刀平面
    double rapidFeed = 10000.0; // mm/min
    bool retractBetweenPasses = true;
    bool linkWithinSameZ = false;   // true：同层不抬刀，直接切削连接
};

struct FeedPlanOptions {
    double rapidFeed = 10000.0;     // mm/min
    double maxCuttingFeed = 0.0;    // <=0 不限制
    double minCuttingFeed = 1.0;
};

// 在存在断点的相邻段之间插入安全抬刀/下刀连接。
void linkToolpath(Toolpath& path, const LinkOptions& options);

// 删除零长度段、合并共线段。
void smoothToolpath(Toolpath& path, double collinearTolerance = 1e-5);

// 限制并补齐进给率（快速段使用 rapidFeed）。
void planFeedrates(Toolpath& path, const FeedPlanOptions& options);

// 最近点/端点（3 轴；多轴离散段取首末刀位）。
bool toolpathFirstPoint(const Toolpath& path, Vec3& out);
bool toolpathLastPoint(const Toolpath& path, Vec3& out);

} // namespace camx::cam
