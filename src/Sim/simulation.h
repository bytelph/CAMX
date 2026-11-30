#pragma once

// 仿真编排器(论文第 4~5 章完整流程:CLData 指令 → 逐段切除 → 重建网格)。
// 把「毛坯 + 刀具库 + 指令程序」驱动成最终工件表面网格,是 GUI / MCP / headless 共用的入口。
// 核心数据结构为自适应八叉树 + SDF(OctreeStock),1:1 复现论文主路线。
// 保持 Qt-free / 无 OCCT / 无 OpenVDB。

#include "Sim/instruction.h"
#include "Sim/octree_stock.h"
#include "Sim/tool_profile.h"

#include <vector>

namespace camx::sim {

struct SimOptions {
    int maxDepth = 6;         // 八叉树最大深度(每维 2^maxDepth 体素)
    double errorK = 0.0;      // Face 局部误差合并阈值(<=0 关闭,仅 Empty/Solid 合并)
    double stepSize = 0.5;    // 直线扫掠离散步长(mm)
    int arcSegments = 48;     // 圆弧指令离散为直线段的数目
    int subdivN = 0;          // 静态细分:窄带叶子细分为 subdivN³ 微体素(0/1=关闭,>=2 开启)
    bool slerpDirections = false;  // 刀轴插值:false=LERP(式3-20,默认),true=SLERP
};

struct SimResult {
    TriMesh mesh;        // marching cubes 重建的工件表面(用于显示/导出)
    OctreeStock octree;  // 最终自适应八叉树 + SDF(供后续查询或继续切除)
};

// 圆弧离散为位姿序列(D2):刀尖沿圆心 center、半径 radius 从 startPos 到 endPos,
// 刀轴从 startDir 到 endDir 做 SLERP(五轴圆弧;三轴时二者相等,退化为恒定刀轴)。
// clockwise=true 取反向(大弧),false 取正向(小弧);startPos/endPos 与圆心共线时退化为线性插值。
std::vector<Posture> tessellateArc(const Vec3& center, double radius,
                                   const Vec3& startPos, const Vec3& endPos,
                                   const Vec3& startDir, const Vec3& endDir,
                                   bool clockwise, int segments);

// 把指令程序解析为有序切削段序列(空移/换刀不产生切削;圆弧离散为折线)。
// 暴露给对标基准 / 视口动画做逐段增量切除与计时。
std::vector<SweptCut> buildCutPath(const std::vector<Tool>& tools,
                                   const std::vector<Instruction>& program,
                                   const SimOptions& opt = {});

// 完整仿真:毛坯 + 刀具库 + 指令程序 → 重建网格。
// 指令语义:
//   RapidMove      — 空移(不切除),刀尖定位到 target
//   LinearInterp   — 直线切削:从当前刀位沿直线扫掠到 target
//   CircularInterp — 圆弧切削:按 arcCenter/arcRadius/arcClockwise 离散为直线段切除
//   ChangeTool     — 换刀:切换到 tools[toolNo](无效编号则清空当前刀具)
// 初始刀位 = 原点(0,0,0)、刀轴 +Z;若程序以 RapidMove 起始,则由其确定首个切削起点。
// 未激活刀具时的切削指令被忽略(与真实机床「未装刀不切削」一致)。
SimResult simulate(const TriMesh& stock, const std::vector<Tool>& tools,
                   const std::vector<Instruction>& program,
                   const SimOptions& opt = {});
} // namespace camx::sim
