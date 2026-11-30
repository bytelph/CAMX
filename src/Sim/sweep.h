#pragma once

// 刀具扫掠体(论文第 4 章:离散建模仿真的切除单元)。
// 沿直线移动的刀具,其扫掠体 = 各采样位姿刀具的并集;扫掠体 SDF = min_{t∈[0,1]} Tool_SDF(p, pose(t))。
// 扫掠体 SDF 用「粗扫描定位各局部极小 + 黄金分割(0.618)细化」的迭代法求全局极小(式 4-22/4-23),
// 不再受 stepSize 离散分辨率限制。

#include "Sim/instruction.h"
#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"

namespace camx::sim {

// 单位向量球面线性插值(最短弧,等价单位四元数 SLERP)。
// a、b 须为单位向量;返回单位向量,并处理平行/反平行退化。
Vec3 slerpDirection(const Vec3& a, const Vec3& b, double t);

// 世界坐标点到刀具的有向距离:把世界点变换到刀具局部系(刀尖为原点,刀轴为 +Z),再套用 toolSdf。
// pose.direction 须为单位矢量,方向约定为「刀尖 → 刀柄」。
double toolSdfAtPose(const Tool& tool, const Posture& pose, const Vec3& worldP);

// 直线扫掠体 SDF(式 4-22):SV_SDF(p) = min_{t∈[0,1]} Tool_SDF(p, 位姿插值(from,to,t))。
// 位姿插值默认 LERP(式 3-20/4-23);slerpDirections=true 时刀轴改 SLERP。
// 二者扫掠出同一几何体(同一大圆弧),仅参数化不同;LERP 是论文默认。
// 求极值用「粗扫描 + 黄金分割」迭代法(替换旧 stepSize 离散取 min),精度与 stepSize 解耦。
double sweptToolSdf(const Tool& tool, const Posture& from, const Posture& to,
                    double stepSize, const Vec3& worldP, bool slerpDirections = false);

// 扫掠体轴对齐包围盒(与 sweptToolSdf 相同位姿插值,取各采样位姿刀具包围盒并集)。
// 注意:不能用于布尔差的网格点裁剪(刀具外部邻近点也受影响),仅作粗裁剪/层级加速用。
Aabb sweptToolBounds(const Tool& tool, const Posture& from, const Posture& to,
                     double stepSize, bool slerpDirections = false);

} // namespace camx::sim
