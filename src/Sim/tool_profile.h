#pragma once

// 基于回转母线的刀具建模(论文第 3.4 节)。
// 刀具是绕刀轴(Z 轴)的回转体,其表面由二维回转母线绕轴旋转生成。
// 母线放在 (r, z) 平面内表达:r = 距刀轴的半径,z = 轴向高度(刀尖在原点,刀轴沿 +Z)。
// 复杂母线被分解为直线 Line 与圆弧 Arc 的首尾相连组合(论文 3.4.1)。

#include "Sim/sim_types.h"

#include <cstdint>
#include <vector>

namespace camx::sim {

// 回转母线的一段(Line / Arc)。
struct ToolSegment {
    enum class Type : uint8_t { Line, Arc };

    Type type = Type::Line;
    Vec2 p0;           // 起点 (r, z)
    Vec2 p1;           // 终点 (r, z)
    Vec2 center;       // Arc: 圆心 (r, z)
    double radius = 0.0;  // Arc: 圆弧半径
    bool ccw = true;   // Arc: 从 p0 到 p1 的扫掠方向(逆时针为 true)

    bool isLine() const { return type == Type::Line; }
    bool isArc() const { return type == Type::Arc; }
};

using ToolProfile = std::vector<ToolSegment>;

// 五参数刀具(论文 2.3 / 3.4):D 刀体直径、R 圆角半径、A 锥角、FL 刃长、L 刀具总长。
// 参数组合对应刀具类型:
//   A=0 且 R=0    -> 平底铣刀
//   A=0 且 2R=D   -> 球头铣刀
//   A=0 且 R!=0   -> 圆角铣刀
//   A!=0 且 R=0   -> 平底锥形铣刀
//   其他          -> 锥度圆角铣刀
struct Tool {
    double diameter = 0.0;      // D 刀体直径
    double cornerRadius = 0.0;  // R 圆角半径(0 <= R <= D/2)
    double taperAngle = 0.0;    // A 锥角(半锥角,弧度,自刀轴度量;0=直柄,正=半径随高度增大)
    double fluteLength = 0.0;   // FL 刃长
    double length = 0.0;        // L 刀具总长(>= FL)
    ToolProfile profile;        // 回转母线(自刀尖到刀顶,首尾相连)

    // 闭合母线的细分折线(圆弧 32 段),makeTool 预建缓存。供 SDF 内外判断做零分配查询
    // (toolSdf 在扫掠体建场/细分的每体素热路径上被调数十次,若每次现场重建会反复分配 + 细分)。
    std::vector<Vec2> profilePolygon;

    // 刀具管理信息(论文 3.4.1:刀具补偿量与刀具编号,用于轨迹调整与多刀切换)
    double compensation = 0.0;  // 刀具补偿量(半径/长度补偿,供后续轨迹调整)
    int toolNumber = -1;        // 刀具编号(T 代码),-1 = 未指定
};

// 由五参数构造刀具并生成回转母线(论文 3.4.1,图 3-26:L1底/A1圆角/L2锥面/L3刀身/L4顶)。
Tool makeTool(double diameter, double cornerRadius, double taperAngle,
              double fluteLength, double length);

// 刀具库(论文 3.4.1 ProfileTool):多把刀具 + 刀具编号 → 索引映射(ToolNumberToIndex)。
struct ToolLibrary {
    std::vector<Tool> tools;

    int indexByNumber(int toolNumber) const;  // 按编号查索引;未找到返回 -1
    const Tool* byNumber(int toolNumber) const;
    Tool* byNumber(int toolNumber);
};

// 由回转母线生成刀具表面三角网格(论文 3.4.2,式 3-17~3-19):
// 母线采样后绕 Z 轴旋转一周,相邻环连接成面;r=0 处为极点(单顶点)。
// 刀具标准坐标系:刀尖在原点、刀轴沿 +Z。
TriMesh generateToolSurfaceMesh(const Tool& tool, int angularSegments = 24);

} // namespace camx::sim
