#include "Sim/simulation.h"

#include "Sim/static_subdivide.h"  // SweptCut
#include "Sim/sweep.h"

#include <cmath>
#include <cstdint>

namespace camx::sim {

namespace {

constexpr double kPi = 3.14159265358979323846;

// Rodrigues 旋转:把 v 绕单位轴 axis 旋转 angle 弧度。
Vec3 rotateAround(const Vec3& v, const Vec3& axis, double angle) {
    const Vec3 a = axis.normalized();
    const double c = std::cos(angle), s = std::sin(angle);
    return v * c + a.cross(v) * s + a * (a.dot(v) * (1.0 - c));
}

} // namespace

std::vector<Posture> tessellateArc(const Vec3& center, double radius,
                                   const Vec3& startPos, const Vec3& endPos,
                                   const Vec3& startDir, const Vec3& endDir,
                                   bool clockwise, int segments) {
    const Vec3 u0 = (startPos - center).normalized() * radius;
    const Vec3 u1 = (endPos - center).normalized() * radius;

    std::vector<Posture> pts;
    pts.reserve(segments + 1);
    pts.push_back({startPos, startDir});

    const Vec3 rotAxis = u0.cross(u1);
    const double crossLen = rotAxis.length();
    if (crossLen < 1e-12) {
        // 共线/重合:位置线性插值,刀轴 SLERP
        for (int i = 1; i <= segments; ++i) {
            const double t = double(i) / double(segments);
            pts.push_back({startPos + (endPos - startPos) * t,
                           slerpDirection(startDir, endDir, t)});
        }
        return pts;
    }

    const Vec3 n = rotAxis / crossLen;
    const double minorAngle = std::atan2(crossLen, u0.dot(u1));  // [0, π]
    const double totalAngle = clockwise ? (2.0 * kPi - minorAngle) : minorAngle;
    const double dir = clockwise ? -1.0 : 1.0;

    for (int i = 1; i <= segments; ++i) {
        const double t = double(i) / double(segments);
        const Vec3 r = rotateAround(u0, n, dir * totalAngle * t);
        // 刀轴沿圆弧同步 SLERP(五轴圆弧;三轴时 startDir==endDir,退化为恒定刀轴)
        pts.push_back({center + r, slerpDirection(startDir, endDir, t)});
    }
    return pts;
}

std::vector<SweptCut> buildCutPath(const std::vector<Tool>& tools,
                                   const std::vector<Instruction>& program,
                                   const SimOptions& opt) {
    std::vector<SweptCut> cuts;
    Posture current{{0, 0, 0}, {0, 0, 1}};  // 初始刀位
    const Tool* activeTool = nullptr;
    int32_t activeToolId = -1;   // IDtool:刀具在刀具数据模块(tools)中的索引
    int32_t lastInsId = -1;      // InsIDlast:提供 current 起始位姿的上一条指令索引

    for (std::size_t insIdx = 0; insIdx < program.size(); ++insIdx) {
        const Instruction& ins = program[insIdx];
        const int32_t curInsId = int32_t(insIdx);
        switch (ins.type) {
        case InstructionType::ChangeTool: {
            activeTool = nullptr;
            activeToolId = -1;
            if (ins.toolNo >= 0 && ins.toolNo < int(tools.size())) {
                activeTool = &tools[ins.toolNo];
                activeToolId = ins.toolNo;
            }
            break;
        }
        case InstructionType::RapidMove: {
            // 空移:不切除,仅定位
            current = ins.target;
            lastInsId = curInsId;
            break;
        }
        case InstructionType::LinearInterp: {
            if (activeTool != nullptr) {
                SweptCut c;
                c.tool = *activeTool;
                c.from = current;
                c.to = ins.target;
                c.toolId = activeToolId;
                c.insIdLast = lastInsId;
                c.insIdEnd = curInsId;
                cuts.push_back(c);
            }
            current = ins.target;
            lastInsId = curInsId;
            break;
        }
        case InstructionType::CircularInterp: {
            const std::vector<Posture> arc =
                tessellateArc(ins.arcCenter, ins.arcRadius, current.position,
                              ins.target.position, current.direction,
                              ins.target.direction, ins.arcClockwise,
                              opt.arcSegments);
            // 逐段切除(圆弧离散为折线),跳过首点(与当前重合)。
            // 所有离散段同属一条圆弧指令:insIdLast 不变,insIdEnd = 该圆弧指令索引。
            for (std::size_t i = 1; i < arc.size(); ++i) {
                if (activeTool != nullptr) {
                    SweptCut c;
                    c.tool = *activeTool;
                    c.from = current;
                    c.to = arc[i];
                    c.toolId = activeToolId;
                    c.insIdLast = lastInsId;
                    c.insIdEnd = curInsId;
                    cuts.push_back(c);
                }
                current = arc[i];
            }
            lastInsId = curInsId;
            break;
        }
        }
    }
    return cuts;
}

SimResult simulate(const TriMesh& stock, const std::vector<Tool>& tools,
                   const std::vector<Instruction>& program,
                   const SimOptions& opt) {
    SimResult result;
    result.octree.initialize(stock, opt.maxDepth, opt.errorK);

    // 动态(低精度)阶段:把每条切削段从工件中切除(自适应八叉树布尔)。
    const std::vector<SweptCut> cuts = buildCutPath(tools, program, opt);
    for (const SweptCut& c : cuts)
        result.octree.subtractSweptTool(c, opt.stepSize, opt.slerpDirections);

    // 静态(高精度)阶段:subdivN >= 2 时对窄带叶子做 Bricks 细分。
    if (opt.subdivN >= 2)
        result.octree.staticSubdivide(opt.subdivN);

    result.mesh = result.octree.reconstructSurface();
    return result;
}

} // namespace camx::sim
