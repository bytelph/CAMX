#pragma once

// 数控指令抽象(论文第 3.5 节,CLData 映射)。
// P0 仅定义最小数据模型;CLData(JSON)→Instruction 的解析器留待后续。

#include "Sim/sim_types.h"

#include <cstdint>

namespace camx::sim {

// 刀具位姿:刀尖坐标 + 单位刀轴矢量(论文 4.3.1.1)
struct Posture {
    Vec3 position;   // 刀尖 C
    Vec3 direction;  // 刀轴 D(单位向量)
};

// 指令类型(论文 3.5:G00/G01/G02/G03/T_M6 → CLData 抽象)
enum class InstructionType : uint8_t {
    RapidMove,       // G00 / RAPID:快移,不切削
    LinearInterp,    // G01 / GOTO:直线插补
    CircularInterp,  // G02/G03 / CIRCLE:圆弧插补
    ChangeTool,      // T_M6 / TOOLNO:换刀
};

// 单条数控指令
struct Instruction {
    InstructionType type = InstructionType::RapidMove;
    Posture target{};     // 终点位姿(直线/圆弧)
    double feed = 0.0;    // 进给 F
    int toolNo = -1;      // 换刀目标刀具号

    // 圆弧参数(CircularInterp 使用)
    Vec3 arcCenter{};         // 圆心(约定:绝对坐标)
    double arcRadius = 0.0;
    bool arcClockwise = false;  // G02=true(顺), G03=false(逆)
};

// 位姿线性插值(论文式 3-20):位置线性,刀轴线性插值后归一化(保持单位方向)。
// 两刀轴反平行时线性插值中点为 0,退化为返回 last 方向。
inline Posture lerpPosture(const Posture& last, const Posture& target, double t) {
    Posture r;
    r.position = last.position * (1.0 - t) + target.position * t;
    const Vec3 d = last.direction * (1.0 - t) + target.direction * t;
    r.direction = (d.lengthSq() > 1e-30) ? d.normalized() : last.direction;
    return r;
}

// 瞬时材料去除率(论文 3.5):MRR = 去除体积 / 时间,结合进给速度间接反映受力状态。
inline double materialRemovalRate(double removedVolume, double dt) {
    return (dt > 1e-12) ? removedVolume / dt : 0.0;
}

} // namespace camx::sim
