#pragma once

// NC(G-code)运动解析:把 G0/G1/G2/G3 块转换为工件坐标下的运动段序列(技术方案
// CLData 上游的最小可用子集)。Qt-free / OCCT-free,只依赖 Sim 公共类型。
//
// 约定:
//   - 只处理 G17(XY 平面)、绝对/增量、mm/inch、G53 机器坐标、G43.4 刀长补偿;
//   - 坐标词 X/Y/Z 模态保持;I/J 为圆弧圆心相对起点的偏移;
//   - G53 块不更新工件坐标;首个工件坐标运动块只用于初始化起点,不产生运动段;
//   - A/C 任一非零时置 hasRotaryMotion(本案例不支持);
//   - 缺少 I/J 的圆弧计入 unsupportedArcBlocks 并跳过(终点仍更新坐标);
//   - 括号注释、M/S/F/T/H 等非运动词忽略。

#include "Nc/nc_types.h"
#include "Sim/Common/sim_types.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace camx::sim {

enum class NcMoveKind : std::uint8_t { Rapid = 0, Linear = 1, Arc = 2 };

struct NcMove {
    NcMoveKind kind = NcMoveKind::Rapid;
    Vec3 start;
    Vec3 end;
    Vec3 arcCenter; // 仅 Arc 有效;XY 平面圆心,Z 不参与
    bool clockwise = false; // G2=true, G3=false
    bool helical = false;   // 圆弧中 Z 变化
    std::uint32_t line = 0; // 1-based 源文件行号
    int tool = 1;
    bool spindleStopped = false;
    double feed = 0.0; // modal mm/min for presentation
};

struct NcProgram {
    bool ok = false;
    std::string error;
    std::vector<NcMove> moves;
    std::uint32_t skippedBlocks = 0;       // 无法识别的块 / 空块
    std::uint32_t unsupportedArcBlocks = 0; // 缺 I/J 或平面不支持
    bool hasRotaryMotion = false;           // A/C 非零
};

// 解析 NC 文本(便于单元测试)。maxLines > 0 时只解析前 maxLines 行(1-based,含该行)。
NcProgram parseNcText(const std::string& text, std::size_t maxLines = 0);

// 解析 NC 文件;读取失败时 ok=false 并给出 error。maxLines 同 parseNcText。
NcProgram parseNcFile(const std::string& path, std::size_t maxLines = 0);

// 把 src/Nc 多方言解析模块(标准 G 代码 / 海德汉等)的方言无关 IR 转换为
// 三轴材料去除仿真的 NcProgram(moves 序列)。
//   - 坐标系/增量标志直接取自块字段(word 已按英寸换算为 mm);
//   - G53 / 海德汉 M91(machineCoords)块不生成工件坐标运动段;
//   - 首个工件坐标运动块只初始化起点;A/B/C 任一非零置 hasRotaryMotion;
//   - 非 XY 平面或缺 I/J 的圆弧计入 unsupportedArcBlocks。
NcProgram ncProgramFromNc(const camx::nc::Program& program, std::size_t maxLines = 0);

// 圆弧离散参数。sagittaTolerance 是弦高(mm),maxAngleRad 是单段最大转角。
struct ArcFlattenOptions {
    double sagittaTolerance = 0.25;
    double maxAngleRad = 0.17453292519943295; // 10°
    int maxSegments = 4096;
};

// 规划时检查段数上限，无需生成折线。
double requiredArcSegments(const NcMove& move, const ArcFlattenOptions& options);

// 把圆弧离散为折线点(含首尾)。起终点半径不一致时半径随转角线性过渡,保留两端点。
// 非 Arc 输入返回 {start, end}。
std::vector<Vec3> flattenArc(const NcMove& move, const ArcFlattenOptions& options = {});

} // namespace camx::sim
