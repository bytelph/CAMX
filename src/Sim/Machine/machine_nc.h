#pragma once

// 机床仿真用 NC(G-code)解析:输出轴坐标/RTCP 语义的原始运动块序列,供轨迹构建
// (Sim/Machine/machine_trajectory.*)使用。Qt-free / OCCT-free。
//
// 约定:
//   - 块中 word[6] 存原始数值(X/Y/Z/A/B/C 顺序),X/Y/Z/I/J/K 已按 inch 缩放,
//     角度 A/B/C 不缩放;模态解释(增量/工件偏移/RTCP 刀尖)留待轨迹构建;
//   - 只有含至少一个 X/Y/Z/A/B/C 轴词的行才生成块;纯 G/T/F/M 行只更新模态;
//   - 有轴词但运动模态未定(且非 G53)计入 skipped;G53 无模态时按 Rapid;
//   - G17 平面圆弧需 I/J 至少一个(缺省按 0),否则 G2/G3(或非 XY 平面)计入 unsupported。

#include "Nc/nc_types.h"
#include "Sim/Machine/machine_definition.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace camx::sim {

enum class MachineMoveKind { Rapid, Linear, Arc };
enum class MachinePlane { XY, XZ, YZ };

struct MachineNcBlock {
    MachineMoveKind kind = MachineMoveKind::Rapid;
    MachinePlane plane = MachinePlane::XY;
    std::uint32_t line = 0;
    bool hasWord[6] = {false, false, false, false, false, false}; // X,Y,Z,A,B,C 顺序
    double word[6] = {0, 0, 0, 0, 0, 0}; // 原始数值(已按 inch 缩放 X/Y/Z; 角度不缩放)
    bool clockwise = false;     // Arc 块:G2=true, G3=false
    bool hasI = false, hasJ = false, hasK = false;
    double i = 0, j = 0, k = 0;
    bool incremental = false;   // G91
    bool rtcp = false;          // G43.4 生效中(本块)
    bool machineCoords = false; // 本块带 G53
    int workOffset = 0;         // 最近的 G54..G59 -> 54..59; 0=无
    int tool = 1;
    bool spindleStopped = false;
    double feed = 0.0;
};

struct MachineNcProgram {
    bool ok = false;
    std::string error;
    std::vector<MachineNcBlock> blocks;
    std::uint32_t skipped = 0, unsupported = 0;
};

// 解析机床 NC 文本(便于单元测试)。maxLines > 0 时只解析前 maxLines 行。
MachineNcProgram parseMachineNcText(const std::string& text, std::size_t maxLines = 0);

// 解析机床 NC 文件;打开失败时 ok=false 且 error 非空。
MachineNcProgram parseMachineNcFile(const std::string& path, std::size_t maxLines = 0);

// 把 NC 解析模块(src/Nc,多方言)的方言无关 IR 转换为机床轨迹输入。
MachineNcProgram machineNcFromNc(const camx::nc::Program& program);

// 带机床定义的重载:在转换时应用方言的旋转轴符号约定。
//   - 海德汉:转台侧旋转轴(位于工件装夹 attach 链上的 A/B/C)按扩展左手定则定义正方向,
//     需要对其轴值取反;摆头侧旋转轴(刀具链)仍按右手定则保持不变。
//   - 其他方言(标准 G 代码等):按右手定则直通。
MachineNcProgram machineNcFromNc(const camx::nc::Program& program,
                                 const MachineDefinition& def);

} // namespace camx::sim
