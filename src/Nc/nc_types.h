#pragma once

// NC 解析模块的方言无关中间表示(IR)。
// Qt-free / OCCT-free / 无第三方依赖。
//
// 约定:
//   - Block 以「轴词块」描述一次运动(与机床仿真 MachineNcBlock 语义一致):
//       * X/Y/Z 已按英寸换算为 mm,A/B/C 保持角度(度);
//       * I/J/K 为圆弧圆心相对起点的偏移(mm);
//       * machineCoords=true 表示本块坐标为机床坐标(G53 / 海德汉 M91);
//       * rtcp=true 表示 RTCP/TCPM 生效(G43.4 / 海德汉 M128+PLANE);
//   - 解析结果带方言 id / 显示名与统计信息,供 UI 展示与后续扩展。

#include <cstdint>
#include <string>
#include <vector>

namespace camx::nc {

enum class MoveKind : std::uint8_t { Rapid = 0, Linear = 1, Arc = 2 };
enum class Plane : std::uint8_t { XY = 0, XZ = 1, YZ = 2 };

struct Block {
    MoveKind kind = MoveKind::Rapid;
    Plane plane = Plane::XY;
    std::uint32_t line = 0;              // 1-based 源文件行号
    bool hasWord[6] = {false, false, false, false, false, false}; // X,Y,Z,A,B,C
    double word[6] = {0, 0, 0, 0, 0, 0};
    bool clockwise = false;              // Arc: true=顺时针(G2 / 海德汉 DR+)
    bool hasI = false, hasJ = false, hasK = false;
    double i = 0, j = 0, k = 0;
    bool incremental = false;            // G91 / 海德汉增量
    bool rtcp = false;                   // RTCP/TCPM 生效
    bool machineCoords = false;          // 机床坐标(G53 / M91)
    int workOffset = 0;                  // G54..G59 -> 54..59; 0=无
    int tool = 1;
    bool spindleStopped = false;
    double feed = 0.0;
};

struct Program {
    bool ok = false;
    std::string error;
    std::string dialect;       // 方言 id，如 "heidenhain"
    std::string dialectName;   // 方言显示名，如 "海德汉 (Heidenhain)"
    std::string programName;   // 程序名(BEGIN PGM / O 号)，缺省为文件名
    std::string unit = "MM";
    std::vector<Block> blocks;
    std::uint32_t skipped = 0;       // 未生成轨迹的块
    std::uint32_t unsupported = 0;   // 不支持的语法块
    std::vector<std::string> warnings;
};

} // namespace camx::nc
