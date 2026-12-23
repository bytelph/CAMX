#pragma once

// APT/CLS 刀路解析器：把 NX 后处理导出的 CLS 文本（TOOL PATH / TLDATA / MSYS /
// PAINT,COLOR / FEDRAT / GOTO / CIRCLE / END-OF-PATH）解析为统一的 camx::cam::Toolpath。
//
// 语义（见 reference/path.txt）：
//   * 首个 GOTO 是起始刀位点，不产生段；
//   * 其后每条 GOTO 产生一段：若前一条记录是 CIRCLE（pending 圆弧）则为圆弧段，
//     否则为直线段；段起点 = 上一刀位点，终点 = 本条 GOTO；
//   * CIRCLE/cx,cy,cz,nx,ny,nz,r,... 只记录圆心/法向/半径，由下一条 GOTO 完成；
//   * PAINT/COLOR,<n> 经 cls_motion.h 映射为 MotionType。
// Qt/OCCT 无关（内核），仅依赖 Cam/Core 与 Toolpath。

#include "Cam/Core/cam_types.h"
#include "Cam/Toolpath/toolpath.h"

#include <string>
#include <vector>

namespace camx::cam {

// APT 刀路：统一刀路结构 + CLS 特有的刀具参数与加工坐标系（不进核心 Toolpath）。
struct AptToolpath {
    Toolpath toolpath;
    std::string toolType = "MILL";        // TLDATA 首字段（MILL/DRILL/...）
    std::vector<double> toolParameters;    // TLDATA 其余参数（直径/圆角/长度/...）
    Frame msys = Frame::world();           // MSYS 加工坐标系

    // 每条刀路段对应的 CLS 源文件行号（1 起，与 toolpath.segments 一一对应），
    // 供仿真时把「当前刀位」映射回 APT 原文对应行。起始 GOTO（不产生段）的行号另存于 startLine。
    std::vector<std::size_t> segmentLines;
    std::size_t startLine = 0;             // 起始刀位点（首个 GOTO）的行号，1 起；0 = 无

    // 起始刀位点（首个 GOTO）的刀轴 ijk（GOTO/x,y,z,i,j,k 的 i,j,k；缺省为 +Z）。
    // 各段的终点刀轴见 ToolpathSegment::toolAxis。
    Vec3 startToolAxis{0.0, 0.0, 1.0};

    // 工具显示事件：调刀 LOAD/TOOL → show=true（仿真走到该行才显示刀具）；
    // PAINT/TOOL,NOMORE → show=false（走到该行隐藏刀具）。行号 1 起，按出现顺序记录。
    // 供仿真按 APT 源行驱动刀具显隐。
    struct ToolDisplayEvent {
        std::size_t line = 0;
        bool show = false;
    };
    std::vector<ToolDisplayEvent> toolDisplayEvents;
};

struct AptParseResult {
    AptToolpath apt;
    bool ok = false;
    std::vector<std::string> errors;
    std::vector<std::string> warnings;
};

// 解析 CLS 文本。
AptParseResult parseApt(const std::string& text);

// 读取并解析 CLS 文件（std::ifstream，按 UTF-8 字节读取，不依赖 Qt）。
AptParseResult parseAptFile(const std::string& path);

} // namespace camx::cam
