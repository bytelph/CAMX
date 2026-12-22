#include "Sim/Machine/machine_nc.h"

#include "Sim/NC/nc_words.h"

#include <cmath>
#include <fstream>
#include <sstream>

namespace camx::sim {

namespace {

bool isIntegral(double v) { return std::fabs(v - std::round(v)) < 1e-9; }

bool axisValue(const std::vector<nc::Word>& words, char letter, double& out) {
    for (const nc::Word& w : words) {
        if (w.letter == letter && w.hasValue) {
            out = w.value;
            return true;
        }
    }
    return false;
}

} // namespace

MachineNcProgram parseMachineNcText(const std::string& text, std::size_t maxLines) {
    MachineNcProgram program;
    program.ok = true;

    int modalMotion = -1; // 0=G0, 1=G1, 2=G2, 3=G3; -1=未定
    MachinePlane plane = MachinePlane::XY;
    bool incremental = false;
    bool inch = false; // G20/G21 模态单位(mm/inch)
    bool rtcp = false;
    int workOffset = 0;
    int pendingTool = 1;
    int activeTool = 1;
    double modalFeed = 0.0;

    std::istringstream in(text);
    std::string line;
    std::uint32_t lineNo = 0;

    while (std::getline(in, line)) {
        ++lineNo;
        if (maxLines > 0 && static_cast<std::size_t>(lineNo) > maxLines) break;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        const std::vector<nc::Word> words = nc::tokenizeLine(line);
        if (words.empty()) continue;

        bool machineCoords = false;
        int lineTool = -1;
        bool lineM06 = false;

        for (const nc::Word& w : words) {
            if (w.letter == 'G' && w.hasValue) {
                const double g = w.value;
                if (isIntegral(g) && g >= 0.0 && g <= 3.0) {
                    modalMotion = static_cast<int>(std::lround(g));
                } else if (isIntegral(g) && std::lround(g) == 90) {
                    incremental = false;
                } else if (isIntegral(g) && std::lround(g) == 91) {
                    incremental = true;
                } else if (isIntegral(g) && std::lround(g) == 20) {
                    inch = true;
                } else if (isIntegral(g) && std::lround(g) == 21) {
                    inch = false;
                } else if (isIntegral(g) && std::lround(g) == 17) {
                    plane = MachinePlane::XY;
                } else if (isIntegral(g) && std::lround(g) == 18) {
                    plane = MachinePlane::XZ;
                } else if (isIntegral(g) && std::lround(g) == 19) {
                    plane = MachinePlane::YZ;
                } else if (isIntegral(g) && std::lround(g) == 53) {
                    machineCoords = true;
                } else if (isIntegral(g) && std::lround(g) >= 54 &&
                           std::lround(g) <= 59) {
                    workOffset = static_cast<int>(std::lround(g));
                } else if (std::fabs(g - 43.4) < 1e-6) {
                    rtcp = true;
                } else if (std::fabs(g - 43.5) < 1e-6 ||
                           (isIntegral(g) && std::lround(g) == 49)) {
                    rtcp = false;
                }
            } else if (w.letter == 'T' && w.hasValue) {
                const long id = std::lround(w.value);
                if (id >= 1) lineTool = static_cast<int>(id);
            } else if (w.letter == 'M' && w.hasValue && std::lround(w.value) == 6) {
                lineM06 = true;
            } else if (w.letter == 'F' && w.hasValue) {
                modalFeed = w.value;
            }
        }

        if (lineTool >= 1) pendingTool = lineTool;
        if (lineM06) activeTool = pendingTool;

        // 轴词 X,Y,Z,A,B,C 与 I,J,K
        double raw[6] = {0, 0, 0, 0, 0, 0};
        bool hasAxisWord[6] = {false, false, false, false, false, false};
        const char axisLetters[6] = {'X', 'Y', 'Z', 'A', 'B', 'C'};
        bool hasAnyAxis = false;
        for (int k = 0; k < 6; ++k) {
            hasAxisWord[k] = axisValue(words, axisLetters[k], raw[k]);
            if (hasAxisWord[k]) hasAnyAxis = true;
        }
        double rawI = 0.0, rawJ = 0.0, rawK = 0.0;
        const bool hasI = axisValue(words, 'I', rawI);
        const bool hasJ = axisValue(words, 'J', rawJ);
        const bool hasK = axisValue(words, 'K', rawK);

        if (!hasAnyAxis) continue;

        if (modalMotion < 0 && !machineCoords) {
            ++program.skipped;
            continue;
        }

        MachineMoveKind kind = MachineMoveKind::Rapid;
        if (modalMotion == 1) {
            kind = MachineMoveKind::Linear;
        } else if (modalMotion == 2 || modalMotion == 3) {
            kind = MachineMoveKind::Arc;
        } else {
            kind = MachineMoveKind::Rapid; // G0 或 G53 且模态未定
        }

        if (kind == MachineMoveKind::Arc) {
            if (plane != MachinePlane::XY || (!hasI && !hasJ)) {
                ++program.unsupported;
                continue;
            }
        }

        const double scale = inch ? 25.4 : 1.0;
        MachineNcBlock block;
        block.kind = kind;
        block.clockwise = (kind == MachineMoveKind::Arc && modalMotion == 2);
        block.plane = plane;
        block.line = lineNo;
        for (int k = 0; k < 6; ++k) {
            block.hasWord[k] = hasAxisWord[k];
            // X/Y/Z 按 inch 缩放; A/B/C 角度不缩放
            block.word[k] = (k < 3) ? raw[k] * scale : raw[k];
        }
        block.hasI = hasI;
        block.hasJ = hasJ;
        block.hasK = hasK;
        block.i = rawI * scale;
        block.j = rawJ * scale;
        block.k = rawK * scale;
        block.incremental = incremental;
        block.rtcp = rtcp;
        block.machineCoords = machineCoords;
        block.workOffset = workOffset;
        block.tool = activeTool;
        block.feed = modalFeed;
        program.blocks.push_back(block);
    }

    return program;
}

MachineNcProgram parseMachineNcFile(const std::string& path, std::size_t maxLines) {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        MachineNcProgram program;
        program.ok = false;
        program.error = "无法打开机床 NC 文件: " + path;
        return program;
    }
    std::ostringstream buffer;
    buffer << file.rdbuf();
    MachineNcProgram program = parseMachineNcText(buffer.str(), maxLines);
    if (!program.ok) program.error = "无法读取机床 NC 文件: " + path;
    return program;
}

} // namespace camx::sim
