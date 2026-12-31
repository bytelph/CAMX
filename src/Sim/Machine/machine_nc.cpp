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
    bool spindleStopped = false;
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
            } else if (w.letter == 'M' && w.hasValue) {
                const auto m = std::lround(w.value);
                if (m == 6) lineM06 = true;
                if (m == 3 || m == 4 || m == 5) spindleStopped = m == 5;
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
        block.spindleStopped = spindleStopped;
        block.feed = modalFeed;
        program.blocks.push_back(block);
    }

    return program;
}

namespace {

// 判断某个旋转寄存器是否位于转台侧(工件装夹 attach 的父链上)。
bool isTableRotaryAxis(const MachineDefinition& def, AxisRegister reg) {
    const int axisIndex = def.findByRegister(reg);
    if (axisIndex < 0) return false;
    const int attach = def.findWorkpieceAttach();
    if (attach < 0) return false;
    const int n = static_cast<int>(def.components.size());
    int cur = attach;
    int guard = 0;
    while (cur >= 0 && cur < n && guard++ <= n) {
        if (cur == axisIndex) return true;
        cur = def.components[static_cast<std::size_t>(cur)].parent;
    }
    return false;
}

} // namespace

MachineNcProgram machineNcFromNc(const camx::nc::Program& program) {
    MachineNcProgram out;
    out.ok = program.ok;
    out.error = program.error;
    out.skipped = program.skipped;
    out.unsupported = program.unsupported;
    out.blocks.reserve(program.blocks.size());
    for (const camx::nc::Block& src : program.blocks) {
        MachineNcBlock block;
        switch (src.kind) {
            case camx::nc::MoveKind::Linear: block.kind = MachineMoveKind::Linear; break;
            case camx::nc::MoveKind::Arc: block.kind = MachineMoveKind::Arc; break;
            default: block.kind = MachineMoveKind::Rapid; break;
        }
        switch (src.plane) {
            case camx::nc::Plane::XZ: block.plane = MachinePlane::XZ; break;
            case camx::nc::Plane::YZ: block.plane = MachinePlane::YZ; break;
            default: block.plane = MachinePlane::XY; break;
        }
        block.line = src.line;
        for (int k = 0; k < 6; ++k) {
            block.hasWord[k] = src.hasWord[k];
            block.word[k] = src.word[k];
        }
        block.clockwise = src.clockwise;
        block.hasI = src.hasI;
        block.hasJ = src.hasJ;
        block.hasK = src.hasK;
        block.i = src.i;
        block.j = src.j;
        block.k = src.k;
        block.incremental = src.incremental;
        block.rtcp = src.rtcp;
        block.machineCoords = src.machineCoords;
        block.workOffset = src.workOffset;
        block.tool = src.tool;
        block.spindleStopped = src.spindleStopped;
        block.feed = src.feed;
        out.blocks.push_back(block);
    }
    return out;
}

MachineNcProgram machineNcFromNc(const camx::nc::Program& program,
                                 const MachineDefinition& def) {
    MachineNcProgram out = machineNcFromNc(program);
    if (!out.ok || program.dialect != "heidenhain") return out;

    // 海德汉转台旋转轴采用扩展左手定则:与右手定则运动学取反。
    const AxisRegister regs[3] = {AxisRegister::A, AxisRegister::B, AxisRegister::C};
    const int wordIndex[3] = {3, 4, 5};
    bool flip[3] = {false, false, false};
    bool anyFlip = false;
    for (int i = 0; i < 3; ++i) {
        flip[i] = isTableRotaryAxis(def, regs[i]);
        if (flip[i]) anyFlip = true;
    }
    if (!anyFlip) return out;
    for (MachineNcBlock& block : out.blocks) {
        for (int i = 0; i < 3; ++i) {
            if (flip[i] && block.hasWord[wordIndex[i]])
                block.word[wordIndex[i]] = -block.word[wordIndex[i]];
        }
    }
    return out;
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
