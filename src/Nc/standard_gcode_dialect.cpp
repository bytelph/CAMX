#include "Nc/standard_gcode_dialect.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <sstream>

namespace camx::nc {

namespace {

struct Word {
    char letter = 0;
    double value = 0.0;
    bool hasValue = false;
};

bool isIntegral(double v) { return std::fabs(v - std::round(v)) < 1e-9; }

std::vector<Word> tokenizeLine(const std::string& line) {
    std::vector<Word> words;
    std::size_t i = 0;
    while (i < line.size()) {
        const char c = line[i];
        if (std::isspace(static_cast<unsigned char>(c))) {
            ++i;
            continue;
        }
        if (c == '(') {
            int depth = 1;
            ++i;
            while (i < line.size() && depth > 0) {
                if (line[i] == '(') ++depth;
                else if (line[i] == ')') --depth;
                ++i;
            }
            continue;
        }
        if (c == ';' || c == '%') break;
        if (std::isalpha(static_cast<unsigned char>(c))) {
            Word w;
            w.letter = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
            ++i;
            const std::size_t begin = i;
            if (i < line.size() && (line[i] == '+' || line[i] == '-')) ++i;
            bool sawDigit = false;
            while (i < line.size() &&
                   (std::isdigit(static_cast<unsigned char>(line[i])) || line[i] == '.')) {
                if (std::isdigit(static_cast<unsigned char>(line[i]))) sawDigit = true;
                ++i;
            }
            if (sawDigit) {
                try {
                    w.value = std::stod(line.substr(begin, i - begin));
                    w.hasValue = true;
                } catch (...) {
                    w.hasValue = false;
                }
            }
            words.push_back(w);
            continue;
        }
        ++i;
    }
    return words;
}

bool axisValue(const std::vector<Word>& words, char letter, double& out) {
    for (const Word& w : words) {
        if (w.letter == letter && w.hasValue) {
            out = w.value;
            return true;
        }
    }
    return false;
}

std::string upperPrefix(const std::string& text, std::size_t limit) {
    const std::size_t n = std::min(text.size(), limit);
    std::string out(text.data(), n);
    for (char& c : out) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return out;
}

} // namespace

std::vector<std::string> StandardGcodeDialect::fileExtensions() const {
    return {".nc", ".tap", ".gcode", ".gco", ".ngc", ".cnc", ".txt"};
}

int StandardGcodeDialect::detectScore(const std::string& pathUtf8,
                                      const std::string& text) const {
    int score = 0;
    const std::string ext = fileExtensionLower(pathUtf8);
    for (const std::string& e : fileExtensions()) {
        if (ext == e) {
            score += 35;
            break;
        }
    }

    const std::string head = upperPrefix(text, 65536);
    if (head.find("BEGIN PGM") != std::string::npos ||
        head.find("CYCL DEF") != std::string::npos ||
        head.find("TOOL CALL") != std::string::npos) {
        // 明显是海德汉程序，不给标准 G 代码打分。
        return 0;
    }

    int motionHits = 0;
    int modalHits = 0;
    bool percentHeader = false;
    bool programNumber = false;
    std::istringstream in(head);
    std::string line;
    int lineCount = 0;
    while (std::getline(in, line) && lineCount < 400) {
        ++lineCount;
        std::size_t p = 0;
        while (p < line.size() && std::isspace(static_cast<unsigned char>(line[p]))) ++p;
        if (p < line.size() && line[p] == '%') percentHeader = true;
        if (p < line.size() && line[p] == 'O' &&
            p + 1 < line.size() &&
            std::isdigit(static_cast<unsigned char>(line[p + 1]))) {
            programNumber = true;
        }
        for (const Word& w : tokenizeLine(line)) {
            if (w.letter != 'G' || !w.hasValue) continue;
            if (isIntegral(w.value) && w.value >= 0.0 && w.value <= 3.0) {
                ++motionHits;
            } else if (isIntegral(w.value)) {
                const long g = std::lround(w.value);
                if (g == 17 || g == 18 || g == 19 || g == 20 || g == 21 || g == 53 ||
                    (g >= 54 && g <= 59) || g == 90 || g == 91) {
                    ++modalHits;
                }
            }
        }
    }
    score += std::min(motionHits * 8, 32);
    score += std::min(modalHits * 3, 12);
    if (percentHeader) score += 10;
    if (programNumber) score += 8;
    return score;
}

Program StandardGcodeDialect::parse(const std::string& rawText,
                                    const std::string& pathUtf8) const {
    Program program;
    program.ok = true;
    program.dialect = id();
    program.dialectName = displayName();

    std::string text = rawText;
    if (text.size() >= 3 && static_cast<unsigned char>(text[0]) == 0xEF &&
        static_cast<unsigned char>(text[1]) == 0xBB &&
        static_cast<unsigned char>(text[2]) == 0xBF) {
        text.erase(0, 3);
    }

    int modalMotion = -1; // 0=G0, 1=G1, 2=G2, 3=G3; -1=未定
    Plane plane = Plane::XY;
    bool incremental = false;
    bool inch = false;
    bool rtcp = false;
    int workOffset = 0;
    int pendingTool = 1;
    int activeTool = 1;
    bool spindleStopped = false;
    double modalFeed = 0.0;
    double currentZ = 0, initialZ = 0, cycleR = 0, cycleZ = 0;
    bool returnInitial = true, haveR = false, haveDepth = false;

    std::istringstream in(text);
    std::string line;
    std::uint32_t lineNo = 0;
    while (std::getline(in, line)) {
        ++lineNo;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        const std::vector<Word> words = tokenizeLine(line);
        if (words.empty()) continue;

        bool machineCoords = false;
        int lineTool = -1;
        bool lineM06 = false;

        for (const Word& w : words) {
            if (w.letter == 'G' && w.hasValue) {
                const double g = w.value;
                if (isIntegral(g) && g >= 0.0 && g <= 3.0) {
                    modalMotion = static_cast<int>(std::lround(g));
                } else if (g == 81) {
                    if (modalMotion != 81) {
                        initialZ = currentZ;
                        haveR = haveDepth = false;
                    }
                    modalMotion = 81;
                } else if (g == 80 && modalMotion == 81) {
                    modalMotion = -1;
                } else if (g == 98 || g == 99) {
                    returnInitial = g == 98;
                } else if (isIntegral(g) && std::lround(g) == 90) {
                    incremental = false;
                } else if (isIntegral(g) && std::lround(g) == 91) {
                    incremental = true;
                } else if (isIntegral(g) && std::lround(g) == 20) {
                    inch = true;
                } else if (isIntegral(g) && std::lround(g) == 21) {
                    inch = false;
                } else if (isIntegral(g) && std::lround(g) == 17) {
                    plane = Plane::XY;
                } else if (isIntegral(g) && std::lround(g) == 18) {
                    plane = Plane::XZ;
                } else if (isIntegral(g) && std::lround(g) == 19) {
                    plane = Plane::YZ;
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

        // In G17 a modal G2/G3 with only I/J makes a complete orbit.
        const bool fullCircle = (modalMotion == 2 || modalMotion == 3) &&
                                plane == Plane::XY && (hasI || hasJ);
        if (!hasAnyAxis && !fullCircle) continue;

        if (modalMotion < 0 && !machineCoords) {
            ++program.skipped;
            continue;
        }

        MoveKind kind = MoveKind::Rapid;
        if (modalMotion == 1) {
            kind = MoveKind::Linear;
        } else if (modalMotion == 2 || modalMotion == 3) {
            kind = MoveKind::Arc;
        }

        if (kind == MoveKind::Arc) {
            if (plane != Plane::XY || (!hasI && !hasJ)) {
                ++program.unsupported;
                continue;
            }
        }

        const double scale = inch ? 25.4 : 1.0;
        Block block;
        block.kind = kind;
        block.clockwise = (kind == MoveKind::Arc && modalMotion == 2);
        block.plane = plane;
        block.line = lineNo;
        for (int k = 0; k < 6; ++k) {
            block.hasWord[k] = hasAxisWord[k];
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
        if (modalMotion == 81) {
            // Expand G17 drilling into independent moves. Never transfer XY
            // between holes at the previous hole's bottom.
            double r = 0, repeats = 1;
            if (axisValue(words, 'R', r)) {
                cycleR = (incremental ? initialZ : 0.) + r * scale;
                haveR = true;
            }
            if (hasAxisWord[2]) {
                cycleZ = (incremental ? cycleR : 0.) + raw[2] * scale;
                haveDepth = true;
            }
            axisValue(words, 'L', repeats);
            if (plane != Plane::XY || machineCoords || !haveR || !haveDepth || cycleZ >= cycleR ||
                hasAxisWord[3] || hasAxisWord[4] || hasAxisWord[5] || !isIntegral(repeats) ||
                repeats < 1 || repeats > 10000) {
                program.ok = false;
                program.error = "Unsupported or incomplete G81 at line " + std::to_string(lineNo);
                return program;
            }
            auto vertical = [&](double z, MoveKind motion) {
                Block move = block;
                move.kind = motion;
                move.incremental = false;
                move.hasWord[0] = move.hasWord[1] = false;
                move.hasWord[2] = true;
                move.word[2] = z;
                program.blocks.push_back(move);
                currentZ = z;
            };
            for (int i = 0; i < int(repeats); ++i) {
                if (currentZ < cycleR) vertical(cycleR, MoveKind::Rapid);
                if (hasAxisWord[0] || hasAxisWord[1]) {
                    Block locate = block;
                    locate.kind = MoveKind::Rapid;
                    locate.hasWord[2] = false;
                    program.blocks.push_back(locate);
                }
                if (currentZ != cycleR) vertical(cycleR, MoveKind::Rapid);
                vertical(cycleZ, MoveKind::Linear);
                vertical(returnInitial ? std::max(initialZ, cycleR) : cycleR, MoveKind::Rapid);
            }
            continue;
        }
        if (hasAxisWord[2] && !machineCoords)
            currentZ = (incremental ? currentZ : 0.) + block.word[2];
        program.blocks.push_back(block);
    }

    return program;
}

} // namespace camx::nc
