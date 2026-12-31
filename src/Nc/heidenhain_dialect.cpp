#include "Nc/heidenhain_dialect.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <sstream>
#include <unordered_map>

namespace camx::nc {

namespace {

std::string trim(const std::string& s) {
    std::size_t a = 0;
    std::size_t b = s.size();
    while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

std::string upper(const std::string& s) {
    std::string out = s;
    for (char& c : out) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return out;
}

bool beginsWith(const std::string& s, const char* prefix) {
    const std::size_t n = std::char_traits<char>::length(prefix);
    return s.size() >= n && s.compare(0, n, prefix) == 0;
}

bool isCommand(const std::string& upperLine, const char* command) {
    const std::size_t n = std::char_traits<char>::length(command);
    if (upperLine.size() < n || upperLine.compare(0, n, command) != 0) return false;
    if (upperLine.size() == n) return true;
    const char c = upperLine[n];
    return std::isspace(static_cast<unsigned char>(c)) || c == '+' || c == '-' ||
           std::isdigit(static_cast<unsigned char>(c)) || c == '=' || c == '"';
}

// 去掉 ';' 之后的行注释(保留单引号内的内容)。
std::string stripComment(const std::string& line) {
    bool inQuote = false;
    for (std::size_t i = 0; i < line.size(); ++i) {
        if (line[i] == '\'') inQuote = !inQuote;
        else if (line[i] == ';' && !inQuote) return line.substr(0, i);
    }
    return line;
}

// 去掉行首块号:"0 L ..."、"N10 L ..."。
std::string stripBlockNumber(const std::string& line) {
    std::size_t p = 0;
    if (p < line.size() && (line[p] == 'N' || line[p] == 'n')) {
        std::size_t q = p + 1;
        while (q < line.size() && std::isdigit(static_cast<unsigned char>(line[q]))) ++q;
        if (q > p + 1 && (q == line.size() || std::isspace(static_cast<unsigned char>(line[q]))))
            p = q;
    } else {
        std::size_t q = p;
        while (q < line.size() && std::isdigit(static_cast<unsigned char>(line[q]))) ++q;
        if (q > p && q < line.size() && std::isspace(static_cast<unsigned char>(line[q]))) p = q;
    }
    while (p < line.size() && std::isspace(static_cast<unsigned char>(line[p]))) ++p;
    return p > 0 ? line.substr(p) : line;
}

struct HWord {
    std::string letters;
    bool hasValue = false;
    double value = 0.0;
    bool hasSign = false;
    char sign = 0;
};

bool matchesKeyword(const std::string& s, std::size_t i, const char* kw) {
    const std::size_t n = std::char_traits<char>::length(kw);
    if (i + n > s.size()) return false;
    for (std::size_t k = 0; k < n; ++k) {
        if (std::toupper(static_cast<unsigned char>(s[i + k])) != kw[k]) return false;
    }
    return true;
}

// 海德汉地址词扫描:支持 FMAX/DR+/DR-/RL/RR/RND 以及无空格相连的轴词(X1Y2)。
std::vector<HWord> tokenizeArgs(const std::string& s, std::size_t start = 0) {
    std::vector<HWord> out;
    std::size_t i = start;
    while (i < s.size()) {
        while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i]))) ++i;
        if (i >= s.size()) break;
        if (!std::isalpha(static_cast<unsigned char>(s[i]))) {
            ++i;
            continue;
        }
        HWord w;
        if (matchesKeyword(s, i, "FMAX") && !(i + 4 < s.size() &&
            (std::isalpha(static_cast<unsigned char>(s[i + 4])) &&
             !matchesKeyword(s, i + 4, "M")))) {
            w.letters = "FMAX";
            i += 4;
        } else if (matchesKeyword(s, i, "DR")) {
            w.letters = "DR";
            i += 2;
        } else if (matchesKeyword(s, i, "RL")) {
            w.letters = "RL";
            i += 2;
        } else if (matchesKeyword(s, i, "RR")) {
            w.letters = "RR";
            i += 2;
        } else if (matchesKeyword(s, i, "RND")) {
            w.letters = "RND";
            i += 3;
        } else {
            w.letters.assign(1, static_cast<char>(
                                    std::toupper(static_cast<unsigned char>(s[i]))));
            ++i;
        }

        int sign = 1;
        if (i < s.size() && (s[i] == '+' || s[i] == '-')) {
            const std::size_t j = i + 1;
            if (j < s.size() && (std::isdigit(static_cast<unsigned char>(s[j])) || s[j] == '.')) {
                if (s[i] == '-') sign = -1;
                ++i;
            } else {
                w.hasSign = true;
                w.sign = s[i];
                ++i;
            }
        }
        if (i < s.size() && (std::isdigit(static_cast<unsigned char>(s[i])) || s[i] == '.')) {
            const std::size_t begin = i;
            bool sawDigit = false;
            while (i < s.size() &&
                   (std::isdigit(static_cast<unsigned char>(s[i])) || s[i] == '.')) {
                if (std::isdigit(static_cast<unsigned char>(s[i]))) sawDigit = true;
                ++i;
            }
            if (sawDigit) {
                try {
                    w.value = sign * std::stod(s.substr(begin, i - begin));
                    w.hasValue = true;
                } catch (...) {
                    w.hasValue = false;
                }
            }
        }
        out.push_back(w);
    }
    return out;
}

std::string foldHead(const std::string& text, std::size_t limit) {
    const std::size_t n = std::min(text.size(), limit);
    return upper(std::string(text.data(), n));
}

struct SourceLine {
    std::uint32_t lineNo = 0;
    std::string text;
};

// 解析 "LBL <n>"/"CALL LBL <n>" 中的标签号;无数字返回 -1。
int parseLabelNumber(const std::string& up, std::size_t posAfterKeyword) {
    std::size_t i = posAfterKeyword;
    while (i < up.size() && std::isspace(static_cast<unsigned char>(up[i]))) ++i;
    if (i >= up.size() || !std::isdigit(static_cast<unsigned char>(up[i]))) return -1;
    int n = 0;
    while (i < up.size() && std::isdigit(static_cast<unsigned char>(up[i]))) {
        n = n * 10 + (up[i] - '0');
        ++i;
    }
    return n;
}

// 读取 CYCL DEF 7.x 行中的轴值(绝对基准坐标)。
bool parseCycl7Axis(const std::string& line, std::size_t keywordLen, char axis,
                    double& out) {
    for (const HWord& w : tokenizeArgs(line, keywordLen)) {
        if (w.letters.size() == 1 && w.letters[0] == axis && w.hasValue) {
            out = w.value;
            return true;
        }
    }
    return false;
}

} // namespace

std::vector<std::string> HeidenhainDialect::fileExtensions() const {
    return {".h", ".i", ".hc", ".hnc", ".hu"};
}

int HeidenhainDialect::detectScore(const std::string& pathUtf8,
                                   const std::string& text) const {
    int score = 0;
    const std::string ext = fileExtensionLower(pathUtf8);
    for (const std::string& e : fileExtensions()) {
        if (ext == e) {
            score += 30;
            break;
        }
    }
    const std::string head = foldHead(text, 65536);
    if (head.find("BEGIN PGM") != std::string::npos) score += 70;
    if (head.find("END PGM") != std::string::npos) score += 30;
    if (head.find("TOOL CALL") != std::string::npos) score += 15;
    if (head.find("CYCL DEF") != std::string::npos) score += 15;
    if (head.find("PLANE SPATIAL") != std::string::npos) score += 10;
    if (head.find("LBL") != std::string::npos) score += 10;
    if (head.find("\nL X") != std::string::npos ||
        head.find("\nL A") != std::string::npos ||
        head.find(" L X") != std::string::npos) {
        score += 15;
    }
    return score;
}

Program HeidenhainDialect::parse(const std::string& rawText,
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

    bool inch = false;
    int activeTool = 1;
    bool spindleStopped = false;
    bool tcpActive = false;
    double modalFeed = 0.0;
    double curX = 0.0, curY = 0.0, curZ = 0.0; // 当前编程位置(mm),用于圆弧圆心偏移
    bool haveCC = false;
    double ccX = 0.0, ccY = 0.0;
    // CYCL DEF 7 基准偏移(新基准坐标,绝对):后续 X/Y/Z 坐标叠加。
    double datumX = 0.0, datumY = 0.0, datumZ = 0.0;

    // ---- 预处理:去注释/空白/块号,建立标签表并展开 CALL LBL 子程序 ----
    // 参考程序开头 CALL LBL 99/98 会把 Z600、X350 Y-350 安全点先执行,
    // 避免 A/C 转台摆动时与刀具/工件碰撞;线性扫描会漏掉这些安全动作。
    std::vector<SourceLine> source;
    {
        std::istringstream in(text);
        std::string rawLine;
        std::uint32_t ln = 0;
        while (std::getline(in, rawLine)) {
            ++ln;
            if (!rawLine.empty() && rawLine.back() == '\r') rawLine.pop_back();
            std::string cleaned = trim(stripComment(rawLine));
            if (cleaned.empty()) continue;
            cleaned = trim(stripBlockNumber(cleaned));
            if (cleaned.empty()) continue;
            source.push_back(SourceLine{ln, cleaned});
        }
    }
    std::unordered_map<int, std::size_t> labels;
    for (std::size_t i = 0; i < source.size(); ++i) {
        const std::string up = upper(source[i].text);
        if (beginsWith(up, "LBL")) {
            const int n = parseLabelNumber(up, 3);
            if (n >= 0) labels[n] = i;
        }
    }
    std::vector<SourceLine> executed;
    executed.reserve(source.size());
    {
        std::size_t pc = 0;
        std::vector<std::size_t> callStack;
        const std::size_t maxSteps = std::max<std::size_t>(100000, source.size() * 64);
        std::size_t steps = 0;
        while (pc < source.size() && steps++ < maxSteps) {
            const std::string up = upper(source[pc].text);
            if (beginsWith(up, "CALL LBL")) {
                const int n = parseLabelNumber(up, 8);
                auto it = labels.find(n);
                if (it != labels.end()) {
                    callStack.push_back(pc + 1);
                    pc = it->second;
                    continue;
                }
                ++pc;
                continue;
            }
            if (beginsWith(up, "LBL")) {
                const int n = parseLabelNumber(up, 3);
                if (n == 0 && !callStack.empty()) {
                    pc = callStack.back();
                    callStack.pop_back();
                    continue;
                }
                ++pc;
                continue;
            }
            if (beginsWith(up, "END PGM")) {
                executed.push_back(source[pc]);
                break;
            }
            executed.push_back(source[pc]);
            ++pc;
        }
    }

    for (const SourceLine& sourceLine : executed) {
        const std::string& line = sourceLine.text;
        const std::uint32_t lineNo = sourceLine.lineNo;
        const std::string up = upper(line);

        if (beginsWith(up, "BEGIN PGM")) {
            std::istringstream tokens(line.substr(9));
            std::string first;
            if (tokens >> first) program.programName = first;
            std::string tok;
            while (tokens >> tok) {
                const std::string t = upper(tok);
                if (t == "INCH") {
                    inch = true;
                    program.unit = "INCH";
                } else if (t == "MM") {
                    inch = false;
                    program.unit = "MM";
                }
            }
            continue;
        }
        if (beginsWith(up, "END PGM")) break;
        if (beginsWith(up, "BLK FORM")) continue;
        if (beginsWith(up, "PLANE")) continue;
        // CYCL DEF 7 基准偏移:7.0 开始新定义(未给出的轴归 0),7.1/7.2/7.3 设置 X/Y/Z。
        if (beginsWith(up, "CYCL DEF 7.0")) {
            datumX = datumY = datumZ = 0.0;
            continue;
        }
        if (beginsWith(up, "CYCL DEF 7.1") || beginsWith(up, "CYCL DEF 7.2") ||
            beginsWith(up, "CYCL DEF 7.3")) {
            const double scale = inch ? 25.4 : 1.0;
            double v = 0.0;
            if (beginsWith(up, "CYCL DEF 7.1") && parseCycl7Axis(line, 12, 'X', v))
                datumX = v * scale;
            else if (beginsWith(up, "CYCL DEF 7.2") && parseCycl7Axis(line, 12, 'Y', v))
                datumY = v * scale;
            else if (beginsWith(up, "CYCL DEF 7.3") && parseCycl7Axis(line, 12, 'Z', v))
                datumZ = v * scale;
            continue;
        }
        if (beginsWith(up, "CYCL DEF")) continue;
        if (beginsWith(up, "CALL LBL")) continue;
        if (beginsWith(up, "LBL")) continue;
        if (beginsWith(up, "TOOL DEF")) continue;

        if (isCommand(up, "TOOL CALL")) {
            // TOOL CALL <n> [axis] [S..];取第一个数字作为当前刀号。
            std::size_t i = 9;
            while (i < line.size() && std::isspace(static_cast<unsigned char>(line[i]))) ++i;
            if (i < line.size() && std::isdigit(static_cast<unsigned char>(line[i]))) {
                std::size_t j = i;
                while (j < line.size() && std::isdigit(static_cast<unsigned char>(line[j]))) ++j;
                try {
                    const int id = std::stoi(line.substr(i, j - i));
                    if (id >= 1) activeTool = id;
                } catch (...) {
                }
            }
            continue;
        }

        // 独立 M 指令(可能一行多个,如 "M3 M8"):跟踪 M128/M129(TCPM 状态)。
        if (up.size() >= 2 && up[0] == 'M' &&
            std::isdigit(static_cast<unsigned char>(up[1]))) {
            for (const HWord& w : tokenizeArgs(line)) {
                if (w.letters == "M" && w.hasValue) {
                    const long m = std::lround(w.value);
                    if (m == 3 || m == 4 || m == 5) spindleStopped = m == 5;
                    if (m == 128) tcpActive = true;
                    else if (m == 129) tcpActive = false;
                }
            }
            continue;
        }
        if (up[0] == 'T' || up[0] == 'S') continue;
        if (beginsWith(up, "FN") || beginsWith(up, "Q") || beginsWith(up, "APPR") ||
            beginsWith(up, "DEP")) {
            continue;
        }

        // 圆心定义 CC X.. Y..(模态,不产生运动块)
        if (isCommand(up, "CC")) {
            bool hasX = false, hasY = false;
            double x = 0.0, y = 0.0;
            for (const HWord& w : tokenizeArgs(line, 2)) {
                if (w.letters == "X" && w.hasValue) {
                    x = w.value;
                    hasX = true;
                } else if (w.letters == "Y" && w.hasValue) {
                    y = w.value;
                    hasY = true;
                }
            }
            const double scale = inch ? 25.4 : 1.0;
            if (hasX) ccX = x * scale + datumX;
            if (hasY) ccY = y * scale + datumY;
            haveCC = true;
            continue;
        }

        // 圆弧 C X.. Y.. DR+/DR- (绕 CC 圆心)
        if (isCommand(up, "C")) {
            if (!haveCC) {
                ++program.unsupported;
                continue;
            }
            Block block;
            block.kind = MoveKind::Arc;
            block.plane = Plane::XY;
            block.line = lineNo;
            block.tool = activeTool;
            for (const auto& w : tokenizeArgs(line)) {
                if (w.letters != "M" || !w.hasValue) continue;
                const auto m = std::lround(w.value);
                if (m == 3 || m == 4 || m == 5) spindleStopped = m == 5;
            }
            block.spindleStopped = spindleStopped;
            block.rtcp = tcpActive;
            block.feed = modalFeed;
            bool hasAny = false;
            bool clockwise = true;
            const double startX = curX;
            const double startY = curY;
            const double scale = inch ? 25.4 : 1.0;
            const char axisLetters[6] = {'X', 'Y', 'Z', 'A', 'B', 'C'};
            for (const HWord& w : tokenizeArgs(line, 1)) {
                if (w.letters == "DR") {
                    if (w.hasSign) clockwise = (w.sign == '+'); // Heidenhain DR+ = 顺时针
                    continue;
                }
                if (w.letters == "FMAX") continue;
                if (!w.hasValue || w.letters.size() != 1) continue;
                if (w.letters[0] == 'F') {
                    modalFeed = w.value;
                    block.feed = w.value;
                    continue;
                }
                for (int k = 0; k < 6; ++k) {
                    if (w.letters[0] == axisLetters[k]) {
                        block.hasWord[k] = true;
                        block.word[k] = (k < 3) ? w.value * scale : w.value;
                        hasAny = true;
                    }
                }
            }
            block.clockwise = clockwise;
            if (block.hasWord[0]) block.word[0] += datumX;
            if (block.hasWord[1]) block.word[1] += datumY;
            if (block.hasWord[2]) block.word[2] += datumZ;
            block.hasI = true;
            block.hasJ = true;
            block.i = ccX - startX;
            block.j = ccY - startY;
            if (block.hasWord[0]) curX = block.word[0];
            if (block.hasWord[1]) curY = block.word[1];
            if (block.hasWord[2]) curZ = block.word[2];
            (void)hasAny; // 整圆可无终点轴词
            program.blocks.push_back(block);
            continue;
        }

        // 暂不支持的轮廓类指令
        if (isCommand(up, "CR") || isCommand(up, "CT") || isCommand(up, "LP") ||
            isCommand(up, "CP") || isCommand(up, "FK") || isCommand(up, "FCT") ||
            isCommand(up, "FL") || isCommand(up, "FC") || isCommand(up, "FS") ||
            isCommand(up, "FT") || beginsWith(up, "CHAMFER") || isCommand(up, "RND")) {
            ++program.unsupported;
            continue;
        }

        // 直线 / 快速: L X.. Y.. Z.. A.. B.. C.. [R..] [F..|FMAX] [M91 ...]
        if (isCommand(up, "L")) {
            Block block;
            block.line = lineNo;
            block.tool = activeTool;
            for (const auto& w : tokenizeArgs(line)) {
                if (w.letters != "M" || !w.hasValue) continue;
                const auto m = std::lround(w.value);
                if (m == 3 || m == 4 || m == 5) spindleStopped = m == 5;
            }
            block.spindleStopped = spindleStopped;
            block.rtcp = tcpActive;
            const double scale = inch ? 25.4 : 1.0;
            bool hasAny = false;
            bool rapid = false;
            double feed = modalFeed;
            bool machineCoords = false;
            const char axisLetters[6] = {'X', 'Y', 'Z', 'A', 'B', 'C'};

            for (const HWord& w : tokenizeArgs(line, 1)) {
                if (w.letters == "FMAX") {
                    rapid = true;
                    continue;
                }
                if (w.letters == "M") {
                    if (w.hasValue && std::lround(w.value) == 91) machineCoords = true;
                    continue;
                }
                if (!w.hasValue || w.letters.size() != 1) continue;
                const char letter = w.letters[0];
                if (letter == 'F') {
                    feed = w.value;
                    modalFeed = w.value;
                    continue;
                }
                if (letter == 'R' || letter == 'S' || letter == 'T' || letter == 'Q' ||
                    letter == 'I' || letter == 'J' || letter == 'K') {
                    continue;
                }
                for (int k = 0; k < 6; ++k) {
                    if (letter == axisLetters[k]) {
                        block.hasWord[k] = true;
                        block.word[k] = (k < 3) ? w.value * scale : w.value;
                        hasAny = true;
                    }
                }
            }

            if (!hasAny) continue; // L M126 / L M140 MB MAX 等非运动块

            block.kind = rapid ? MoveKind::Rapid : MoveKind::Linear;
            block.plane = Plane::XY;
            block.machineCoords = machineCoords;
            block.feed = rapid ? 0.0 : feed;
            // 工件坐标叠加 CYCL DEF 7 基准偏移;M91 机床坐标不受基准偏移影响。
            if (!machineCoords) {
                if (block.hasWord[0]) block.word[0] += datumX;
                if (block.hasWord[1]) block.word[1] += datumY;
                if (block.hasWord[2]) block.word[2] += datumZ;
            }
            for (int k = 0; k < 6; ++k) {
                if (!block.hasWord[k]) continue;
                if (k == 0) curX = block.word[0];
                else if (k == 1) curY = block.word[1];
                else if (k == 2) curZ = block.word[2];
            }
            program.blocks.push_back(block);
            continue;
        }

        // 其余未识别行:计入 skipped(不阻断解析)
        ++program.skipped;
    }

    (void)pathUtf8;
    (void)curZ;
    return program;
}

} // namespace camx::nc
