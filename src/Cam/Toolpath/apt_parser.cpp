#include "Cam/Toolpath/apt_parser.h"

#include "Cam/Toolpath/cls_motion.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace camx::cam {

namespace {

std::string trim(const std::string& s) {
    std::size_t b = 0;
    while (b < s.size() && std::isspace(static_cast<unsigned char>(s[b])))
        ++b;
    std::size_t e = s.size();
    while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1])))
        --e;
    return s.substr(b, e - b);
}

std::string toUpper(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return s;
}

// 按逗号切分并 trim，返回原始 token（供 TOOL PATH / FEDRAT 等需要识别文本字段时用）。
std::vector<std::string> splitTokens(const std::string& s) {
    std::vector<std::string> out;
    std::string cur;
    for (char c : s) {
        if (c == ',') {
            out.push_back(trim(cur));
            cur.clear();
        } else {
            cur.push_back(c);
        }
    }
    out.push_back(trim(cur));
    return out;
}

// 把逗号分隔的数字串解析为 double 列表；空/非数字 token 跳过。
std::vector<double> splitDoubles(const std::string& s) {
    std::vector<double> out;
    for (const std::string& tok : splitTokens(s)) {
        if (tok.empty())
            continue;
        char* end = nullptr;
        const double v = std::strtod(tok.c_str(), &end);
        if (end != tok.c_str())
            out.push_back(v);
    }
    return out;
}

Vec3 makePoint(const std::vector<double>& v, std::size_t base) {
    if (v.size() < base + 3)
        return {};
    return {v[base], v[base + 1], v[base + 2]};
}

// 由圆心/法向/半径 + 起止点反算 startAngle/sweepAngle（符号化小弧，与 arcPoint 约定一致）。
ArcGeometry makeArc(const Vec3& center, const Vec3& normal, double radius,
                    const Vec3& start, const Vec3& end) {
    ArcGeometry a;
    a.center = center;
    a.normal = normal.normalized();
    a.radius = radius;
    Vec3 u, v;
    arcBasis(a.normal, u, v);
    const Vec3 ds = start - center;
    const Vec3 de = end - center;
    a.startAngle = std::atan2(ds.dot(v), ds.dot(u));
    const double cross = ds.cross(de).dot(a.normal);
    const double dot = ds.dot(de);
    a.sweepAngle = std::atan2(cross, dot);
    return a;
}

} // namespace

AptParseResult parseApt(const std::string& text) {
    AptParseResult result;
    Toolpath& tp = result.apt.toolpath;

    // 去掉可能存在的 UTF-8 BOM。
    std::string body = text;
    if (body.size() >= 3 && static_cast<unsigned char>(body[0]) == 0xEF &&
        static_cast<unsigned char>(body[1]) == 0xBB && static_cast<unsigned char>(body[2]) == 0xBF)
        body.erase(0, 3);

    bool hasStart = false;
    Vec3 currentPoint;
    Vec3 currentToolAxis{0.0, 0.0, 1.0};   // 当前刀轴 ijk（最近一次 GOTO 的 i,j,k；缺省 +Z）
    bool pendingArc = false;
    Vec3 arcCenter, arcNormal;
    double arcRadius = 0.0;
    MotionType currentMotion = MotionType::Cutting;
    double currentFeed = 0.0;
    std::uint64_t nextId = 1;
    bool ended = false;
    std::size_t lineNo = 0;   // 当前 CLS 源文件行号（1 起），供段↔行映射

    auto pushSegment = [&](SegmentGeometry geom) {
        ToolpathSegment seg;
        seg.id = nextId++;
        seg.geometry = std::move(geom);
        seg.motionType = currentMotion;
        seg.feedRate = currentFeed;
        seg.isCutting = isCuttingMotion(currentMotion);
        seg.toolAxis = currentToolAxis;   // 段终点刀位（本条 GOTO）的刀轴 ijk
        tp.segments.push_back(std::move(seg));
        result.apt.segmentLines.push_back(lineNo);
    };

    std::istringstream in(body);
    std::string line;
    while (std::getline(in, line)) {
        ++lineNo;
        std::string t = trim(line);
        if (t.empty())
            continue;
        if (t.rfind("$$", 0) == 0)
            continue;   // 注释

        const std::string upper = toUpper(t);
        if (upper == "END-OF-PATH") {
            ended = true;
            break;
        }

        const std::size_t slash = t.find('/');
        if (slash == std::string::npos) {
            // 头部信息行（信息列表创建者 … / 刀轨列表有 N 行。）等无关键字行，跳过。
            continue;
        }

        const std::string keyword = toUpper(trim(t.substr(0, slash)));
        const std::string rest = trim(t.substr(slash + 1));

        if (keyword == "TOOL PATH") {
            const auto tok = splitTokens(rest);
            if (!tok.empty())
                tp.name = tok[0];
            // <name>,TOOL,<toolName>
            if (tok.size() >= 3 && toUpper(tok[1]) == "TOOL")
                tp.toolId = tok[2];
        } else if (keyword == "TLDATA") {
            const auto tok = splitTokens(rest);
            if (!tok.empty())
                result.apt.toolType = toUpper(tok[0]);
            for (std::size_t i = 1; i < tok.size(); ++i) {
                char* end = nullptr;
                const double v = std::strtod(tok[i].c_str(), &end);
                if (end != tok[i].c_str())
                    result.apt.toolParameters.push_back(v);
            }
        } else if (keyword == "MSYS") {
            const auto v = splitDoubles(rest);
            if (v.size() >= 9) {
                result.apt.msys.origin = makePoint(v, 0);
                result.apt.msys.xAxis = makePoint(v, 3);
                result.apt.msys.yAxis = makePoint(v, 6);
                result.apt.msys.zAxis =
                    result.apt.msys.xAxis.cross(result.apt.msys.yAxis).normalized();
            }
        } else if (keyword == "PAINT") {
            const auto tok = splitTokens(rest);
            if (!tok.empty() && toUpper(tok[0]) == "COLOR" && tok.size() >= 2) {
                const int color = static_cast<int>(std::strtol(tok[1].c_str(), nullptr, 10));
                currentMotion = motionTypeFromClsColor(color);
            } else if (tok.size() >= 2 && toUpper(tok[0]) == "TOOL" &&
                       toUpper(tok[1]) == "NOMORE") {
                // PAINT/TOOL,NOMORE：隐藏刀具（仿真走到该行时刀具消失）。
                result.apt.toolDisplayEvents.push_back({lineNo, false});
            }
            // PAINT/PATH、PAINT/SPEED 等一律跳过。
        } else if (keyword == "FEDRAT") {
            const auto tok = splitTokens(rest);
            std::size_t feedIdx = 0;
            if (!tok.empty()) {
                const std::string first = toUpper(tok[0]);
                if (first == "MMPM" || first == "MMPR" || first == "MMPRM" || first == "IPM")
                    feedIdx = 1;
            }
            if (feedIdx < tok.size()) {
                char* end = nullptr;
                const double v = std::strtod(tok[feedIdx].c_str(), &end);
                if (end != tok[feedIdx].c_str())
                    currentFeed = v;
            }
        } else if (keyword == "GOTO") {
            const auto v = splitDoubles(rest);
            if (v.size() < 3) {
                result.errors.push_back("第 " + std::to_string(lineNo) + " 行 GOTO 坐标不足");
                continue;
            }
            const Vec3 p = makePoint(v, 0);
            // 刀轴 ijk：GOTO/x,y,z,i,j,k 的第 4~6 个数字；三轴刀路往往只首条 GOTO 带 ijk，
            // 其余省略，故缺省时继承上一刀位点的刀轴（初始 +Z）。
            if (v.size() >= 6)
                currentToolAxis = makePoint(v, 3);
            if (!hasStart) {
                currentPoint = p;
                hasStart = true;
                result.apt.startToolAxis = currentToolAxis;
                result.apt.startLine = lineNo;
                continue;
            }
            if (pendingArc) {
                const ArcGeometry arc = makeArc(arcCenter, arcNormal, arcRadius, currentPoint, p);
                pushSegment(arc);
                pendingArc = false;
            } else {
                pushSegment(LineGeometry{currentPoint, p});
            }
            currentPoint = p;
        } else if (keyword == "CIRCLE") {
            const auto v = splitDoubles(rest);
            if (v.size() < 7) {
                result.errors.push_back("第 " + std::to_string(lineNo) + " 行 CIRCLE 参数不足");
                continue;
            }
            arcCenter = makePoint(v, 0);
            arcNormal = makePoint(v, 3);
            arcRadius = v[6];
            pendingArc = true;
        } else if (keyword == "LOAD") {
            const auto tok = splitTokens(rest);
            // LOAD/TOOL,<...>：调刀 → 仿真走到该行才显示刀具。
            if (!tok.empty() && toUpper(tok[0]) == "TOOL")
                result.apt.toolDisplayEvents.push_back({lineNo, true});
        } else if (keyword == "SPINDL" || keyword == "RAPID" ||
                   keyword == "CUTTER" || keyword == "SELECT" || keyword == "SEQNO" ||
                   keyword == "CYCLE" || keyword == "DRILL" || keyword == "BORE" ||
                   keyword == "THREAD" || keyword == "TAP" || keyword == "REAM") {
            // 转速/固定循环等：本解析器暂不展开（path.txt 不含固定循环）。
            if (keyword == "CYCLE" || keyword == "DRILL" || keyword == "BORE" ||
                keyword == "THREAD" || keyword == "TAP" || keyword == "REAM")
                result.warnings.push_back("第 " + std::to_string(lineNo) +
                                          " 行固定循环记录暂未展开");
        }
        // 其余未知关键字静默跳过。
    }

    if (hasStart && pendingArc)
        result.warnings.push_back("存在未闭合的 CIRCLE（其后无 GOTO）");

    if (tp.segments.empty()) {
        result.errors.push_back("未解析到任何刀路段");
        result.ok = false;
        return result;
    }

    tp.id = tp.name.empty() ? std::string("APT") : tp.name;
    if (tp.operationId.empty())
        tp.operationId = "apt";
    recomputeToolpathStats(tp, 10000.0);

    result.ok = result.errors.empty();
    if (!ended)
        result.warnings.push_back("未遇到 END-OF-PATH");
    return result;
}

AptParseResult parseAptFile(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        AptParseResult result;
        result.errors.push_back("无法打开文件：" + path);
        return result;
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    return parseApt(ss.str());
}

} // namespace camx::cam
