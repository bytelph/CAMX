#include "ToolLib/tool_library.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <utility>

namespace camx::toollib {
namespace {

// ======================= 内部 JSON 值 + 解析器 =======================
// 仅服务于刀具库的固定结构；足够健壮（字符串转义/\uXXXX/数值/嵌套），
// 且不引入任何第三方或 Qt 依赖。

struct J {
    enum Type { Null, Bool, Num, Str, Arr, Obj };
    Type type = Null;
    bool b = false;
    double n = 0.0;
    std::string s;
    std::vector<J> arr;
    std::vector<std::pair<std::string, J>> obj;

    const J* find(const char* key) const {
        if (type != Obj) return nullptr;
        for (const auto& kv : obj)
            if (kv.first == key) return &kv.second;
        return nullptr;
    }
};

class Parser {
public:
    explicit Parser(const std::string& src) : src_(src) {}

    bool parse(J& out) {
        skipWs();
        if (!parseValue(out)) return false;
        skipWs();
        return pos_ == src_.size();
    }

private:
    const std::string& src_;
    size_t pos_ = 0;

    void skipWs() {
        while (pos_ < src_.size()) {
            const char c = src_[pos_];
            if (c == ' ' || c == '\t' || c == '\n' || c == '\r')
                ++pos_;
            else
                break;
        }
    }

    bool readHex4(unsigned& out) {
        if (pos_ + 4 > src_.size()) return false;
        unsigned v = 0;
        for (int i = 0; i < 4; ++i) {
            const char c = src_[pos_++];
            v <<= 4;
            if (c >= '0' && c <= '9') v |= unsigned(c - '0');
            else if (c >= 'a' && c <= 'f') v |= unsigned(c - 'a' + 10);
            else if (c >= 'A' && c <= 'F') v |= unsigned(c - 'A' + 10);
            else return false;
        }
        out = v;
        return true;
    }

    static void appendUtf8(std::string& out, unsigned cp) {
        if (cp <= 0x7F) {
            out.push_back(char(cp));
        } else if (cp <= 0x7FF) {
            out.push_back(char(0xC0 | (cp >> 6)));
            out.push_back(char(0x80 | (cp & 0x3F)));
        } else if (cp <= 0xFFFF) {
            out.push_back(char(0xE0 | (cp >> 12)));
            out.push_back(char(0x80 | ((cp >> 6) & 0x3F)));
            out.push_back(char(0x80 | (cp & 0x3F)));
        } else {
            out.push_back(char(0xF0 | (cp >> 18)));
            out.push_back(char(0x80 | ((cp >> 12) & 0x3F)));
            out.push_back(char(0x80 | ((cp >> 6) & 0x3F)));
            out.push_back(char(0x80 | (cp & 0x3F)));
        }
    }

    bool parseString(std::string& out) {
        if (pos_ >= src_.size() || src_[pos_] != '"') return false;
        ++pos_;
        out.clear();
        while (pos_ < src_.size()) {
            const unsigned char c = static_cast<unsigned char>(src_[pos_++]);
            if (c == '"') return true;
            if (c != '\\') {
                out.push_back(char(c));
                continue;
            }
            if (pos_ >= src_.size()) return false;
            const char e = src_[pos_++];
            switch (e) {
            case '"': out.push_back('"'); break;
            case '\\': out.push_back('\\'); break;
            case '/': out.push_back('/'); break;
            case 'b': out.push_back('\b'); break;
            case 'f': out.push_back('\f'); break;
            case 'n': out.push_back('\n'); break;
            case 'r': out.push_back('\r'); break;
            case 't': out.push_back('\t'); break;
            case 'u': {
                unsigned cp = 0;
                if (!readHex4(cp)) return false;
                if (cp >= 0xD800 && cp <= 0xDBFF) {
                    // UTF-16 代理对
                    if (pos_ + 1 < src_.size() && src_[pos_] == '\\' && src_[pos_ + 1] == 'u') {
                        pos_ += 2;
                        unsigned lo = 0;
                        if (!readHex4(lo)) return false;
                        cp = 0x10000u + ((cp - 0xD800u) << 10) + (lo - 0xDC00u);
                    }
                }
                appendUtf8(out, cp);
                break;
            }
            default:
                return false;
            }
        }
        return false;
    }

    bool parseNumber(J& v) {
        const size_t start = pos_;
        if (pos_ < src_.size() && (src_[pos_] == '-' || src_[pos_] == '+')) ++pos_;
        while (pos_ < src_.size()) {
            const char c = src_[pos_];
            if ((c >= '0' && c <= '9') || c == '.' || c == 'e' || c == 'E' ||
                c == '+' || c == '-')
                ++pos_;
            else
                break;
        }
        if (pos_ == start) return false;
        const std::string tok = src_.substr(start, pos_ - start);
        char* end = nullptr;
        const double val = std::strtod(tok.c_str(), &end);
        if (!end || *end != '\0') return false;
        v.type = J::Num;
        v.n = val;
        return true;
    }

    bool parseBool(J& v) {
        if (src_.compare(pos_, 4, "true") == 0) {
            pos_ += 4;
            v.type = J::Bool;
            v.b = true;
            return true;
        }
        if (src_.compare(pos_, 5, "false") == 0) {
            pos_ += 5;
            v.type = J::Bool;
            v.b = false;
            return true;
        }
        return false;
    }

    bool parseArray(J& v) {
        v.type = J::Arr;
        ++pos_; // '['
        skipWs();
        if (pos_ < src_.size() && src_[pos_] == ']') {
            ++pos_;
            return true;
        }
        while (true) {
            J item;
            if (!parseValue(item)) return false;
            v.arr.push_back(std::move(item));
            skipWs();
            if (pos_ >= src_.size()) return false;
            const char c = src_[pos_++];
            if (c == ',') continue;
            if (c == ']') return true;
            return false;
        }
    }

    bool parseObject(J& v) {
        v.type = J::Obj;
        ++pos_; // '{'
        skipWs();
        if (pos_ < src_.size() && src_[pos_] == '}') {
            ++pos_;
            return true;
        }
        while (true) {
            skipWs();
            std::string key;
            if (!parseString(key)) return false;
            skipWs();
            if (pos_ >= src_.size() || src_[pos_] != ':') return false;
            ++pos_;
            J val;
            if (!parseValue(val)) return false;
            v.obj.emplace_back(std::move(key), std::move(val));
            skipWs();
            if (pos_ >= src_.size()) return false;
            const char c = src_[pos_++];
            if (c == ',') continue;
            if (c == '}') return true;
            return false;
        }
    }

    bool parseValue(J& v) {
        skipWs();
        if (pos_ >= src_.size()) return false;
        const char c = src_[pos_];
        if (c == '{') return parseObject(v);
        if (c == '[') return parseArray(v);
        if (c == '"') {
            v.type = J::Str;
            return parseString(v.s);
        }
        if (c == 't' || c == 'f') return parseBool(v);
        if (c == 'n') {
            if (src_.compare(pos_, 4, "null") == 0) {
                pos_ += 4;
                v.type = J::Null;
                return true;
            }
            return false;
        }
        return parseNumber(v);
    }
};

// ======================= 读取工具（容忍缺字段/字符串数字） =======================
std::string getStr(const J& o, const char* k, const std::string& def = "") {
    const J* v = o.find(k);
    return (v && v->type == J::Str) ? v->s : def;
}

double getNum(const J& o, const char* k, double def = 0.0) {
    const J* v = o.find(k);
    if (!v) return def;
    if (v->type == J::Num) return v->n;
    if (v->type == J::Bool) return v->b ? 1.0 : 0.0;
    if (v->type == J::Str) {
        char* end = nullptr;
        const double d = std::strtod(v->s.c_str(), &end);
        if (end && end != v->s.c_str()) return d;
    }
    return def;
}

int getInt(const J& o, const char* k, int def = 0) {
    return static_cast<int>(std::llround(getNum(o, k, double(def))));
}

bool getBool(const J& o, const char* k, bool def = false) {
    const J* v = o.find(k);
    if (!v) return def;
    if (v->type == J::Bool) return v->b;
    if (v->type == J::Num) return v->n != 0.0;
    return def;
}

// ======================= 写 JSON =======================
void pad(std::string& o, int depth) {
    o.append(static_cast<size_t>(depth) * 2, ' ');
}

void writeStr(std::string& o, const std::string& s) {
    o.push_back('"');
    for (const unsigned char c : s) {
        switch (c) {
        case '"': o += "\\\""; break;
        case '\\': o += "\\\\"; break;
        case '\n': o += "\\n"; break;
        case '\r': o += "\\r"; break;
        case '\t': o += "\\t"; break;
        case '\b': o += "\\b"; break;
        case '\f': o += "\\f"; break;
        default:
            if (c < 0x20) {
                char buf[8];
                std::snprintf(buf, sizeof(buf), "\\u%04x", c);
                o += buf;
            } else {
                o.push_back(char(c)); // UTF-8 直通
            }
        }
    }
    o.push_back('"');
}

void key(std::string& o, const char* k) {
    writeStr(o, k);
    o += ": ";
}

void writeNum(std::string& o, double v) {
    if (!std::isfinite(v)) v = 0.0;
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.17g", v);
    o += buf;
}

void writeSections(std::string& o, const std::vector<HolderSection>& secs, int d) {
    o += "[";
    if (!secs.empty()) {
        o += "\n";
        for (size_t i = 0; i < secs.size(); ++i) {
            pad(o, d + 1);
            o += "{ ";
            key(o, "D"); writeNum(o, secs[i].D); o += ", ";
            key(o, "L"); writeNum(o, secs[i].L); o += ", ";
            key(o, "B"); writeNum(o, secs[i].B); o += ", ";
            key(o, "R"); writeNum(o, secs[i].R);
            o += " }";
            if (i + 1 < secs.size()) o += ",";
            o += "\n";
        }
        pad(o, d);
    }
    o += "]";
}

void writeToolParams(std::string& o, const ToolParams& p, int d) {
    o += "{\n";
    pad(o, d + 1); key(o, "id");    writeStr(o, p.id);    o += ",\n";
    pad(o, d + 1); key(o, "name");  writeStr(o, p.name);  o += ",\n";
    pad(o, d + 1); key(o, "spec");  writeStr(o, p.spec);  o += ",\n";
    pad(o, d + 1); key(o, "desc");  writeStr(o, p.desc);  o += ",\n";
    pad(o, d + 1); key(o, "D");     writeNum(o, p.D);     o += ",\n";
    pad(o, d + 1); key(o, "R");     writeNum(o, p.R);     o += ",\n";
    pad(o, d + 1); key(o, "LC");    writeNum(o, p.LC);    o += ",\n";
    pad(o, d + 1); key(o, "B");     writeNum(o, p.B);     o += ",\n";
    pad(o, d + 1); key(o, "LT");    writeNum(o, p.LT);    o += ",\n";
    pad(o, d + 1); key(o, "DB");    writeNum(o, p.DB);    o += ",\n";
    pad(o, d + 1); key(o, "D1");    writeNum(o, p.D1);    o += ",\n";
    pad(o, d + 1); key(o, "L1");    writeNum(o, p.L1);    o += ",\n";
    pad(o, d + 1); key(o, "D2");    writeNum(o, p.D2);    o += ",\n";
    pad(o, d + 1); key(o, "L2");    writeNum(o, p.L2);    o += ",\n";
    pad(o, d + 1); key(o, "feed");  writeNum(o, p.feed);  o += ",\n";
    pad(o, d + 1); key(o, "speed"); writeNum(o, p.speed); o += ",\n";
    pad(o, d + 1); key(o, "flutes"); o += std::to_string(p.flutes); o += ",\n";
    pad(o, d + 1); key(o, "probeFeed");  writeNum(o, p.probeFeed);  o += ",\n";
    pad(o, d + 1); key(o, "probeFeed2"); writeNum(o, p.probeFeed2); o += ",\n";
    pad(o, d + 1); key(o, "probeHead");   writeStr(o, p.probeHead);   o += ",\n";
    pad(o, d + 1); key(o, "probeHolder"); writeStr(o, p.probeHolder); o += ",\n";
    pad(o, d + 1); key(o, "mode");   o += std::to_string(p.mode);   o += "\n";
    pad(o, d); o += "}";
}

void writeHolderParams(std::string& o, const HolderParams& p, int d) {
    o += "{\n";
    pad(o, d + 1); key(o, "id");     writeStr(o, p.id);   o += ",\n";
    pad(o, d + 1); key(o, "name");   writeStr(o, p.name); o += ",\n";
    pad(o, d + 1); key(o, "spec");   writeStr(o, p.spec); o += ",\n";
    pad(o, d + 1); key(o, "desc");   writeStr(o, p.desc); o += ",\n";
    pad(o, d + 1); key(o, "custom"); o += p.custom ? "true" : "false"; o += ",\n";
    pad(o, d + 1); key(o, "sections"); writeSections(o, p.sections, d + 1); o += "\n";
    pad(o, d); o += "}";
}

void writeAssembly(std::string& o, const Assembly& a, int d) {
    o += "{\n";
    pad(o, d + 1); key(o, "id");         writeStr(o, a.id);   o += ",\n";
    pad(o, d + 1); key(o, "number");     o += std::to_string(a.number); o += ",\n";
    pad(o, d + 1); key(o, "asmId");      writeStr(o, a.asmId); o += ",\n";
    pad(o, d + 1); key(o, "asmDesc");    writeStr(o, a.asmDesc); o += ",\n";
    pad(o, d + 1); key(o, "clampPoint"); writeStr(o, a.clampPoint); o += ",\n";
    pad(o, d + 1); key(o, "expanded");   o += a.expanded ? "true" : "false"; o += ",\n";

    pad(o, d + 1); key(o, "hasTool");    o += a.hasTool ? "true" : "false"; o += ",\n";
    pad(o, d + 1); key(o, "toolLabel");  writeStr(o, a.toolLabel); o += ",\n";
    pad(o, d + 1); key(o, "toolKind");   writeStr(o, a.toolKind); o += ",\n";
    pad(o, d + 1); key(o, "toolParams");
    if (a.hasTool) writeToolParams(o, a.toolParams, d + 1);
    else o += "null";
    o += ",\n";

    pad(o, d + 1); key(o, "hasHolder");  o += a.hasHolder ? "true" : "false"; o += ",\n";
    pad(o, d + 1); key(o, "holderLabel"); writeStr(o, a.holderLabel); o += ",\n";
    pad(o, d + 1); key(o, "holderKind");  writeStr(o, a.holderKind); o += ",\n";
    pad(o, d + 1); key(o, "holderParams");
    if (a.hasHolder) writeHolderParams(o, a.holderParams, d + 1);
    else o += "null";
    o += "\n";
    pad(o, d); o += "}";
}

// ======================= 读 JSON → 结构体 =======================
HolderSection readSection(const J& o) {
    HolderSection s;
    s.D = getNum(o, "D", s.D);
    s.L = getNum(o, "L", s.L);
    s.B = getNum(o, "B", s.B);
    s.R = getNum(o, "R", s.R);
    return s;
}

ToolParams readToolParams(const J& o) {
    ToolParams p;
    p.id = getStr(o, "id", p.id);
    p.name = getStr(o, "name", p.name);
    p.spec = getStr(o, "spec", p.spec);
    p.desc = getStr(o, "desc", p.desc);
    p.D = getNum(o, "D", p.D);
    p.R = getNum(o, "R", p.R);
    p.LC = getNum(o, "LC", p.LC);
    p.B = getNum(o, "B", p.B);
    p.LT = getNum(o, "LT", p.LT);
    p.DB = getNum(o, "DB", p.DB);
    p.D1 = getNum(o, "D1", p.D1);
    p.L1 = getNum(o, "L1", p.L1);
    p.D2 = getNum(o, "D2", p.D2);
    p.L2 = getNum(o, "L2", p.L2);
    p.feed = getNum(o, "feed", p.feed);
    p.speed = getNum(o, "speed", p.speed);
    p.flutes = getInt(o, "flutes", p.flutes);
    p.probeFeed  = getNum(o, "probeFeed", p.probeFeed);
    p.probeFeed2 = getNum(o, "probeFeed2", p.probeFeed2);
    p.probeHead = getStr(o, "probeHead", p.probeHead);
    p.probeHolder = getStr(o, "probeHolder", p.probeHolder);
    p.mode = getInt(o, "mode", p.mode);
    return p;
}

HolderParams readHolderParams(const J& o) {
    HolderParams p;
    p.id = getStr(o, "id", p.id);
    p.name = getStr(o, "name", p.name);
    p.spec = getStr(o, "spec", p.spec);
    p.desc = getStr(o, "desc", p.desc);
    p.custom = getBool(o, "custom", p.custom);
    const J* secs = o.find("sections");
    if (secs && secs->type == J::Arr) {
        for (const auto& s : secs->arr)
            if (s.type == J::Obj) p.sections.push_back(readSection(s));
    }
    return p;
}

Assembly readAssembly(const J& o) {
    Assembly a;
    a.id = getStr(o, "id");
    a.number = getInt(o, "number", 0);
    a.asmId = getStr(o, "asmId");
    a.asmDesc = getStr(o, "asmDesc");
    a.clampPoint = getStr(o, "clampPoint", a.clampPoint);
    a.expanded = getBool(o, "expanded", true);

    const J* tp = o.find("toolParams");
    const bool hasToolObj = tp && tp->type == J::Obj;
    a.hasTool = getBool(o, "hasTool", hasToolObj);
    a.toolLabel = getStr(o, "toolLabel");
    a.toolKind = getStr(o, "toolKind");
    if (hasToolObj)
        a.toolParams = readToolParams(*tp);
    else if (a.hasTool)
        a.toolParams = ToolLibrary::defaultToolParams(a.toolKind, a.toolLabel);

    const J* hp = o.find("holderParams");
    const bool hasHolderObj = hp && hp->type == J::Obj;
    a.hasHolder = getBool(o, "hasHolder", hasHolderObj);
    a.holderLabel = getStr(o, "holderLabel");
    a.holderKind = getStr(o, "holderKind");
    if (hasHolderObj)
        a.holderParams = readHolderParams(*hp);
    else if (a.hasHolder)
        a.holderParams = ToolLibrary::defaultHolderParams();

    return a;
}

std::string upperAscii(std::string s) {
    for (char& c : s)
        if (c >= 'a' && c <= 'z') c = char(c - 'a' + 'A');
    return s;
}

} // namespace

// ======================= 默认工厂 =======================
ToolParams ToolLibrary::defaultToolParams(const std::string& kind, const std::string& label) {
    // 探针（球头探针 / 雷尼绍探头）：测球 + 台阶测杆，参数语义见 ToolParamsPanel/ProbeParamsPanel。
    const bool isProbe = (kind == "probe_ball" || kind == "renishaw");
    if (isProbe) {
        ToolParams p;
        p.id = upperAscii(kind) + "001";
        p.name = label;
        p.spec = "D5_L60_S3_EWL45";   // 型号：D5 测球 / L60 总长 / S3 杆径 / EWL45 有效工作长
        p.desc = upperAscii(kind);
        p.D  = 5.0;    // 测球直径
        p.LT = 60.0;   // 总长
        p.D1 = 3.0;    // 细杆直径
        p.L1 = 45.0;   // 台阶（锥面）下端高度
        p.D2 = 6.0;    // 粗杆直径
        p.L2 = 53.0;   // 台阶（锥面）上端高度
        p.DB = 3.0;    // 笔直模式的杆径
        p.LC = 0.0;
        p.mode = 1;    // 默认台阶
        p.probeFeed  = 200.0;   // 探测进给
        p.probeFeed2 = 50.0;    // 二次探测进给
        p.probeHead = "RMP60";  // 探头座（默认 RMP60）
        p.probeHolder = "HSK63A_Renishaw";  // 探头接口刀柄（默认 HSK63A_Renishaw）
        return p;
    }

    const bool isBall = (kind == "ball");
    const bool isBull = (kind == "bull");
    ToolParams p;
    p.id = upperAscii(kind) + "001";
    p.name = label;
    p.spec = std::string("D10*R") + (isBall ? "5" : (isBull ? "2" : "0")) + "*0°*30*D0*100L*4F";
    p.desc = upperAscii(kind);
    p.D = 10.0;
    p.R = isBall ? 5.0 : (isBull ? 2.0 : 0.0);   // 球头 R=D/2、牛鼻 R=2、平底 R=0
    p.LC = 30.0;
    p.B = 0.0;
    p.LT = 100.0;
    p.DB = 0.0;
    p.D1 = 0.0;
    p.L1 = 0.0;
    p.D2 = 0.0;
    p.L2 = 0.0;
    p.feed = 0.0;
    p.speed = 0.0;
    p.flutes = 4;
    p.mode = 0;
    return p;
}

HolderSection ToolLibrary::defaultHolderSection() {
    HolderSection s;
    s.D = 25.0;
    s.L = 20.0;
    s.B = 3.0;
    s.R = 2.0;
    return s;
}

HolderParams ToolLibrary::defaultHolderParams() {
    HolderParams p;
    p.id = "HSEC001";
    p.name.clear();
    p.spec.clear();
    p.desc.clear();
    p.custom = false;
    HolderSection s1; s1.D = 15.0; s1.L = 6.0;  s1.B = 0.0; s1.R = 0.0;
    HolderSection s2; s2.D = 25.0; s2.L = 20.0; s2.B = 3.0; s2.R = 2.0;
    p.sections.push_back(s1);
    p.sections.push_back(s2);
    return p;
}

// ======================= 装配构造 =======================
Assembly ToolLibrary::makeToolAssembly(const std::string& label, const std::string& kind) {
    ++equipSeq;
    Assembly a;
    a.id = "T" + std::to_string(equipSeq);
    a.number = equipSeq;
    char buf[16];
    std::snprintf(buf, sizeof(buf), "ASMB%05d", equipSeq);
    a.asmId = buf;
    a.hasTool = true;
    a.toolLabel = label;
    a.toolKind = kind;
    a.toolParams = defaultToolParams(kind, label);
    a.asmDesc = a.toolParams.spec;
    a.expanded = true;
    assemblies.push_back(a);
    return a;
}

int ToolLibrary::attachHolder(int index, const std::string& label, const std::string& kind) {
    HolderParams params = defaultHolderParams();
    if (index >= 0 && index < static_cast<int>(assemblies.size())) {
        Assembly& a = assemblies[static_cast<size_t>(index)];
        a.hasHolder = true;
        a.holderLabel = label;
        a.holderKind = kind;
        a.holderParams = params;
        return index;
    }
    ++equipSeq;
    Assembly a;
    a.id = "T" + std::to_string(equipSeq);
    a.number = equipSeq;
    char buf[16];
    std::snprintf(buf, sizeof(buf), "ASMB%05d", equipSeq);
    a.asmId = buf;
    a.hasHolder = true;
    a.holderLabel = label;
    a.holderKind = kind;
    a.holderParams = params;
    a.expanded = true;
    assemblies.push_back(a);
    return static_cast<int>(assemblies.size()) - 1;
}

// ======================= 归一化 =======================
void ToolLibrary::normalize() {
    int maxSeq = 0;
    for (size_t i = 0; i < assemblies.size(); ++i) {
        Assembly& a = assemblies[i];
        if (a.number <= 0)
            a.number = static_cast<int>(i) + 1;
        if (a.id.empty())
            a.id = "T" + std::to_string(a.number);
        if (a.asmId.empty()) {
            char buf[16];
            std::snprintf(buf, sizeof(buf), "ASMB%05d", a.number);
            a.asmId = buf;
        }
        if (a.asmDesc.empty()) {
            if (a.hasTool)
                a.asmDesc = a.toolParams.spec;
            else if (a.hasHolder)
                a.asmDesc = a.holderParams.spec;
        }

        if (a.hasTool) {
            ToolParams& t = a.toolParams;
            if (!std::isfinite(t.D) || t.D < 0) t.D = 0;
            if (!std::isfinite(t.R) || t.R < 0) t.R = 0;
            if (!std::isfinite(t.LC) || t.LC < 0) t.LC = 0;
            if (!std::isfinite(t.LT) || t.LT < 0) t.LT = 0;
            if (!std::isfinite(t.B) || t.B < 0) t.B = 0;
            if (!std::isfinite(t.DB) || t.DB < 0) t.DB = 0;
            if (!std::isfinite(t.D1) || t.D1 < 0) t.D1 = 0;
            if (!std::isfinite(t.L1) || t.L1 < 0) t.L1 = 0;
            if (!std::isfinite(t.D2) || t.D2 < 0) t.D2 = 0;
            if (!std::isfinite(t.L2) || t.L2 < 0) t.L2 = 0;
            if (t.flutes < 0) t.flutes = 0;
            if (!std::isfinite(t.probeFeed) || t.probeFeed < 0) t.probeFeed = 0;
            if (!std::isfinite(t.probeFeed2) || t.probeFeed2 < 0) t.probeFeed2 = 0;
        }
        if (a.hasHolder) {
            HolderParams& h = a.holderParams;
            if (h.sections.empty())
                h.sections.push_back(defaultHolderSection());
            for (auto& s : h.sections) {
                if (!std::isfinite(s.D) || s.D < 0) s.D = 0;
                if (!std::isfinite(s.L) || s.L < 0) s.L = 0;
                if (!std::isfinite(s.B) || s.B < 0) s.B = 0;
                if (!std::isfinite(s.R) || s.R < 0) s.R = 0;
                if (s.B > s.D) s.B = s.D;
            }
        }
        if (a.number > maxSeq) maxSeq = a.number;
    }
    if (equipSeq < maxSeq)
        equipSeq = maxSeq;
}

// ======================= 序列化 =======================
std::string ToolLibrary::toJson() const {
    std::string o;
    o += "{\n";
    pad(o, 1); key(o, "version");  o += "1,\n";
    pad(o, 1); key(o, "equipSeq"); o += std::to_string(equipSeq); o += ",\n";
    pad(o, 1); key(o, "assemblies");
    o += "[";
    if (!assemblies.empty()) {
        o += "\n";
        for (size_t i = 0; i < assemblies.size(); ++i) {
            pad(o, 2);
            writeAssembly(o, assemblies[i], 2);
            if (i + 1 < assemblies.size()) o += ",";
            o += "\n";
        }
        pad(o, 1);
    }
    o += "]\n";
    o += "}\n";
    return o;
}

bool ToolLibrary::fromJson(const std::string& text) {
    J root;
    Parser p(text);
    if (!p.parse(root) || root.type != J::Obj)
        return false;

    ToolLibrary lib;
    lib.equipSeq = getInt(root, "equipSeq", 0);
    const J* arr = root.find("assemblies");
    if (arr && arr->type == J::Arr) {
        for (const auto& e : arr->arr)
            if (e.type == J::Obj)
                lib.assemblies.push_back(readAssembly(e));
    }
    lib.normalize();
    *this = std::move(lib);
    return true;
}

// ======================= 示例库 =======================
ToolLibrary ToolLibrary::defaultSeeded() {
    ToolLibrary lib;
    // T1：仅刀柄
    lib.attachHolder(-1, "参数化刀柄", "holder_param");
    // T2：球头刀 + 刀柄
    lib.makeToolAssembly("球头刀", "ball");
    lib.attachHolder(static_cast<int>(lib.assemblies.size()) - 1, "参数化刀柄", "holder_param");
    return lib;
}

} // namespace camx::toollib
