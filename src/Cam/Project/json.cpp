#include "Cam/Project/json.h"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <sstream>

namespace camx::cam {

namespace {

void appendEscaped(std::string& out, const std::string& s) {
    out.push_back('"');
    for (unsigned char c : s) {
        switch (c) {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\b': out += "\\b"; break;
        case '\f': out += "\\f"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
            if (c < 0x20) {
                char buf[7];
                std::snprintf(buf, sizeof(buf), "\\u%04x", c);
                out += buf;
            } else {
                out.push_back(static_cast<char>(c));
            }
        }
    }
    out.push_back('"');
}

void appendUtf8(std::string& out, unsigned int cp) {
    if (cp <= 0x7F) {
        out.push_back(static_cast<char>(cp));
    } else if (cp <= 0x7FF) {
        out.push_back(static_cast<char>(0xC0 | (cp >> 6)));
        out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else if (cp <= 0xFFFF) {
        out.push_back(static_cast<char>(0xE0 | (cp >> 12)));
        out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
        out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else {
        out.push_back(static_cast<char>(0xF0 | (cp >> 18)));
        out.push_back(static_cast<char>(0x80 | ((cp >> 12) & 0x3F)));
        out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
        out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    }
}

class Parser {
public:
    Parser(const std::string& text, std::string* error) : m_text(text), m_error(error) {}

    bool parseValue(Json& out) {
        skipWs();
        if (m_pos >= m_text.size())
            return fail("意外结束");
        const char c = m_text[m_pos];
        if (c == '{') return parseObject(out);
        if (c == '[') return parseArray(out);
        if (c == '"') {
            std::string s;
            if (!parseString(s)) return false;
            out = Json::makeString(std::move(s));
            return true;
        }
        if (c == 't') {
            if (!consume("true")) return false;
            out = Json::makeBool(true);
            return true;
        }
        if (c == 'f') {
            if (!consume("false")) return false;
            out = Json::makeBool(false);
            return true;
        }
        if (c == 'n') {
            if (!consume("null")) return false;
            out = Json::makeNull();
            return true;
        }
        return parseNumber(out);
    }

    bool finish() {
        skipWs();
        if (m_pos != m_text.size())
            return fail("JSON 末尾存在多余字符");
        return true;
    }

private:
    bool fail(const std::string& msg) {
        if (m_error)
            *m_error = msg + "（位置 " + std::to_string(m_pos) + "）";
        return false;
    }

    void skipWs() {
        while (m_pos < m_text.size()) {
            const char c = m_text[m_pos];
            if (c == ' ' || c == '\t' || c == '\n' || c == '\r')
                ++m_pos;
            else
                break;
        }
    }

    bool consume(const char* lit) {
        const std::size_t n = std::char_traits<char>::length(lit);
        if (m_text.compare(m_pos, n, lit) != 0)
            return fail("无效字面量");
        m_pos += n;
        return true;
    }

    bool parseObject(Json& out) {
        out = Json::makeObject();
        ++m_pos;   // '{'
        skipWs();
        if (m_pos < m_text.size() && m_text[m_pos] == '}') {
            ++m_pos;
            return true;
        }
        while (true) {
            skipWs();
            if (m_pos >= m_text.size() || m_text[m_pos] != '"')
                return fail("对象键必须是字符串");
            std::string key;
            if (!parseString(key))
                return false;
            skipWs();
            if (m_pos >= m_text.size() || m_text[m_pos] != ':')
                return fail("缺少 ':'");
            ++m_pos;
            Json value;
            if (!parseValue(value))
                return false;
            out.objectValue.emplace_back(std::move(key), std::move(value));
            skipWs();
            if (m_pos >= m_text.size())
                return fail("对象未闭合");
            if (m_text[m_pos] == ',') {
                ++m_pos;
                continue;
            }
            if (m_text[m_pos] == '}') {
                ++m_pos;
                return true;
            }
            return fail("对象中出现非法字符");
        }
    }

    bool parseArray(Json& out) {
        out = Json::makeArray();
        ++m_pos;   // '['
        skipWs();
        if (m_pos < m_text.size() && m_text[m_pos] == ']') {
            ++m_pos;
            return true;
        }
        while (true) {
            Json value;
            if (!parseValue(value))
                return false;
            out.arrayValue.push_back(std::move(value));
            skipWs();
            if (m_pos >= m_text.size())
                return fail("数组未闭合");
            if (m_text[m_pos] == ',') {
                ++m_pos;
                continue;
            }
            if (m_text[m_pos] == ']') {
                ++m_pos;
                return true;
            }
            return fail("数组中出现非法字符");
        }
    }

    bool parseString(std::string& out) {
        if (m_text[m_pos] != '"')
            return fail("缺少字符串起始引号");
        ++m_pos;
        while (m_pos < m_text.size()) {
            const char c = m_text[m_pos++];
            if (c == '"')
                return true;
            if (c != '\\') {
                out.push_back(c);
                continue;
            }
            if (m_pos >= m_text.size())
                return fail("转义序列不完整");
            const char e = m_text[m_pos++];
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
                if (m_pos + 4 > m_text.size())
                    return fail("\\u 转义不完整");
                unsigned int cp = 0;
                for (int i = 0; i < 4; ++i) {
                    const char h = m_text[m_pos++];
                    cp <<= 4;
                    if (h >= '0' && h <= '9') cp |= static_cast<unsigned>(h - '0');
                    else if (h >= 'a' && h <= 'f') cp |= static_cast<unsigned>(h - 'a' + 10);
                    else if (h >= 'A' && h <= 'F') cp |= static_cast<unsigned>(h - 'A' + 10);
                    else return fail("非法 \\u 十六进制");
                }
                appendUtf8(out, cp);
                break;
            }
            default:
                return fail("未知转义字符");
            }
        }
        return fail("字符串未闭合");
    }

    bool parseNumber(Json& out) {
        const std::size_t start = m_pos;
        if (m_pos < m_text.size() && (m_text[m_pos] == '-' || m_text[m_pos] == '+'))
            ++m_pos;
        bool digits = false;
        while (m_pos < m_text.size() && std::isdigit(static_cast<unsigned char>(m_text[m_pos]))) {
            ++m_pos;
            digits = true;
        }
        if (m_pos < m_text.size() && m_text[m_pos] == '.') {
            ++m_pos;
            while (m_pos < m_text.size() &&
                   std::isdigit(static_cast<unsigned char>(m_text[m_pos]))) {
                ++m_pos;
                digits = true;
            }
        }
        if (digits && m_pos < m_text.size() && (m_text[m_pos] == 'e' || m_text[m_pos] == 'E')) {
            ++m_pos;
            if (m_pos < m_text.size() && (m_text[m_pos] == '-' || m_text[m_pos] == '+'))
                ++m_pos;
            while (m_pos < m_text.size() &&
                   std::isdigit(static_cast<unsigned char>(m_text[m_pos])))
                ++m_pos;
        }
        if (!digits)
            return fail("无效数字");
        const std::string token = m_text.substr(start, m_pos - start);
        char* end = nullptr;
        const double v = std::strtod(token.c_str(), &end);
        if (!end || *end != '\0')
            return fail("无效数字");
        out = Json::makeNumber(v);
        return true;
    }

    const std::string& m_text;
    std::string* m_error = nullptr;
    std::size_t m_pos = 0;
};

} // namespace

Json Json::makeBool(bool v) {
    Json j;
    j.type = Type::Bool;
    j.boolValue = v;
    return j;
}
Json Json::makeNumber(double v) {
    Json j;
    j.type = Type::Number;
    j.numberValue = v;
    return j;
}
Json Json::makeString(std::string v) {
    Json j;
    j.type = Type::String;
    j.stringValue = std::move(v);
    return j;
}
Json Json::makeArray() {
    Json j;
    j.type = Type::Array;
    return j;
}
Json Json::makeObject() {
    Json j;
    j.type = Type::Object;
    return j;
}

const Json& Json::nullValue() {
    static const Json n;
    return n;
}

bool Json::has(const std::string& key) const {
    if (type != Type::Object)
        return false;
    for (const auto& kv : objectValue)
        if (kv.first == key)
            return true;
    return false;
}

const Json& Json::at(const std::string& key) const {
    if (type == Type::Object) {
        for (const auto& kv : objectValue)
            if (kv.first == key)
                return kv.second;
    }
    return nullValue();
}

Json& Json::operator[](const std::string& key) {
    if (type != Type::Object) {
        type = Type::Object;
        objectValue.clear();
    }
    for (auto& kv : objectValue)
        if (kv.first == key)
            return kv.second;
    objectValue.emplace_back(key, Json());
    return objectValue.back().second;
}

void Json::push_back(Json value) {
    if (type != Type::Array) {
        type = Type::Array;
        arrayValue.clear();
    }
    arrayValue.push_back(std::move(value));
}

double Json::number(const std::string& key, double fallback) const {
    const Json& v = at(key);
    return v.type == Type::Number ? v.numberValue : fallback;
}

int Json::integer(const std::string& key, int fallback) const {
    const Json& v = at(key);
    return v.type == Type::Number ? static_cast<int>(v.numberValue) : fallback;
}

bool Json::boolean(const std::string& key, bool fallback) const {
    const Json& v = at(key);
    return v.type == Type::Bool ? v.boolValue : fallback;
}

std::string Json::string(const std::string& key, const std::string& fallback) const {
    const Json& v = at(key);
    return v.type == Type::String ? v.stringValue : fallback;
}

void Json::dumpTo(std::string& out, int indent, int depth) const {
    const auto pad = [&](int d) {
        if (indent > 0)
            out.append(static_cast<std::size_t>(d * indent), ' ');
    };
    switch (type) {
    case Type::Null: out += "null"; break;
    case Type::Bool: out += boolValue ? "true" : "false"; break;
    case Type::Number: {
        std::ostringstream os;
        os << std::setprecision(17) << numberValue;
        std::string s = os.str();
        if (s == "nan" || s == "inf" || s == "-inf")
            s = "0";
        out += s;
        break;
    }
    case Type::String: appendEscaped(out, stringValue); break;
    case Type::Array: {
        if (arrayValue.empty()) {
            out += "[]";
            break;
        }
        out += "[";
        if (indent > 0) out += "\n";
        for (std::size_t i = 0; i < arrayValue.size(); ++i) {
            pad(depth + 1);
            arrayValue[i].dumpTo(out, indent, depth + 1);
            if (i + 1 < arrayValue.size()) out += ",";
            if (indent > 0) out += "\n";
        }
        pad(depth);
        out += "]";
        break;
    }
    case Type::Object: {
        if (objectValue.empty()) {
            out += "{}";
            break;
        }
        out += "{";
        if (indent > 0) out += "\n";
        for (std::size_t i = 0; i < objectValue.size(); ++i) {
            pad(depth + 1);
            appendEscaped(out, objectValue[i].first);
            out += indent > 0 ? ": " : ":";
            objectValue[i].second.dumpTo(out, indent, depth + 1);
            if (i + 1 < objectValue.size()) out += ",";
            if (indent > 0) out += "\n";
        }
        pad(depth);
        out += "}";
        break;
    }
    }
}

std::string Json::dump(int indent) const {
    std::string out;
    dumpTo(out, indent, 0);
    return out;
}

bool Json::parse(const std::string& text, Json& out, std::string* error) {
    Parser parser(text, error);
    if (!parser.parseValue(out))
        return false;
    return parser.finish();
}

} // namespace camx::cam
