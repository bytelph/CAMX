#include "Sim/Machine/xml_lite.h"

#include <cctype>
#include <cstddef>
#include <string>
#include <utility>

namespace camx::sim::xml {

namespace {

std::string decodeEntities(const std::string& raw) {
    std::string out;
    out.reserve(raw.size());
    for (std::size_t i = 0; i < raw.size(); ++i) {
        if (raw[i] != '&') {
            out.push_back(raw[i]);
            continue;
        }
        const std::size_t semi = raw.find(';', i + 1);
        if (semi == std::string::npos || semi - i > 10) {
            out.push_back('&');
            continue;
        }
        const std::string ent = raw.substr(i + 1, semi - i - 1);
        if (ent == "amp") {
            out.push_back('&');
        } else if (ent == "lt") {
            out.push_back('<');
        } else if (ent == "gt") {
            out.push_back('>');
        } else if (ent == "quot") {
            out.push_back('"');
        } else if (ent == "apos") {
            out.push_back('\'');
        } else {
            // 未知实体原样保留
            out.push_back('&');
            continue;
        }
        i = semi;
    }
    return out;
}

// 递归下降扫描器:parseElement 递归处理子节点,栈式检查结束标签闭合。
class Parser {
public:
    explicit Parser(const std::string& text) : src_(text) {}

    bool parse(Node& root) {
        // 跳过 UTF-8 BOM
        if (src_.size() >= 3 && static_cast<unsigned char>(src_[0]) == 0xEF &&
            static_cast<unsigned char>(src_[1]) == 0xBB &&
            static_cast<unsigned char>(src_[2]) == 0xBF) {
            pos_ = 3;
        }
        if (!skipMisc()) return false;
        if (eof()) {
            error_ = "XML 缺少根元素";
            return false;
        }
        if (src_[pos_] != '<') {
            error_ = "XML 根元素之前存在非法内容";
            return false;
        }
        if (!parseElement(root)) return false;
        if (!skipMisc()) return false;
        if (!eof()) {
            error_ = "XML 根元素之后存在多余内容";
            return false;
        }
        return true;
    }

    const std::string& error() const { return error_; }

private:
    const std::string& src_;
    std::size_t pos_ = 0;
    std::string error_;

    bool eof() const { return pos_ >= src_.size(); }

    bool startsWith(const char* lit, std::size_t n) const {
        return pos_ + n <= src_.size() && src_.compare(pos_, n, lit) == 0;
    }

    static bool isSpace(char c) {
        return c == ' ' || c == '\t' || c == '\n' || c == '\r';
    }

    void skipSpace() {
        while (!eof() && isSpace(src_[pos_])) ++pos_;
    }

    bool skipComment() {
        // 当前位置为 "<!--"
        const std::size_t end = src_.find("-->", pos_ + 4);
        if (end == std::string::npos) {
            error_ = "XML 注释未闭合";
            return false;
        }
        pos_ = end + 3;
        return true;
    }

    bool skipPi() {
        // 当前位置为 "<?"
        const std::size_t end = src_.find("?>", pos_ + 2);
        if (end == std::string::npos) {
            error_ = "XML 处理指令未闭合";
            return false;
        }
        pos_ = end + 2;
        return true;
    }

    // 跳过空白、注释与处理指令。
    bool skipMisc() {
        for (;;) {
            skipSpace();
            if (startsWith("<!--", 4)) {
                if (!skipComment()) return false;
                continue;
            }
            if (startsWith("<?", 2)) {
                if (!skipPi()) return false;
                continue;
            }
            return true;
        }
    }

    bool parseName(std::string& out) {
        if (eof()) return false;
        const unsigned char first = static_cast<unsigned char>(src_[pos_]);
        if (!(std::isalpha(first) || first == '_' || first == ':')) return false;
        const std::size_t start = pos_;
        while (!eof()) {
            const unsigned char c = static_cast<unsigned char>(src_[pos_]);
            if (std::isalnum(c) || c == '_' || c == '-' || c == ':' || c == '.') {
                ++pos_;
            } else {
                break;
            }
        }
        out = src_.substr(start, pos_ - start);
        return true;
    }

    bool parseAttributes(Node& node, bool& selfClosed) {
        selfClosed = false;
        for (;;) {
            skipSpace();
            if (eof()) {
                error_ = "标签 <" + node.name + "> 未闭合";
                return false;
            }
            if (startsWith("/>", 2)) {
                pos_ += 2;
                selfClosed = true;
                return true;
            }
            if (src_[pos_] == '>') {
                ++pos_;
                return true;
            }
            std::string attrName;
            if (!parseName(attrName)) {
                error_ = "标签 <" + node.name + "> 的属性名非法";
                return false;
            }
            skipSpace();
            if (eof() || src_[pos_] != '=') {
                error_ = "标签 <" + node.name + "> 的属性 \"" + attrName + "\" 缺少 '='";
                return false;
            }
            ++pos_;
            skipSpace();
            if (eof() || (src_[pos_] != '"' && src_[pos_] != '\'')) {
                error_ = "标签 <" + node.name + "> 的属性 \"" + attrName + "\" 缺少引号";
                return false;
            }
            const char quote = src_[pos_++];
            const std::size_t end = src_.find(quote, pos_);
            if (end == std::string::npos) {
                error_ = "标签 <" + node.name + "> 的属性 \"" + attrName + "\" 引号未闭合";
                return false;
            }
            std::string value = decodeEntities(src_.substr(pos_, end - pos_));
            pos_ = end + 1;
            node.attributes.emplace_back(std::move(attrName), std::move(value));
        }
    }

    bool parseElement(Node& node) {
        // 当前位置为 '<'
        ++pos_;
        if (!parseName(node.name)) {
            error_ = "XML 标签名缺失或非法";
            return false;
        }
        bool selfClosed = false;
        if (!parseAttributes(node, selfClosed)) return false;
        if (selfClosed) return true;

        for (;;) {
            if (eof()) {
                error_ = "标签 <" + node.name + "> 未闭合";
                return false;
            }
            if (src_[pos_] == '<') {
                if (startsWith("<!--", 4)) {
                    if (!skipComment()) return false;
                    continue;
                }
                if (startsWith("<?", 2)) {
                    if (!skipPi()) return false;
                    continue;
                }
                if (startsWith("</", 2)) {
                    pos_ += 2;
                    std::string closeName;
                    if (!parseName(closeName)) {
                        error_ = "XML 结束标签名非法";
                        return false;
                    }
                    skipSpace();
                    if (eof() || src_[pos_] != '>') {
                        error_ = "XML 结束标签 </" + closeName + "> 缺少 '>'";
                        return false;
                    }
                    ++pos_;
                    if (closeName != node.name) {
                        error_ = "XML 标签不匹配: <" + node.name + "> 与 </" + closeName + ">";
                        return false;
                    }
                    return true;
                }
                if (startsWith("<!", 2)) {
                    // 跳过 DOCTYPE 等声明
                    const std::size_t gt = src_.find('>', pos_ + 2);
                    if (gt == std::string::npos) {
                        error_ = "XML 声明未闭合";
                        return false;
                    }
                    pos_ = gt + 1;
                    continue;
                }
                Node child;
                if (!parseElement(child)) return false;
                node.children.push_back(std::move(child));
            } else {
                const std::size_t lt = src_.find('<', pos_);
                const std::size_t end = (lt == std::string::npos) ? src_.size() : lt;
                node.text += decodeEntities(src_.substr(pos_, end - pos_));
                pos_ = end;
            }
        }
    }
};

} // namespace

ParseResult parseXml(const std::string& text) {
    ParseResult result;
    Parser parser(text);
    if (!parser.parse(result.root)) {
        result.ok = false;
        result.root = Node{};
        result.error = parser.error().empty() ? std::string("XML 解析失败") : parser.error();
        return result;
    }
    result.ok = true;
    result.error.clear();
    return result;
}

const std::string* attribute(const Node& node, const std::string& name) {
    for (const auto& kv : node.attributes) {
        if (kv.first == name) return &kv.second;
    }
    return nullptr;
}

} // namespace camx::sim::xml
