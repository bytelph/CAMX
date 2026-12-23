#pragma once

// 轻量 JSON DOM / 编解码（Qt-free）。仅服务 CAM 项目文件与测试；
// 不追求完整 JSON 规范之外的能力（不支持注释）。

#include <string>
#include <utility>
#include <vector>

namespace camx::cam {

class Json {
public:
    enum class Type { Null, Bool, Number, String, Array, Object };
    using Array = std::vector<Json>;
    using Object = std::vector<std::pair<std::string, Json>>;

    Type type = Type::Null;
    bool boolValue = false;
    double numberValue = 0.0;
    std::string stringValue;
    Array arrayValue;
    Object objectValue;

    Json() = default;
    static Json makeNull() { return {}; }
    static Json makeBool(bool v);
    static Json makeNumber(double v);
    static Json makeString(std::string v);
    static Json makeArray();
    static Json makeObject();

    bool isNull() const { return type == Type::Null; }
    bool isObject() const { return type == Type::Object; }
    bool isArray() const { return type == Type::Array; }

    bool has(const std::string& key) const;
    const Json& at(const std::string& key) const;
    Json& operator[](const std::string& key);
    const Json& operator[](const std::string& key) const { return at(key); }

    void push_back(Json value);

    // 容错取值：类型不匹配时返回 fallback。
    double number(const std::string& key, double fallback = 0.0) const;
    int integer(const std::string& key, int fallback = 0) const;
    bool boolean(const std::string& key, bool fallback = false) const;
    std::string string(const std::string& key, const std::string& fallback = {}) const;

    std::string dump(int indent = 2) const;
    static bool parse(const std::string& text, Json& out, std::string* error = nullptr);

private:
    static const Json& nullValue();
    void dumpTo(std::string& out, int indent, int depth) const;
};

} // namespace camx::cam
