#pragma once

// NC 方言解析器接口与注册表。
//
// 扩展方式:
//   1. 实现 INcDialect(提供 id/显示名/扩展名/自动识别打分/解析);
//   2. 在启动时调用 DialectRegistry::instance().registerDialect(std::make_unique<MyDialect>());
//   3. 之后 parseFile / parseText 在未指定 dialectId 时会自动参与识别。
// 内置方言: standard_gcode(标准 G 代码)、heidenhain(海德汉)。

#include "Nc/nc_types.h"

#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace camx::nc {

struct DialectInfo {
    std::string id;
    std::string displayName;
    std::vector<std::string> extensions;
};

class INcDialect {
public:
    virtual ~INcDialect() = default;

    // 唯一 id(小写蛇形,如 "heidenhain")
    virtual std::string id() const = 0;
    // UI 显示名
    virtual std::string displayName() const = 0;
    // 小写扩展名(带点),如 {".h", ".i"}
    virtual std::vector<std::string> fileExtensions() const = 0;
    // 自动识别打分:0 = 不匹配;分数越高越优先。同时参考扩展名与文件内容。
    virtual int detectScore(const std::string& pathUtf8, const std::string& text) const = 0;
    // 解析文本;失败时返回 ok=false 且 error 非空。
    virtual Program parse(const std::string& text, const std::string& pathUtf8) const = 0;
};

class DialectRegistry {
public:
    static DialectRegistry& instance();

    // 注册方言;同 id 会替换旧解析器(便于扩展/覆盖)。
    void registerDialect(std::unique_ptr<INcDialect> dialect);

    const INcDialect* find(const std::string& id) const;
    // 按扩展名 + 内容打分选最高分方言;无匹配返回 nullptr。
    const INcDialect* detect(const std::string& pathUtf8, const std::string& text) const;

    std::vector<DialectInfo> dialects() const;

    // dialectId 为空时自动识别。
    Program parseText(const std::string& text, const std::string& pathUtf8 = {},
                      const std::string& dialectId = {}) const;
    // 读取文件并解析;无法打开时 ok=false 且 error 非空。
    Program parseFile(const std::string& path, const std::string& dialectId = {}) const;

private:
    DialectRegistry();

    mutable std::mutex m_mutex;
    std::vector<std::unique_ptr<INcDialect>> m_dialects;
};

// 小写扩展名(带点,如 ".h");无扩展名返回空串。
std::string fileExtensionLower(const std::string& pathUtf8);
// 不含目录与扩展名的文件名。
std::string fileStem(const std::string& pathUtf8);

} // namespace camx::nc
