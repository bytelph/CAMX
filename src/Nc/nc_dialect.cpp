#include "Nc/nc_dialect.h"

#include "Nc/heidenhain_dialect.h"
#include "Nc/standard_gcode_dialect.h"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <sstream>

namespace camx::nc {

std::string fileExtensionLower(const std::string& pathUtf8) {
    const std::size_t slash = pathUtf8.find_last_of("/\\");
    const std::size_t dot = pathUtf8.find_last_of('.');
    if (dot == std::string::npos || (slash != std::string::npos && dot < slash)) return {};
    std::string ext = pathUtf8.substr(dot);
    for (char& c : ext) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return ext;
}

std::string fileStem(const std::string& pathUtf8) {
    std::size_t start = pathUtf8.find_last_of("/\\");
    start = (start == std::string::npos) ? 0 : start + 1;
    std::string name = pathUtf8.substr(start);
    const std::size_t dot = name.find_last_of('.');
    if (dot != std::string::npos && dot > 0) name.resize(dot);
    return name;
}

DialectRegistry& DialectRegistry::instance() {
    static DialectRegistry registry;
    return registry;
}

DialectRegistry::DialectRegistry() {
    registerDialect(std::make_unique<StandardGcodeDialect>());
    registerDialect(std::make_unique<HeidenhainDialect>());
}

void DialectRegistry::registerDialect(std::unique_ptr<INcDialect> dialect) {
    if (!dialect) return;
    const std::string id = dialect->id();
    std::lock_guard<std::mutex> lock(m_mutex);
    for (auto& existing : m_dialects) {
        if (existing && existing->id() == id) {
            existing = std::move(dialect);
            return;
        }
    }
    m_dialects.push_back(std::move(dialect));
}

const INcDialect* DialectRegistry::find(const std::string& id) const {
    std::lock_guard<std::mutex> lock(m_mutex);
    for (const auto& dialect : m_dialects) {
        if (dialect && dialect->id() == id) return dialect.get();
    }
    return nullptr;
}

const INcDialect* DialectRegistry::detect(const std::string& pathUtf8,
                                          const std::string& text) const {
    std::lock_guard<std::mutex> lock(m_mutex);
    const INcDialect* best = nullptr;
    int bestScore = 0;
    for (const auto& dialect : m_dialects) {
        if (!dialect) continue;
        const int score = dialect->detectScore(pathUtf8, text);
        if (score > bestScore) {
            bestScore = score;
            best = dialect.get();
        }
    }
    return best;
}

std::vector<DialectInfo> DialectRegistry::dialects() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    std::vector<DialectInfo> infos;
    infos.reserve(m_dialects.size());
    for (const auto& dialect : m_dialects) {
        if (!dialect) continue;
        infos.push_back(DialectInfo{dialect->id(), dialect->displayName(),
                                    dialect->fileExtensions()});
    }
    return infos;
}

Program DialectRegistry::parseText(const std::string& text, const std::string& pathUtf8,
                                   const std::string& dialectId) const {
    const INcDialect* dialect = nullptr;
    if (dialectId.empty()) {
        dialect = detect(pathUtf8, text);
    } else {
        dialect = find(dialectId);
    }
    if (!dialect) {
        Program p;
        p.ok = false;
        p.dialect = dialectId;
        if (dialectId.empty()) {
            p.error = "无法识别数控系统方言（当前支持标准 G 代码、海德汉，可通过注册表扩展）";
        } else {
            p.error = "未找到 NC 方言解析器: " + dialectId;
        }
        return p;
    }
    Program p = dialect->parse(text, pathUtf8);
    if (p.dialect.empty()) p.dialect = dialect->id();
    if (p.dialectName.empty()) p.dialectName = dialect->displayName();
    if (p.programName.empty()) p.programName = fileStem(pathUtf8);
    return p;
}

Program DialectRegistry::parseFile(const std::string& path, const std::string& dialectId) const {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        Program p;
        p.ok = false;
        p.error = "无法打开 NC 文件: " + path;
        return p;
    }
    std::ostringstream buffer;
    buffer << file.rdbuf();
    Program p = parseText(buffer.str(), path, dialectId);
    if (!p.ok && p.error.empty()) p.error = "无法读取 NC 文件: " + path;
    return p;
}

} // namespace camx::nc
