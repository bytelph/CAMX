#pragma once

#include "Nc/nc_dialect.h"

namespace camx::nc {

// 标准 G 代码(ISO / Fanuc 风格子集)解析器:
//   G0/G1/G2/G3、G17 下 G81/G80 与 G98/G99、G17/G18/G19、G20/G21、G90/G91、G53、G54..G59、
//   G43.4/G43.5/G49(RTCP)、T/M06/F、括号注释与 ';'/'%' 行注释。
class StandardGcodeDialect final : public INcDialect {
public:
    std::string id() const override { return "standard_gcode"; }
    std::string displayName() const override { return "标准 G 代码"; }
    std::vector<std::string> fileExtensions() const override;
    int detectScore(const std::string& pathUtf8, const std::string& text) const override;
    Program parse(const std::string& text, const std::string& pathUtf8) const override;
};

} // namespace camx::nc
