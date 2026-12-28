#pragma once

#include "Nc/nc_dialect.h"

namespace camx::nc {

// 海德汉(Heidenhain iTNC / plain-text)解析器。
// 首期支持:
//   - BEGIN/END PGM(程序名/MM|INCH)、TOOL CALL(当前刀号)、块号前缀(如 "0 L ...")
//   - L 直线/快速(FMAX 视为快速)、X/Y/Z/A/B/C 五轴轴词、R0/RL/RR、M91 机床坐标、M128/M129
//   - CC + C 圆弧(DR+/DR-)
//   - PLANE / CYCL DEF / BLK FORM / LBL / CALL LBL 等非运动块识别并跳过(线性扫描)
//   - CR/CT/LP/CP/FK 等高级轮廓语法计入 unsupported
class HeidenhainDialect final : public INcDialect {
public:
    std::string id() const override { return "heidenhain"; }
    std::string displayName() const override { return "海德汉 (Heidenhain)"; }
    std::vector<std::string> fileExtensions() const override;
    int detectScore(const std::string& pathUtf8, const std::string& text) const override;
    Program parse(const std::string& text, const std::string& pathUtf8) const override;
};

} // namespace camx::nc
