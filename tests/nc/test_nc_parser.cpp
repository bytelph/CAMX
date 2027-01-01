#include "../sim/test_runner.h"

#include "Nc/nc_dialect.h"

#include <memory>
#include <string>

namespace {

class DummyDialect final : public camx::nc::INcDialect {
public:
    std::string id() const override { return "dummy_dialect"; }
    std::string displayName() const override { return "Dummy 方言"; }
    std::vector<std::string> fileExtensions() const override { return {".dmy"}; }
    int detectScore(const std::string& path, const std::string&) const override {
        return camx::nc::fileExtensionLower(path) == ".dmy" ? 100 : 0;
    }
    camx::nc::Program parse(const std::string&, const std::string&) const override {
        camx::nc::Program p;
        p.ok = true;
        camx::nc::Block b;
        b.kind = camx::nc::MoveKind::Linear;
        b.hasWord[0] = true;
        b.word[0] = 42.0;
        p.blocks.push_back(b);
        return p;
    }
};

} // namespace

int main() {
    using namespace camx::nc;
    DialectRegistry& registry = DialectRegistry::instance();

    {
        auto p = registry.parseText(
            "G90 G17 G0 Z10\nG98 G81 X1 Y2 R6 Z3 F20\nG99 X1.8 Z2.2\nG80\nG0 Z15\n",
            "bore.nc");
        CHECK(p.ok && p.blocks.size() == 10);
        if (p.blocks.size() == 10) {
            CHECK(p.blocks[3].kind == MoveKind::Linear && p.blocks[3].word[2] == 3);
            CHECK(p.blocks[4].kind == MoveKind::Rapid && p.blocks[4].word[2] == 10);
            CHECK(!p.blocks[5].hasWord[2] && p.blocks[5].word[0] == 1.8);
            CHECK(p.blocks[7].word[2] == 2.2 && p.blocks[7].line == 3);
            CHECK(p.blocks[8].word[2] == 6 && p.blocks[9].word[2] == 15);
        }
        CHECK(!registry.parseText("G17 G0 Z10\nG81 X1 Z2\n", "bore.nc").ok);
    }

    // 内置方言注册与自动识别
    {
        const auto infos = registry.dialects();
        bool hasStd = false, hasHeid = false;
        for (const DialectInfo& info : infos) {
            if (info.id == "standard_gcode") hasStd = true;
            if (info.id == "heidenhain") hasHeid = true;
        }
        CHECK(hasStd);
        CHECK(hasHeid);
    }

    // 标准 G 代码:基本块 + 模态 + G43.4/G49 + 行号
    {
        const Program p = registry.parseText(
            "(comment)\n"
            "G90 G21\n"
            "G0 X10 Y20 Z5\n"
            "G1 Z-1 F100\n"
            "G43.4\n"
            "A90 C45\n"
            "G1 X15 Y25 Z-2 A60 C90\n"
            "G49\n"
            "X100 Y200 Z300\n",
            "part.nc");
        CHECK(p.ok);
        CHECK(p.dialect == "standard_gcode");
        CHECK(p.blocks.size() == 5);
        if (p.blocks.size() == 5) {
            CHECK(p.blocks[0].kind == MoveKind::Rapid && p.blocks[0].line == 3);
            CHECK(p.blocks[0].hasWord[0] && p.blocks[0].hasWord[1] && p.blocks[0].hasWord[2]);
            CHECK(p.blocks[0].word[0] == 10.0 && p.blocks[0].word[1] == 20.0 &&
                  p.blocks[0].word[2] == 5.0);
            CHECK(!p.blocks[0].rtcp && !p.blocks[0].incremental);
            CHECK(p.blocks[1].kind == MoveKind::Linear && p.blocks[1].line == 4);
            CHECK(p.blocks[1].hasWord[2] && !p.blocks[1].hasWord[0] && p.blocks[1].feed == 100.0);
            CHECK(p.blocks[2].rtcp && p.blocks[2].hasWord[3] && p.blocks[2].hasWord[5]);
            CHECK(p.blocks[2].word[3] == 90.0 && p.blocks[2].word[5] == 45.0);
            CHECK(p.blocks[3].rtcp && p.blocks[3].word[0] == 15.0 && p.blocks[3].word[3] == 60.0);
            CHECK(!p.blocks[4].rtcp && p.blocks[4].word[0] == 100.0 && p.blocks[4].word[5] == 0.0);
            CHECK(p.blocks[4].line == 9);
        }
    }

    // 标准 G 代码:G91 增量、G20 英寸缩放、G53、G54..G59、G17 圆弧、G18 圆弧不支持
    {
        const Program p = registry.parseText(
            "G90 G21 G1 X1\n"
            "G91 Z-2\n"
            "G20 G1 X1\n"
            "G21\n"
            "G53 G0 X0 Y0 Z500\n"
            "G54 G1 X10\n"
            "G2 X10 Y0 I-5 J0\n"
            "G18 G2 X10 Z0 I0 K5\n",
            "part.nc");
        CHECK(p.ok);
        CHECK(p.blocks.size() == 6);
        if (p.blocks.size() == 6) {
            CHECK(!p.blocks[0].incremental);
            CHECK(p.blocks[1].incremental);
            CHECK(p.blocks[2].incremental && p.blocks[2].word[0] == 25.4);
            CHECK(p.blocks[3].machineCoords && p.blocks[3].kind == MoveKind::Rapid);
            CHECK(p.blocks[3].word[2] == 500.0);
            CHECK(p.blocks[4].workOffset == 54 && p.blocks[4].word[0] == 10.0);
        }
        CHECK(p.unsupported == 1);
    }

    // 海德汉:自动识别、L/FMAX/M91、工具调用、CC+C 圆弧
    {
        const Program p = registry.parseText(
            "BEGIN PGM DEMO MM\n"
            "CYCL DEF 7.0 NULLPUNKT\n"
            "PLANE SPATIAL SPA-73.467 SPB+0 SPC37.512 TURN F5000 SEQ- TABLE ROT\n"
            "TOOL CALL 3 Z S2200\n"
            "L A-73.467 C37.512 FMAX\n"
            "L X+0 R0 FMAX\n"
            "0 L X-110.649799 Y251.580099 Z54.594600 A-73.4671516933 C37.5125466765 F8000\n"
            "1 L X-81.400499 Y213.478900 Z40.336500 A-73.4671516933 C37.5125466765\n"
            "; comment line\n"
            "M128\n"
            "L Z600 R0 FMAX M91\n"
            "CC X+10 Y+20\n"
            "C X+15 Y+20 DR+ F500\n"
            "END PGM DEMO MM\n",
            "C2_Rough_1.h");
        CHECK(p.ok);
        CHECK(p.dialect == "heidenhain");
        CHECK(p.programName == "DEMO");
        CHECK(p.unit == "MM");
        CHECK(p.blocks.size() == 6);
        if (p.blocks.size() == 6) {
            const Block& b0 = p.blocks[0];
            CHECK(b0.kind == MoveKind::Rapid);
            CHECK(b0.hasWord[3] && b0.hasWord[5]);
            CHECK_NEAR(b0.word[3], -73.467, 1e-6);
            CHECK_NEAR(b0.word[5], 37.512, 1e-6);
            CHECK(b0.tool == 3);

            const Block& b1 = p.blocks[1];
            CHECK(b1.kind == MoveKind::Rapid && b1.hasWord[0] && b1.word[0] == 0.0);
            CHECK(!b1.machineCoords);

            const Block& b2 = p.blocks[2];
            CHECK(b2.kind == MoveKind::Linear && b2.line == 7);
            CHECK(b2.hasWord[0] && b2.hasWord[1] && b2.hasWord[2] && b2.hasWord[3] &&
                  b2.hasWord[5]);
            CHECK_NEAR(b2.word[0], -110.649799, 1e-6);
            CHECK_NEAR(b2.word[1], 251.580099, 1e-6);
            CHECK_NEAR(b2.word[2], 54.594600, 1e-6);
            CHECK(b2.feed == 8000.0);
            CHECK(b2.tool == 3);

            const Block& b3 = p.blocks[3];
            CHECK(b3.kind == MoveKind::Linear);
            CHECK(b3.feed == 8000.0); // 模态进给

            const Block& b4 = p.blocks[4];
            CHECK(b4.kind == MoveKind::Rapid && b4.machineCoords);
            CHECK(b4.hasWord[2] && b4.word[2] == 600.0);

            // blocks[5] 是 CC 之后的 C 圆弧(见下方专门用例)
            const Block& b5 = p.blocks[5];
            CHECK(b5.kind == MoveKind::Arc && b5.clockwise);
        }
    }

    // 海德汉圆弧解析(单独验证,避免上面块数假设影响)
    {
        const Program p = registry.parseText(
            "BEGIN PGM ARC MM\n"
            "L X+0 Y+0 FMAX\n"
            "CC X+10 Y+20\n"
            "C X+15 Y+20 DR+ F500\n"
            "C X+5 Y+20 DR- F500\n"
            "END PGM ARC MM\n",
            "arc.h");
        CHECK(p.ok);
        CHECK(p.dialect == "heidenhain");
        CHECK(p.blocks.size() == 3);
        if (p.blocks.size() == 3) {
            CHECK(p.blocks[0].kind == MoveKind::Rapid);
            const Block& a1 = p.blocks[1];
            CHECK(a1.kind == MoveKind::Arc && a1.clockwise);
            CHECK(a1.hasI && a1.hasJ);
            CHECK_NEAR(a1.i, 10.0, 1e-9);
            CHECK_NEAR(a1.j, 20.0, 1e-9);
            CHECK(a1.hasWord[0] && a1.word[0] == 15.0 && a1.word[1] == 20.0);
            const Block& a2 = p.blocks[2];
            CHECK(a2.kind == MoveKind::Arc && !a2.clockwise);
            CHECK_NEAR(a2.i, -5.0, 1e-9); // 起点 (15,20) 到圆心 (10,20)
            CHECK_NEAR(a2.j, 0.0, 1e-9);
        }
    }

    // 海德汉子程序 CALL LBL 与 CYCL DEF 7 基准偏移:
    // 安全点子程序先执行;基准偏移叠加到后续工件坐标,复位后失效。
    {
        const Program p = registry.parseText(
            "BEGIN PGM SUB MM\n"
            "CALL LBL 99\n"
            "L A-73.467 C37.512 FMAX\n"
            "CYCL DEF 7.0 DATUM SHIFT\n"
            "CYCL DEF 7.1 X-110.65\n"
            "CYCL DEF 7.2 Y251.58\n"
            "CYCL DEF 7.3 Z54.59\n"
            "L X+0 R0 FMAX\n"
            "L Y+0 R0 FMAX\n"
            "L Z+0 R0 FMAX\n"
            "CALL LBL 1\n"
            "M128\n"
            "0 L X-110.65 Y251.58 Z54.59 A-73.467 C37.512 F8000\n"
            "END PGM SUB MM\n"
            "LBL99\n"
            "L Z600 R0 FMAX M91\n"
            "L X350 Y-350 R0 FMAX M91\n"
            "LBL0\n"
            "LBL 1\n"
            "CYCL DEF 7.0 NULLPUNKT\n"
            "CYCL DEF 7.1 X0\n"
            "CYCL DEF 7.2 Y0\n"
            "CYCL DEF 7.3 Z0\n"
            "LBL0\n",
            "sub.h");
        CHECK(p.ok);
        CHECK(p.dialect == "heidenhain");
        CHECK(p.blocks.size() == 7);
        if (p.blocks.size() == 7) {
            CHECK(p.blocks[0].machineCoords && p.blocks[0].kind == MoveKind::Rapid);
            CHECK(p.blocks[0].hasWord[2] && p.blocks[0].word[2] == 600.0);
            CHECK(p.blocks[1].machineCoords);
            CHECK(p.blocks[1].hasWord[0] && p.blocks[1].word[0] == 350.0);
            CHECK(p.blocks[1].hasWord[1] && p.blocks[1].word[1] == -350.0);
            CHECK(!p.blocks[2].machineCoords);
            CHECK(p.blocks[2].hasWord[3] && p.blocks[2].word[3] == -73.467);
            CHECK(p.blocks[2].hasWord[5] && p.blocks[2].word[5] == 37.512);
            // 基准偏移后的 X/Y/Z 分别移动到新基准点 (-110.65, 251.58, 54.59)
            CHECK(p.blocks[3].hasWord[0] && p.blocks[3].word[0] == -110.65);
            CHECK(p.blocks[4].hasWord[1] && p.blocks[4].word[1] == 251.58);
            CHECK(p.blocks[5].hasWord[2] && p.blocks[5].word[2] == 54.59);
            // CALL LBL 1 复位基准,编号块保持原坐标
            CHECK(p.blocks[6].word[0] == -110.65 && p.blocks[6].word[1] == 251.58 &&
                  p.blocks[6].word[2] == 54.59);
            CHECK(p.blocks[6].word[3] == -73.467 && p.blocks[6].word[5] == 37.512);
            CHECK(p.blocks[6].feed == 8000.0);
        }
    }

    // 扩展性:注册自定义方言后可自动识别与解析
    {
        registry.registerDialect(std::make_unique<DummyDialect>());
        CHECK(registry.find("dummy_dialect") != nullptr);
        const Program p = registry.parseText("whatever", "job.dmy");
        CHECK(p.ok);
        CHECK(p.dialect == "dummy_dialect");
        CHECK(p.dialectName == "Dummy 方言");
        CHECK(p.blocks.size() == 1 && p.blocks[0].word[0] == 42.0);
        const Program forced = registry.parseText("whatever", "job.dmy", "dummy_dialect");
        CHECK(forced.ok && forced.dialect == "dummy_dialect");
        const Program missing = registry.parseText("whatever", "job.dmy", "no_such_dialect");
        CHECK(!missing.ok && !missing.error.empty());
    }

#ifdef CAMX_NC_DOC_PATH
    // 参考文件 docs/C2_Rough_1.h:完整解析(海德汉 iTNC 五轴程序)
    {
        const Program p = registry.parseFile(CAMX_NC_DOC_PATH);
        CHECK(p.ok);
        CHECK(p.dialect == "heidenhain");
        CHECK(p.programName == "NAME");
        CHECK(p.unit == "MM");
        CHECK(p.blocks.size() > 30000);
        if (!p.blocks.empty()) {
            // 开头 CALL LBL 99 先执行安全点子程序:Z600 / X350 Y-350 (M91 机床坐标)。
            const Block& first = p.blocks.front();
            CHECK(first.kind == MoveKind::Rapid && first.machineCoords);
            CHECK(first.line == 30177);
            CHECK(first.hasWord[2] && first.word[2] == 600.0);
            if (p.blocks.size() > 1) {
                const Block& second = p.blocks[1];
                CHECK(second.machineCoords && second.line == 30178);
                CHECK(second.hasWord[0] && second.word[0] == 350.0);
                CHECK(second.hasWord[1] && second.word[1] == -350.0);
            }
        }
        bool foundAC = false, foundDatumX = false, foundDatumZ = false;
        bool foundCutBlock = false;
        for (const Block& b : p.blocks) {
            if (b.line == 32) {
                foundAC = true;
                CHECK(!b.machineCoords);
                CHECK_NEAR(b.word[3], -73.467, 1e-3);
                CHECK_NEAR(b.word[5], 37.512, 1e-3);
            }
            if (b.line == 38) {
                foundDatumX = true;
                CHECK_NEAR(b.word[0], -110.649799, 1e-6);
            }
            if (b.line == 40) {
                foundDatumZ = true;
                CHECK_NEAR(b.word[2], 54.594600, 1e-6);
            }
            if (b.line == 43 && b.kind == MoveKind::Linear) {
                foundCutBlock = true;
                CHECK_NEAR(b.word[0], -110.649799, 1e-6);
                CHECK_NEAR(b.word[1], 251.580099, 1e-6);
                CHECK_NEAR(b.word[2], 54.594600, 1e-6);
                CHECK_NEAR(b.word[3], -73.4671516933, 1e-6);
                CHECK_NEAR(b.word[5], 37.5125466765, 1e-6);
                CHECK(b.feed == 8000.0);
            }
        }
        CHECK(foundAC);
        CHECK(foundDatumX);
        CHECK(foundDatumZ);
        CHECK(foundCutBlock);
    }
#endif

    return camx::test::reportAndExit();
}
