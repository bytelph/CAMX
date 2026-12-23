#include "test_runner.h"
#include "Sim/Machine/machine_nc.h"
int main() {
    using namespace camx::sim;
    // 基本块 + 模态 + G43.4/G49 + 行号
    {
        auto p = parseMachineNcText(
            "(comment)\n"
            "G90 G21\n"
            "G0 X10 Y20 Z5\n"
            "G1 Z-1 F100\n"
            "G43.4\n"
            "A90 C45\n"
            "G1 X15 Y25 Z-2 A60 C90\n"
            "G49\n"
            "X100 Y200 Z300\n");
        CHECK(p.ok);
        CHECK(p.blocks.size() == 5);
        if (p.blocks.size() == 5) {
            CHECK(p.blocks[0].kind == MachineMoveKind::Rapid && p.blocks[0].line == 3);
            CHECK(p.blocks[0].hasWord[0] && p.blocks[0].hasWord[1] && p.blocks[0].hasWord[2]);
            CHECK(p.blocks[0].word[0] == 10.0 && p.blocks[0].word[1] == 20.0 && p.blocks[0].word[2] == 5.0);
            CHECK(!p.blocks[0].rtcp && !p.blocks[0].incremental);
            CHECK(p.blocks[1].kind == MachineMoveKind::Linear && p.blocks[1].line == 4);
            CHECK(p.blocks[1].hasWord[2] && !p.blocks[1].hasWord[0] && p.blocks[1].feed == 100.0);
            CHECK(p.blocks[2].rtcp && p.blocks[2].hasWord[3] && p.blocks[2].hasWord[5]);
            CHECK(p.blocks[2].word[3] == 90.0 && p.blocks[2].word[5] == 45.0);
            CHECK(p.blocks[3].rtcp && p.blocks[3].word[0] == 15.0 && p.blocks[3].word[3] == 60.0);
            CHECK(!p.blocks[4].rtcp && p.blocks[4].word[0] == 100.0 && p.blocks[4].word[5] == 0.0);
            CHECK(p.blocks[4].line == 9);
        }
    }
    // G91 增量标志、G20 英寸缩放、G53、G54..G59、G17 圆弧、G18 圆弧不支持
    {
        auto p = parseMachineNcText(
            "G90 G21 G1 X1\n"
            "G91 Z-2\n"
            "G20 G1 X1\n"
            "G21\n"
            "G53 G0 X0 Y0 Z500\n"
            "G54 G1 X10\n"
            "G2 X10 Y0 I-5 J0\n"
            "G18 G2 X10 Z0 I0 K5\n");
        CHECK(p.ok);
        CHECK(p.blocks.size() == 6); // 前 6 行；G18 圆弧计入 unsupported
        if (p.blocks.size() == 6) {
            CHECK(!p.blocks[0].incremental); // 第一块 G90
            CHECK(p.blocks[1].incremental);
            CHECK(p.blocks[2].incremental && p.blocks[2].word[0] == 25.4);
            CHECK(p.blocks[3].machineCoords && p.blocks[3].kind == MachineMoveKind::Rapid);
            CHECK(p.blocks[3].word[2] == 500.0);
            CHECK(p.blocks[4].workOffset == 54 && p.blocks[4].word[0] == 10.0);
        }
        CHECK(p.unsupported == 1);
        auto q = parseMachineNcText("G90 G17 G2 X10 Y0 I-5 J0\nG3 X0 Y10 I-10 J0\n");
        CHECK(q.blocks.size() == 2);
        CHECK(q.blocks[0].kind == MachineMoveKind::Arc && q.blocks[0].hasI && q.blocks[0].hasJ);
        CHECK(q.blocks[0].i == -5.0 && q.blocks[0].j == 0.0);
        CHECK(q.blocks[0].clockwise);
        if (q.blocks.size() == 2) {
            CHECK(q.blocks[1].kind == MachineMoveKind::Arc && !q.blocks[1].clockwise);
        }
    }
    // G17 圆弧省略零 I/J：缺省按 0 视为有效圆弧；两者皆无仍 unsupported
    {
        auto p = parseMachineNcText("G90 G17 G2 X0 Y10 I-10\n");
        CHECK(p.ok);
        CHECK(p.blocks.size() == 1);
        if (!p.blocks.empty()) {
            CHECK(p.blocks[0].kind == MachineMoveKind::Arc);
            CHECK(p.blocks[0].clockwise);
            CHECK(p.blocks[0].hasI && !p.blocks[0].hasJ);
            CHECK_NEAR(p.blocks[0].i, -10.0, 1e-12);
            CHECK_NEAR(p.blocks[0].j, 0.0, 1e-12);
        }
        auto q = parseMachineNcText("G90 G17 G3 X10 Y0 J5\n");
        CHECK(q.blocks.size() == 1);
        if (!q.blocks.empty()) {
            CHECK(q.blocks[0].kind == MachineMoveKind::Arc);
            CHECK(!q.blocks[0].clockwise);
            CHECK(!q.blocks[0].hasI && q.blocks[0].hasJ);
            CHECK_NEAR(q.blocks[0].i, 0.0, 1e-12);
            CHECK_NEAR(q.blocks[0].j, 5.0, 1e-12);
        }
        auto none = parseMachineNcText("G90 G17 G2 X0 Y10\n");
        CHECK(none.blocks.empty());
        CHECK(none.unsupported == 1);
    }
    // 仅旋转词在有模态运动时生成块
    {
        auto p = parseMachineNcText("G1\nA90\n");
        CHECK(p.blocks.size() == 1 && p.blocks[0].hasWord[3] && !p.blocks[0].hasWord[0]);
        CHECK(p.blocks[0].word[3] == 90.0);
    }
    // G20/G21 模态单位
    {
        auto p = parseMachineNcText("G20 G1 X1\nG1 X2\nG21\nG1 X3\n");
        CHECK(p.blocks.size() == 3);
        if (p.blocks.size() == 3) {
            CHECK(p.blocks[0].word[0] == 25.4);
            CHECK(p.blocks[1].word[0] == 50.8);
            CHECK(p.blocks[2].word[0] == 3.0);
        }
    }
    // 文件错误
    {
        CHECK(!parseMachineNcFile("no_such_nc_file.nc").ok);
    }
    return camx::test::reportAndExit();
}
