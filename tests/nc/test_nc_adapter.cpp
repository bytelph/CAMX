#include "../sim/test_runner.h"

#include "Nc/nc_dialect.h"
#include "Sim/Machine/machine_nc.h"
#include "Sim/Machine/machine_trajectory.h"
#include "Sim/NC/nc_program.h"

int main() {
    using namespace camx::nc;
    const Program nc = DialectRegistry::instance().parseText(
        "BEGIN PGM DEMO MM\n"
        "TOOL CALL 2 Z S2200\n"
        "0 L X10 Y20 Z30 A-73.4 C37.5 F800\n"
        "L Z600 R0 FMAX M91\n"
        "END PGM DEMO MM\n",
        "demo.h");
    CHECK(nc.ok);
    CHECK(nc.dialect == "heidenhain");
    const camx::sim::MachineNcProgram machine = camx::sim::machineNcFromNc(nc);
    CHECK(machine.ok);
    CHECK(machine.blocks.size() == 2);
    if (machine.blocks.size() == 2) {
        const auto& b0 = machine.blocks[0];
        CHECK(b0.kind == camx::sim::MachineMoveKind::Linear);
        CHECK(b0.hasWord[0] && b0.hasWord[1] && b0.hasWord[2] && b0.hasWord[3] &&
              b0.hasWord[5]);
        CHECK(b0.word[0] == 10.0 && b0.word[3] == -73.4);
        CHECK(b0.tool == 2);
        CHECK(b0.feed == 800.0);
        const auto& b1 = machine.blocks[1];
        CHECK(b1.kind == camx::sim::MachineMoveKind::Rapid);
        CHECK(b1.machineCoords && b1.word[2] == 600.0);
    }

    // 海德汉转台轴符号约定:转台侧 A/C 取反(左手定则),摆头侧 B 保持(右手定则)。
    {
        const camx::sim::MachineDefinition ac = camx::sim::MachineDefinition::presetXyzAC();
        const camx::sim::MachineNcProgram mAc = camx::sim::machineNcFromNc(nc, ac);
        CHECK(mAc.ok && mAc.blocks.size() == 2);
        if (mAc.blocks.size() == 2) {
            CHECK_NEAR(mAc.blocks[0].word[3], 73.4, 1e-9);   // A 转台取反
            CHECK_NEAR(mAc.blocks[0].word[5], -37.5, 1e-9); // C 转台取反
        }

        const Program bcNc = DialectRegistry::instance().parseText(
            "BEGIN PGM BC MM\n"
            "L X0 Y0 Z0 B10 C20 F100\n"
            "END PGM BC MM\n",
            "bc.h");
        const camx::sim::MachineDefinition bc = camx::sim::MachineDefinition::presetXyzBC();
        const camx::sim::MachineNcProgram mBc = camx::sim::machineNcFromNc(bcNc, bc);
        CHECK(mBc.ok && mBc.blocks.size() == 1);
        if (mBc.blocks.size() == 1) {
            CHECK_NEAR(mBc.blocks[0].word[4], 10.0, 1e-9);  // B 摆头不变
            CHECK_NEAR(mBc.blocks[0].word[5], -20.0, 1e-9); // C 转台取反
        }

        // 标准 G 代码仍按右手定则直通,不取反。
        const Program gNc = DialectRegistry::instance().parseText(
            "G90 G1 X0 Y0 Z0 A10 C20 F100\n", "part.nc");
        const camx::sim::MachineNcProgram mG = camx::sim::machineNcFromNc(gNc, ac);
        CHECK(mG.ok && mG.blocks.size() == 1);
        if (mG.blocks.size() == 1) {
            CHECK_NEAR(mG.blocks[0].word[3], 10.0, 1e-9);
            CHECK_NEAR(mG.blocks[0].word[5], 20.0, 1e-9);
        }
    }
    // 三轴材料去除(NC 文件仿真):多方言 IR → NcProgram moves。
    {
        // 标准 G 代码:与既有 parseNcText 语义一致(首块初始化起点)。
        const Program g = DialectRegistry::instance().parseText(
            "G21 G90 G17\nG0 X0 Y0 Z10\nG1 X10 F100\n", "part.nc");
        const camx::sim::NcProgram gp = camx::sim::ncProgramFromNc(g);
        CHECK(gp.ok && !gp.hasRotaryMotion);
        CHECK(gp.moves.size() == 1);
        if (gp.moves.size() == 1) {
            CHECK(gp.moves[0].kind == camx::sim::NcMoveKind::Linear);
            CHECK_NEAR(gp.moves[0].start.x, 0.0, 1e-9);
            CHECK_NEAR(gp.moves[0].end.x, 10.0, 1e-9);
            CHECK_NEAR(gp.moves[0].start.z, 10.0, 1e-9);
        }

        // 海德汉三轴:线性 L 块可转换为三轴运动段。
        const Program h = DialectRegistry::instance().parseText(
            "BEGIN PGM T MM\n"
            "L X0 Y0 Z10 FMAX\n"
            "L X10 Y0 Z10 F500\n"
            "L Z5\n"
            "END PGM T MM\n",
            "t.h");
        const camx::sim::NcProgram hp = camx::sim::ncProgramFromNc(h);
        CHECK(hp.ok && !hp.hasRotaryMotion);
        CHECK(hp.moves.size() == 2);
        if (hp.moves.size() == 2) {
            CHECK(hp.moves[0].kind == camx::sim::NcMoveKind::Linear);
            CHECK_NEAR(hp.moves[0].end.x, 10.0, 1e-9);
            CHECK_NEAR(hp.moves[1].end.z, 5.0, 1e-9);
        }

        // 海德汉五轴(含 A/C):标记旋转运动,三轴路径拒绝。
        const Program hr = DialectRegistry::instance().parseText(
            "BEGIN PGM T MM\n"
            "L A-73.467 C37.512 FMAX\n"
            "L X0 Y0 Z0 FMAX\n"
            "END PGM T MM\n",
            "t.h");
        const camx::sim::NcProgram hrp = camx::sim::ncProgramFromNc(hr);
        CHECK(hrp.ok && hrp.hasRotaryMotion);
    }

#ifdef CAMX_NC_DOC_PATH
    // 参考海德汉程序 → 机床轨迹(XYZ-AC 预设)可走通仿真轨迹构建。
    {
        const Program doc = DialectRegistry::instance().parseFile(CAMX_NC_DOC_PATH);
        CHECK(doc.ok);
        const camx::sim::MachineDefinition def = camx::sim::MachineDefinition::presetXyzAC();
        const camx::sim::MachineNcProgram machineDoc =
            camx::sim::machineNcFromNc(doc, def);
        camx::sim::MachineTrajectoryOptions opts;
        opts.toolLength = 100.0;
        opts.checkLimits = false;
        const camx::sim::MachineTrajectory tr =
            camx::sim::buildTrajectoryFromNc(def, machineDoc, opts);
        if (!tr.ok) std::printf("trajectory error: %s\n", tr.error.c_str());
        CHECK(tr.ok);
        CHECK(tr.samples.size() > 30000);

        // 轨迹先走安全点子程序(块1: Z600, 块2: X350 Y-350),第3块 L A0 C0,
        // 第4块 L A-73.467 C37.512 经转台取反后 A≈+73.467、C≈-37.512。
        CHECK(machineDoc.blocks.size() > 4);
        if (machineDoc.blocks.size() > 4) {
            CHECK(machineDoc.blocks[0].machineCoords);
            CHECK_NEAR(machineDoc.blocks[0].word[2], 600.0, 1e-9);
            CHECK(machineDoc.blocks[1].machineCoords);
            CHECK_NEAR(machineDoc.blocks[1].word[0], 350.0, 1e-9);
            CHECK_NEAR(machineDoc.blocks[1].word[1], -350.0, 1e-9);
            CHECK_NEAR(machineDoc.blocks[3].word[3], 73.467, 1e-3);
        }
        const camx::sim::MachineTrajectorySample* firstMove = nullptr;
        for (const auto& s : tr.samples) {
            if (s.sourceBlock == 4 && s.segmentProgress >= 1.0 - 1e-12) {
                firstMove = &s;
                break;
            }
        }
        CHECK(firstMove != nullptr);
        if (firstMove) {
            CHECK_NEAR(firstMove->axes.a, 73.467, 1e-3);
            CHECK_NEAR(firstMove->axes.c, -37.512, 1e-3);
        }
    }
#endif
    return camx::test::reportAndExit();
}
