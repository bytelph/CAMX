#include "test_runner.h"
#include "Sim/Machine/machine_trajectory.h"
#include "Sim/Machine/machine_nc.h"
#include "Sim/Machine/qmch_importer.h"
#include "Sim/Machine/kinematics.h"
#include <cmath>
#include <filesystem>
#include <utility>
int main() {
    using namespace camx::sim;
    // 三轴：样本数确定性 + 端点
    {
        auto nc = parseMachineNcText("G90 G21\nG0 X0 Y0 Z10\nG1 X10 Y0 Z10\nG1 X10 Y10 Z10\n");
        MachineTrajectoryOptions o; o.maxLinearStepMm = 5.0; o.toolLength = 100.0;
        auto tr = buildTrajectoryFromNc(MachineDefinition::presetXyz(), nc, o);
        CHECK(tr.ok);
        CHECK(tr.topology == MachineTopology::Xyz);
        // 初始 (0,0,0) + 每段 10mm/5mm=2 步 → 1+6=7
        CHECK(tr.samples.size() == 7);
        if (tr.samples.size() == 7) {
            CHECK_NEAR(tr.samples[0].axes.z, 0.0, 1e-9);
            CHECK_NEAR(tr.samples[1].axes.z, 5.0, 1e-9);
            CHECK_NEAR(tr.samples[2].axes.z, 10.0, 1e-9);
            CHECK_NEAR(tr.samples[4].axes.x, 10.0, 1e-9);
            CHECK_NEAR(tr.samples[6].axes.x, 10.0, 1e-9);
            CHECK_NEAR(tr.samples[6].axes.y, 10.0, 1e-9);
            CHECK_NEAR(tr.samples[6].axes.z, 10.0, 1e-9);
            CHECK(tr.samples[6].sourceBlock == 3);
            CHECK_NEAR(tr.samples[6].segmentProgress, 1.0, 1e-12);
        }
    }
    // XYZ-C：X/Y/Z 为工件坐标刀尖，C 为转轴指令；先解 C 再解线性轴
    {
        auto nc = parseMachineNcText("G90 G1 X10 Y0 Z0 C90\n");
        MachineTrajectoryOptions o; o.toolLength = 100.0;
        const MachineDefinition def = MachineDefinition::presetXyzC();
        auto tr = buildTrajectoryFromNc(def, nc, o);
        CHECK(tr.ok);
        CHECK_NEAR(tr.samples.back().axes.c, 90.0, 1e-9);
        auto k = evaluateKinematics(def, tr.samples.back().axes, {100.0, {0,0,0}});
        Vec3 tipWp = k.worldToWorkpiece().transformPoint(k.toolTip);
        CHECK_NEAR((tipWp - Vec3{10.0, 0.0, 0.0}).length(), 0.0, 1e-5);
    }
    // XYZ-AC RTCP 五轴联动：首块 G43.4 A/C 不跳刀；刀尖在工件坐标沿直线
    {
        auto nc = parseMachineNcText(
            "G90 G21\n"
            "G43.4 G1 A20 C30\n"
            "G1 X10 Y0 Z0 A20 C30\n"
            "G1 X10 Y10 Z0 A40 C60\n");
        MachineTrajectoryOptions o; o.toolLength = 100.0; o.maxLinearStepMm = 2.0; o.maxAngularStepDeg = 5.0;
        const MachineDefinition def = MachineDefinition::presetXyzAC();
        auto tr = buildTrajectoryFromNc(def, nc, o);
        CHECK(tr.ok);
        CHECK(tr.topology == MachineTopology::XyzAC);
        CHECK(!tr.samples.empty());
        KinematicsOptions ko; ko.toolLength = 100.0;
        auto wpPose = [&](const MachineTrajectorySample& s) {
            auto k = evaluateKinematics(def, s.axes, ko);
            return std::pair<Vec3,Vec3>{k.worldToWorkpiece().transformPoint(k.toolTip),
                                        k.worldToWorkpiece().transformDirection(k.toolAxis).normalized()};
        };
        // 首块（仅旋转词）后仍保持初始工件台面刀尖 (0,0,0)（prest 主轴 z=100, L=100）
        for (const auto& s : tr.samples) {
            if (s.sourceBlock != 1) continue;
            auto [tip, axis] = wpPose(s);
            CHECK_NEAR((tip - Vec3{0,0,0}).length(), 0.0, 1e-5);
        }
        // 第二个块终点 tipWp = (10,0,0), A=20,C=30
        const MachineTrajectorySample* end2 = nullptr;
        for (const auto& s : tr.samples) if (s.sourceBlock == 2 && s.segmentProgress >= 1.0 - 1e-12) end2 = &s;
        CHECK(end2 != nullptr);
        if (end2) {
            CHECK_NEAR(end2->axes.a, 20.0, 1e-9); CHECK_NEAR(end2->axes.c, 30.0, 1e-9);
            auto [tip, axis] = wpPose(*end2);
            CHECK_NEAR((tip - Vec3{10,0,0}).length(), 0.0, 1e-5);
            // 刀轴在工件坐标下 = R_wp^T * (0,0,1)
            auto k = evaluateKinematics(def, end2->axes, ko);
            Vec3 expected = k.worldToWorkpiece().transformDirection({0,0,1});
            CHECK_NEAR((axis - expected).length(), 0.0, 1e-6);
        }
        // 最后一个块终点 tipWp = (10,10,0), A=40,C=60
        {
            const auto& last = tr.samples.back();
            CHECK_NEAR(last.axes.a, 40.0, 1e-9); CHECK_NEAR(last.axes.c, 60.0, 1e-9);
            auto [tip, axis] = wpPose(last);
            CHECK_NEAR((tip - Vec3{10,10,0}).length(), 0.0, 1e-5);
        }
    }
    // 模式切换：轴坐标 → G43.4 → G49 轴坐标；G53 按机床轴坐标
    {
        auto nc = parseMachineNcText(
            "G90 G21\n"
            "G0 X10 Y0 Z0\n"
            "G43.4 G1 A30 C45\n"
            "G49 G1 X20 Y0 Z0 A30 C45\n"
            "G53 G0 X100 Y0 Z50\n"
            "G1 X5 Y0 Z0 A0 C0\n");
        MachineTrajectoryOptions o; o.toolLength = 100.0;
        const MachineDefinition def = MachineDefinition::presetXyzAC();
        auto tr = buildTrajectoryFromNc(def, nc, o);
        CHECK(tr.ok);
        KinematicsOptions ko; ko.toolLength = 100.0;
        // 找到 G43.4 块终点：物理刀尖在工件坐标应为进入 RTCP 时的 (10,0,0)（A/C=0 时工件台面）
        const MachineTrajectorySample* endRtcp = nullptr;
        for (const auto& s : tr.samples)
            if (s.sourceBlock == 2 && s.segmentProgress >= 1.0 - 1e-12) endRtcp = &s;
        CHECK(endRtcp != nullptr);
        if (endRtcp) {
            auto k = evaluateKinematics(def, endRtcp->axes, ko);
            Vec3 tipWp = k.worldToWorkpiece().transformPoint(k.toolTip);
            CHECK_NEAR((tipWp - Vec3{10,0,0}).length(), 0.0, 1e-5);
        }
        // G49 后仍按工件坐标解释：刀尖在工件坐标到达 (20,0,0)，A/C 为指令转轴
        const MachineTrajectorySample* endAxis = nullptr;
        for (const auto& s : tr.samples)
            if (s.sourceBlock == 3 && s.segmentProgress >= 1.0 - 1e-12) endAxis = &s;
        CHECK(endAxis != nullptr);
        if (endAxis) {
            CHECK_NEAR(endAxis->axes.a, 30.0, 1e-9); CHECK_NEAR(endAxis->axes.c, 45.0, 1e-9);
            auto k = evaluateKinematics(def, endAxis->axes, ko);
            Vec3 tipWp = k.worldToWorkpiece().transformPoint(k.toolTip);
            CHECK_NEAR((tipWp - Vec3{20.0, 0.0, 0.0}).length(), 0.0, 1e-5);
        }
        // G53 块到达机床轴坐标 X100,Z50
        const MachineTrajectorySample* endG53 = nullptr;
        for (const auto& s : tr.samples)
            if (s.sourceBlock == 4 && s.segmentProgress >= 1.0 - 1e-12) endG53 = &s;
        CHECK(endG53 != nullptr);
        if (endG53) {
            CHECK_NEAR(endG53->axes.x, 100.0, 1e-9); CHECK_NEAR(endG53->axes.z, 50.0, 1e-9);
        }
    }
    // 圆弧 G17
    {
        auto nc = parseMachineNcText("G90 G21\nG1 X10 Y0 Z0\nG3 X0 Y10 Z0 I-10 J0\n");
        MachineTrajectoryOptions o; o.maxLinearStepMm = 2.0; o.toolLength = 100.0;
        auto tr = buildTrajectoryFromNc(MachineDefinition::presetXyz(), nc, o);
        CHECK(tr.ok);
        const auto& last = tr.samples.back();
        CHECK_NEAR(last.axes.x, 0.0, 1e-9); CHECK_NEAR(last.axes.y, 10.0, 1e-9); CHECK_NEAR(last.axes.z, 0.0, 1e-9);
        bool nearDiag = false;
        for (const auto& s : tr.samples)
            if (std::hypot(s.axes.x - 7.071, s.axes.y - 7.071) < 0.3) nearDiag = true;
        CHECK(nearDiag);
        CHECK(tr.samples.size() > 4);
    }
    // G17 圆弧省略零 J：I 单独给出按 J=0，终点精确；无 I/J 计入 unsupported 并出警告
    {
        auto nc = parseMachineNcText("G90 G21\nG1 X10 Y0 Z0\nG3 X0 Y10 Z0 I-10\n");
        CHECK(nc.ok && nc.blocks.size() == 2);
        if (nc.blocks.size() == 2) {
            CHECK(nc.blocks[1].kind == MachineMoveKind::Arc);
            CHECK(nc.blocks[1].hasI && !nc.blocks[1].hasJ);
            CHECK_NEAR(nc.blocks[1].j, 0.0, 1e-12);
        }
        MachineTrajectoryOptions o; o.maxLinearStepMm = 2.0; o.toolLength = 100.0;
        auto tr = buildTrajectoryFromNc(MachineDefinition::presetXyz(), nc, o);
        CHECK(tr.ok);
        const auto& last = tr.samples.back();
        CHECK_NEAR(last.axes.x, 0.0, 1e-9);
        CHECK_NEAR(last.axes.y, 10.0, 1e-9);
        CHECK_NEAR(last.axes.z, 0.0, 1e-9);

        auto ncNoIJ = parseMachineNcText("G90 G21\nG1 X1 Y0 Z0\nG2 X0 Y1 Z0\n");
        CHECK(ncNoIJ.blocks.size() == 1 && ncNoIJ.unsupported == 1);
        auto trNoIJ = buildTrajectoryFromNc(MachineDefinition::presetXyz(), ncNoIJ, o);
        CHECK(trNoIJ.ok);
        bool sawUnsupported = false;
        for (const auto& w : trNoIJ.warnings)
            sawUnsupported |= w.find("不支持") != std::string::npos;
        CHECK(sawUnsupported);
    }
    // 轴坐标模式限位检查：A ±20 下 G1 A30 仍 ok + 含 A 的警告，且不夹限
    {
        MachineDefinition dl = MachineDefinition::presetXyzAC();
        dl.components[dl.findByRegister(AxisRegister::A)].link.minValue = -20.0;
        dl.components[dl.findByRegister(AxisRegister::A)].link.maxValue = 20.0;
        auto nc = parseMachineNcText("G90 G21\nG1 A30\n");
        MachineTrajectoryOptions o;
        auto tr = buildTrajectoryFromNc(dl, nc, o);
        CHECK(tr.ok);
        CHECK(!tr.warnings.empty());
        bool warnA = false;
        for (const auto& w : tr.warnings) warnA |= w.find("轴 A") != std::string::npos;
        CHECK(warnA);
        CHECK_NEAR(tr.samples.back().axes.a, 30.0, 1e-9);
    }
    // 空程序 / 不支持拓扑
    {
        MachineTrajectoryOptions o;
        auto emptyNc = parseMachineNcText("G90 G21\n");
        auto tr0 = buildTrajectoryFromNc(MachineDefinition::presetXyz(), emptyNc, o);
        CHECK(tr0.ok); CHECK(tr0.samples.size() == 1);
        MachineDefinition bad = MachineDefinition::presetXyz();
        for (auto& c : bad.components) if (c.link.reg == AxisRegister::Z) { c.link.reg = AxisRegister::None; }
        auto nc = parseMachineNcText("G1 X1\n");
        auto tr1 = buildTrajectoryFromNc(bad, nc, o);
        CHECK(!tr1.ok); CHECK(!tr1.error.empty());
    }
    // 位姿流：预设 XYZ-AC 与 XYZ-BC 上按关键点往返验证
    {
        auto poses = makeDemoToolpathPoses(30);
        CHECK(poses.size() == 31u);
        for (auto& p : poses) {
            CHECK_NEAR(p.pose.toolAxis.length(), 1.0, 1e-9);
            CHECK(std::fabs(p.pose.tipPosition.x - 20.0) <= 160.0 + 1e-9);
        }
        for (MachineDefinition def : {MachineDefinition::presetXyzAC(), MachineDefinition::presetXyzBC()}) {
            MachineTrajectoryOptions o; o.toolLength = 50.0; o.maxLinearStepMm = 2.0; o.maxAngularStepDeg = 2.0;
            auto tr = buildTrajectoryFromPoses(def, poses, o);
            CHECK(tr.ok);
            CHECK(!tr.samples.empty());
            if (tr.samples.empty()) continue;
            const auto& first = tr.samples.front();
            CHECK(first.sourceBlock == 1);
            auto k0 = evaluateKinematics(def, first.axes, {50.0, {0,0,0}});
            Vec3 tip0 = k0.worldToWorkpiece().transformPoint(k0.toolTip);
            Vec3 ax0 = k0.worldToWorkpiece().transformDirection(k0.toolAxis).normalized();
            CHECK_NEAR((tip0 - poses[0].pose.tipPosition).length(), 0.0, 1e-5);
            CHECK_NEAR((ax0 - poses[0].pose.toolAxis).length(), 0.0, 1e-6);
            const auto& last = tr.samples.back();
            auto k1 = evaluateKinematics(def, last.axes, {50.0, {0,0,0}});
            Vec3 tip1 = k1.worldToWorkpiece().transformPoint(k1.toolTip);
            Vec3 ax1 = k1.worldToWorkpiece().transformDirection(k1.toolAxis).normalized();
            CHECK_NEAR((tip1 - poses.back().pose.tipPosition).length(), 0.0, 1e-5);
            CHECK_NEAR((ax1 - poses.back().pose.toolAxis).length(), 0.0, 1e-6);
            // 每段终点都对应该段输入位姿
            for (const auto& s : tr.samples) {
                if (s.sourceBlock < 1 || s.sourceBlock > poses.size()) continue;
                if (s.segmentProgress < 1.0 - 1e-12) continue;
                const auto& target = poses[s.sourceBlock - 1].pose;
                auto ks = evaluateKinematics(def, s.axes, {50.0, {0,0,0}});
                Vec3 tp = ks.worldToWorkpiece().transformPoint(ks.toolTip);
                Vec3 axp = ks.worldToWorkpiece().transformDirection(ks.toolAxis).normalized();
                CHECK_NEAR((tp - target.tipPosition).length(), 0.0, 1e-5);
                CHECK_NEAR((axp - target.toolAxis).length(), 0.0, 1e-6);
                CHECK(std::isfinite(s.axes.a) && std::isfinite(s.axes.c));
            }
        }
    }
    // XYZ-C：自带 C hint；无 hint 时保持 previous 并警告一次；倾斜刀轴失败
    {
        std::vector<ToolpathPoseSample> ps(3);
        for (int i = 0; i < 3; ++i) {
            ps[i].pose = makeToolPose({10.0 * i, 0, 0}, {0, 0, 1});
            ps[i].hasAxisHint = true;
            ps[i].axisHint.c = 45.0 + 15.0 * i;
        }
        MachineTrajectoryOptions o;
        auto tr = buildTrajectoryFromPoses(MachineDefinition::presetXyzC(), ps, o);
        CHECK(tr.ok);
        CHECK_NEAR(tr.samples.back().axes.c, 75.0, 1e-9);
        {
            auto k = evaluateKinematics(MachineDefinition::presetXyzC(),
                                        tr.samples.back().axes, {0.0, {0,0,0}});
            Vec3 tipWp = k.worldToWorkpiece().transformPoint(k.toolTip);
            CHECK_NEAR((tipWp - Vec3{20.0, 0.0, 0.0}).length(), 0.0, 1e-5);
        }
        for (auto& p : ps) p.hasAxisHint = false;
        auto trNoHint = buildTrajectoryFromPoses(MachineDefinition::presetXyzC(), ps, o);
        CHECK(trNoHint.ok);
        CHECK_NEAR(trNoHint.samples.back().axes.c, 0.0, 1e-9);
        {
            auto k = evaluateKinematics(MachineDefinition::presetXyzC(),
                                        trNoHint.samples.back().axes, {0.0, {0,0,0}});
            Vec3 tipWp = k.worldToWorkpiece().transformPoint(k.toolTip);
            CHECK_NEAR((tipWp - Vec3{20.0, 0.0, 0.0}).length(), 0.0, 1e-5);
        }
        std::vector<ToolpathPoseSample> bad(2);
        bad[0].pose = makeToolPose({0,0,0}, {0.2, 0, 0.98});
        bad[1] = bad[0];
        auto trBad = buildTrajectoryFromPoses(MachineDefinition::presetXyzC(), bad, o);
        CHECK(!trBad.ok);
        auto trEmpty = buildTrajectoryFromPoses(MachineDefinition::presetXyzAC(), {}, o);
        CHECK(!trEmpty.ok && !trEmpty.error.empty());
    }
    return camx::test::reportAndExit();
}
