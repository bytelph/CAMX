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
        MachineTrajectoryOptions o; o.maxLinearStepMm = 5.0;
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
    // XYZ-C：轴坐标模式直接映射 C；倾斜不支持由 IK 路径覆盖
    {
        auto nc = parseMachineNcText("G90 G1 X10 Y0 Z0 C90\n");
        MachineTrajectoryOptions o;
        auto tr = buildTrajectoryFromNc(MachineDefinition::presetXyzC(), nc, o);
        CHECK(tr.ok);
        CHECK_NEAR(tr.samples.back().axes.x, 10.0, 1e-9);
        CHECK_NEAR(tr.samples.back().axes.c, 90.0, 1e-9);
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
        // G49 后轴坐标块直接到达 X20,Y0,Z0,A30,C45
        const MachineTrajectorySample* endAxis = nullptr;
        for (const auto& s : tr.samples)
            if (s.sourceBlock == 3 && s.segmentProgress >= 1.0 - 1e-12) endAxis = &s;
        CHECK(endAxis != nullptr);
        if (endAxis) {
            CHECK_NEAR(endAxis->axes.x, 20.0, 1e-9); CHECK_NEAR(endAxis->axes.a, 30.0, 1e-9);
            CHECK_NEAR(endAxis->axes.c, 45.0, 1e-9);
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
        MachineTrajectoryOptions o; o.maxLinearStepMm = 2.0;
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
    return camx::test::reportAndExit();
}
