#include "test_runner.h"
#include "Sim/Machine/kinematics.h"
#include "Sim/Machine/qmch_importer.h"
#include <cmath>
#include <filesystem>
static std::filesystem::path sourcePath(const char* rel) {
    return std::filesystem::path(std::filesystem::u8path(CAMX_SOURCE_DIR)) /
           std::filesystem::u8path(rel);
}
int main() {
    using namespace camx::sim;
    // 旋转组合约定 R = Rz(K)*Ry(J)*Rx(I)
    {
        Vec3 v = rotationFromIJK({90, 0, 0}).transformDirection({0, 1, 0});
        CHECK_NEAR(v.x, 0.0, 1e-9); CHECK_NEAR(v.y, 0.0, 1e-9); CHECK_NEAR(v.z, 1.0, 1e-9);
        Vec3 w = rotationFromIJK({90, 0, 90}).transformDirection({0, 1, 0});
        CHECK_NEAR(w.x, 0.0, 1e-9); CHECK_NEAR(w.y, 0.0, 1e-9); CHECK_NEAR(w.z, 1.0, 1e-9);
    }
    // 预设拓扑分类
    CHECK(classifyTopology(MachineDefinition::presetXyz()) == MachineTopology::Xyz);
    CHECK(classifyTopology(MachineDefinition::presetXyzC()) == MachineTopology::XyzC);
    CHECK(classifyTopology(MachineDefinition::presetXyzAC()) == MachineTopology::XyzAC);
    CHECK(classifyTopology(MachineDefinition::presetXyzBC()) == MachineTopology::XyzBC);
    // 真实机床拓扑
    auto herme = importQmch(sourcePath("library/machine/Mill_5Axis_AC_Hermle42/Mill_5Axis_AC_Hermle42.qmch"));
    auto dmu = importQmch(sourcePath("library/machine/Mill_5Axis_BC_DMU80P/Mill_5Axis_BC_DMU80P.qmch"));
    auto mikron = importQmch(sourcePath("library/machine/Mill_3Axis_MikronHEM800/Mill_3Axis_MikronHEM800.qmch"));
    auto lathe = importQmch(sourcePath("library/machine/Lathe_3Axis_M08SY/Lathe_3Axis_M08SY.qmch"));
    CHECK(herme.ok && dmu.ok && mikron.ok && lathe.ok);
    CHECK(classifyTopology(herme.definition) == MachineTopology::XyzAC);
    CHECK(classifyTopology(dmu.definition) == MachineTopology::XyzBC);
    CHECK(classifyTopology(mikron.definition) == MachineTopology::Xyz);
    CHECK(classifyTopology(lathe.definition) == MachineTopology::Unsupported);
    // Hermle 初始姿态: X=340, Y=370, Z=220, 主轴原点 (340,370,220), 刀轴 +Z
    {
        AxisValues ax = initialAxisValues(herme.definition);
        CHECK_NEAR(ax.x, 340.0, 1e-9); CHECK_NEAR(ax.y, 370.0, 1e-9); CHECK_NEAR(ax.z, 220.0, 1e-9);
        KinematicsOptions o; o.toolLength = 100.0;
        KinematicsState s = evaluateKinematics(herme.definition, ax, o);
        CHECK_NEAR(s.toolAxis.x, 0.0, 1e-9); CHECK_NEAR(s.toolAxis.y, 0.0, 1e-9); CHECK_NEAR(s.toolAxis.z, 1.0, 1e-9);
        CHECK_NEAR(s.toolTip.x, 340.0, 1e-6); CHECK_NEAR(s.toolTip.y, 370.0, 1e-6); CHECK_NEAR(s.toolTip.z, 120.0, 1e-6);
        int ic = herme.definition.findByRegister(AxisRegister::C);
        Vec3 cOrigin{s.componentWorld[ic].m[12], s.componentWorld[ic].m[13], s.componentWorld[ic].m[14]};
        CHECK_NEAR(cOrigin.x, 400.0, 1e-6); CHECK_NEAR(cOrigin.y, 420.0, 1e-6); CHECK_NEAR(cOrigin.z, -150.0, 1e-6);
        KinematicsOptions off = o; off.workpieceOffset = {10, 20, 30};
        KinematicsState so = evaluateKinematics(herme.definition, ax, off);
        Vec3 wp = so.worldToWorkpiece().transformPoint(so.toolTip);
        CHECK_NEAR(wp.x, 340.0 - 400.0 - 10.0, 1e-6);
        CHECK_NEAR(wp.y, 370.0 - 420.0 - 20.0, 1e-6);
        CHECK_NEAR(wp.z, 120.0 + 150.0 - 30.0, 1e-6);
    }
    // DMU 初始: 刀轴仍竖直 +Z（B 的 +45 与 Spindle -45 抵消），刀尖高度约 597.3
    {
        AxisValues ax = initialAxisValues(dmu.definition);
        KinematicsOptions o; o.toolLength = 100.0;
        KinematicsState s = evaluateKinematics(dmu.definition, ax, o);
        CHECK_NEAR(s.toolAxis.z, 1.0, 1e-9);
        CHECK_NEAR(s.toolTip.x, 0.0, 1e-6);
        CHECK_NEAR(s.toolTip.z, 497.3, 0.5); // 主轴原点约 z=597.3，减刀长 100
    }
    // 旋转轴改变部件矩阵（Hermle A=90 时 C 转台位置/朝向变化、刀轴不变）
    {
        AxisValues ax = initialAxisValues(herme.definition);
        int ic = herme.definition.findByRegister(AxisRegister::C);
        KinematicsOptions o;
        Vec3 before{evaluateKinematics(herme.definition, ax, o).componentWorld[ic].m[12],
                    evaluateKinematics(herme.definition, ax, o).componentWorld[ic].m[13],
                    evaluateKinematics(herme.definition, ax, o).componentWorld[ic].m[14]};
        ax.a = 90.0;
        KinematicsState s = evaluateKinematics(herme.definition, ax, o);
        Vec3 after{s.componentWorld[ic].m[12], s.componentWorld[ic].m[13], s.componentWorld[ic].m[14]};
        CHECK((after - before).length() > 1.0);
        CHECK_NEAR(s.toolAxis.z, 1.0, 1e-9);
    }
    return camx::test::reportAndExit();
}
