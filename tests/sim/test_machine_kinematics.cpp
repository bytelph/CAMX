#include "test_runner.h"
#include "Sim/Machine/kinematics.h"
#include "Sim/Machine/machine_ik.h"
#include "Sim/Machine/qmch_importer.h"
#include <cmath>
#include <filesystem>
#include <string>
static std::filesystem::path sourcePath(const char* rel) {
    return std::filesystem::path(std::filesystem::u8path(CAMX_SOURCE_DIR)) /
           std::filesystem::u8path(rel);
}
// 真实机床库文件缺失时打印跳过信息并返回 false(不视为失败)。
static bool libraryFilePresent(const std::filesystem::path& p, const char* label) {
    std::error_code ec;
    if (std::filesystem::exists(p, ec)) return true;
    std::printf("SKIP: library/machine missing %s\n", label);
    return false;
}
static camx::sim::Vec3 toWpTip(const camx::sim::MachineDefinition& def, const camx::sim::AxisValues& ax,
                               const camx::sim::KinematicsOptions& o, const camx::sim::Vec3& worldTip) {
    return camx::sim::evaluateKinematics(def, ax, o).worldToWorkpiece().transformPoint(worldTip);
}
static camx::sim::Vec3 toWpAxis(const camx::sim::MachineDefinition& def, const camx::sim::AxisValues& ax,
                                const camx::sim::KinematicsOptions& o, const camx::sim::Vec3& worldAxis) {
    return camx::sim::evaluateKinematics(def, ax, o).worldToWorkpiece().transformDirection(worldAxis);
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
    const auto hermePath =
        sourcePath("library/machine/Mill_5Axis_AC_Hermle42/Mill_5Axis_AC_Hermle42.qmch");
    const auto dmuPath =
        sourcePath("library/machine/Mill_5Axis_BC_DMU80P/Mill_5Axis_BC_DMU80P.qmch");
    const auto mikronPath =
        sourcePath("library/machine/Mill_3Axis_MikronHEM800/Mill_3Axis_MikronHEM800.qmch");
    const auto lathePath =
        sourcePath("library/machine/Lathe_3Axis_M08SY/Lathe_3Axis_M08SY.qmch");
    const bool hasHermle =
        libraryFilePresent(hermePath, "Mill_5Axis_AC_Hermle42/Mill_5Axis_AC_Hermle42.qmch");
    const bool hasDmu =
        libraryFilePresent(dmuPath, "Mill_5Axis_BC_DMU80P/Mill_5Axis_BC_DMU80P.qmch");
    const bool hasMikron =
        libraryFilePresent(mikronPath, "Mill_3Axis_MikronHEM800/Mill_3Axis_MikronHEM800.qmch");
    const bool hasLathe =
        libraryFilePresent(lathePath, "Lathe_3Axis_M08SY/Lathe_3Axis_M08SY.qmch");
    QmchImportResult herme, dmu, mikron, lathe;
    if (hasHermle) herme = importQmch(hermePath);
    if (hasDmu) dmu = importQmch(dmuPath);
    if (hasMikron) mikron = importQmch(mikronPath);
    if (hasLathe) lathe = importQmch(lathePath);
    if (hasHermle) {
        CHECK(herme.ok);
        CHECK(classifyTopology(herme.definition) == MachineTopology::XyzAC);
    }
    if (hasDmu) {
        CHECK(dmu.ok);
        CHECK(classifyTopology(dmu.definition) == MachineTopology::XyzBC);
    }
    if (hasMikron) {
        CHECK(mikron.ok);
        CHECK(classifyTopology(mikron.definition) == MachineTopology::Xyz);
    }
    if (hasLathe) {
        CHECK(lathe.ok);
        CHECK(classifyTopology(lathe.definition) == MachineTopology::Unsupported);
    }
    // Hermle 初始姿态: X=340, Y=370, Z=220, 主轴原点 (340,370,220), 刀轴 +Z
    if (hasHermle) {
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
    if (hasDmu) {
        AxisValues ax = initialAxisValues(dmu.definition);
        KinematicsOptions o; o.toolLength = 100.0;
        KinematicsState s = evaluateKinematics(dmu.definition, ax, o);
        CHECK_NEAR(s.toolAxis.z, 1.0, 1e-9);
        CHECK_NEAR(s.toolTip.x, 0.0, 1e-6);
        CHECK_NEAR(s.toolTip.z, 497.3, 0.5); // 主轴原点约 z=597.3，减刀长 100
    }
    // 旋转轴改变部件矩阵（Hermle A=90 时 C 转台位置/朝向变化、刀轴不变）
    if (hasHermle) {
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
    // 各拓扑位姿往返：FK → 工件坐标位姿 → IK → FK 一致
    {
        const MachineDefinition defs[4] = {MachineDefinition::presetXyz(), MachineDefinition::presetXyzC(),
                                           MachineDefinition::presetXyzAC(), MachineDefinition::presetXyzBC()};
        const AxisValues cases[3][4] = {
            { {10,20,30,0,0,0}, {5,15,25,0,0,35}, {10,20,30,15,0,40}, {10,20,30,0,20,40} },
            { {0,0,0,0,0,0},    {0,0,0,0,0,-90},   {0,0,0,30,0,10},   {0,0,0,0,30,0} },
            { {-50,40,10,0,0,0},{20,-30,-10,0,0,170},{15,-25,35,10,0,-60},{15,-25,35,0,15,-60}}
        };
        for (int di = 0; di < 4; ++di) {
            KinematicsOptions o; o.toolLength = 50.0; o.workpieceOffset = {5, -2, 10};
            for (int ci = 0; ci < 3; ++ci) {
                const AxisValues& ax = cases[ci][di];
                KinematicsState s = evaluateKinematics(defs[di], ax, o);
                WorkpiecePose p;
                p.tip = toWpTip(defs[di], ax, o, s.toolTip);
                p.toolAxis = toWpAxis(defs[di], ax, o, s.toolAxis).normalized();
                p.hasHint = true; p.rotationHint = ax;
                SolveOptions so; so.toolLength = o.toolLength; so.workpieceOffset = o.workpieceOffset;
                so.previous = ax;
                SolveResult r = solveWorkpiecePose(defs[di], p, so);
                CHECK(r.ok);
                if (!r.ok) continue;
                KinematicsState s2 = evaluateKinematics(defs[di], r.axes, o);
                Vec3 tip2 = toWpTip(defs[di], r.axes, o, s2.toolTip);
                Vec3 axis2 = toWpAxis(defs[di], r.axes, o, s2.toolAxis).normalized();
                CHECK_NEAR((tip2 - p.tip).length(), 0.0, 1e-5);
                CHECK_NEAR((axis2 - p.toolAxis).length(), 0.0, 1e-7);
            }
        }
    }
    // RTCP：Hermle(XYZ-AC) 与 DMU(XYZ-BC)
    {
        SolveOptions o; o.toolLength = 100.0;
        KinematicsOptions ko; ko.toolLength = 100.0;
        if (hasHermle) {
            AxisValues rot; rot.a = 20; rot.c = 30;
            Vec3 target{10, 20, 30};
            auto r = solveRtcpBlock(herme.definition, rot, target, o);
            CHECK(r.ok); CHECK_NEAR(r.axes.a, 20.0, 1e-9); CHECK_NEAR(r.axes.c, 30.0, 1e-9);
            KinematicsState s = evaluateKinematics(herme.definition, r.axes, ko);
            Vec3 tipWp = s.worldToWorkpiece().transformPoint(s.toolTip);
            CHECK_NEAR((tipWp - target).length(), 0.0, 1e-5);
        }
        if (hasDmu) {
            AxisValues rot2; rot2.b = 15; rot2.c = 20;
            auto r2 = solveRtcpBlock(dmu.definition, rot2, {5, -5, 20}, o);
            CHECK(r2.ok);
            KinematicsState s2 = evaluateKinematics(dmu.definition, r2.axes, ko);
            Vec3 tip2 = s2.worldToWorkpiece().transformPoint(s2.toolTip);
            CHECK_NEAR((tip2 - Vec3{5, -5, 20}).length(), 0.0, 1e-5);
        }
        // 不支持 RTCP 的拓扑
        CHECK(!solveRtcpBlock(MachineDefinition::presetXyz(), {}, {0,0,0}, o).ok);
        CHECK(!solveRtcpBlock(MachineDefinition::presetXyzC(), {}, {0,0,0}, o).ok);
    }
    // 分支选择使用环绕角差：previous 接近 ±180° 时选最短旋转而非未环绕差值
    {
        MachineDefinition d = MachineDefinition::presetXyzAC();
        WorkpiecePose p;
        p.tip = {0, 0, 0};
        p.toolAxis = Vec3{1, 0, 0};
        SolveOptions so;
        so.toolLength = 50.0;
        so.previous.a = -170.0;
        so.previous.c = 100.0;
        auto r = solveWorkpiecePose(d, p, so);
        CHECK(r.ok);
        if (r.ok) {
            // 两候选为 (A=90,C=90) 与 (A=-90,C=-90)：环绕角差分别 ~(-100,-10) 与 (80,170)
            CHECK_NEAR(r.axes.a, 90.0, 1e-6);
            CHECK_NEAR(r.axes.c, 90.0, 1e-6);
        }
    }
    // 奇异与限位警告 + 倾斜刀轴拒绝
    {
        // XYZ-AC 的 A=0 奇异（刀轴与 C 轴平行，C 不可由刀轴确定）：给 previous C=35，应保留并给 warning
        MachineDefinition d = MachineDefinition::presetXyzAC();
        KinematicsOptions ko; ko.toolLength = 50.0;
        AxisValues ax; ax.a = 0; ax.c = 35;
        KinematicsState s = evaluateKinematics(d, ax, ko);
        WorkpiecePose p; p.tip = s.worldToWorkpiece().transformPoint(s.toolTip);
        p.toolAxis = s.worldToWorkpiece().transformDirection(s.toolAxis).normalized();
        SolveOptions so; so.toolLength = 50.0; so.previous = ax;
        auto r = solveWorkpiecePose(d, p, so);
        CHECK(r.ok);
        CHECK_NEAR(r.axes.c, 35.0, 1e-6);
        bool warn = false; for (auto& w : r.warnings) warn |= w.find("奇异") != std::string::npos;
        CHECK(warn);
        CHECK(std::isfinite(r.axes.a) && std::isfinite(r.axes.c) && std::isfinite(r.axes.x));
        // XYZ-BC B=0 奇异：C 用 previous=25
        MachineDefinition db = MachineDefinition::presetXyzBC();
        AxisValues axb; axb.b = 0; axb.c = 25;
        KinematicsState sb = evaluateKinematics(db, axb, ko);
        WorkpiecePose pb; pb.tip = sb.worldToWorkpiece().transformPoint(sb.toolTip);
        pb.toolAxis = sb.worldToWorkpiece().transformDirection(sb.toolAxis).normalized();
        SolveOptions sob; sob.toolLength = 50.0; sob.previous = axb;
        auto rb = solveWorkpiecePose(db, pb, sob);
        CHECK(rb.ok); CHECK_NEAR(rb.axes.c, 25.0, 1e-6);
        bool warnB = false; for (auto& w : rb.warnings) warnB |= w.find("奇异") != std::string::npos;
        CHECK(warnB);
        // 限位超程 warning：把 A 限位收紧到 ±20，期望 A≈30 时仍有 ok + warning "A"
        MachineDefinition dl = MachineDefinition::presetXyzAC();
        dl.components[dl.findByRegister(AxisRegister::A)].link.minValue = -20;
        dl.components[dl.findByRegister(AxisRegister::A)].link.maxValue = 20;
        AxisValues axl; axl.a = 30; axl.c = 10;
        KinematicsState sl = evaluateKinematics(dl, axl, ko);
        WorkpiecePose pl; pl.tip = sl.worldToWorkpiece().transformPoint(sl.toolTip);
        pl.toolAxis = sl.worldToWorkpiece().transformDirection(sl.toolAxis).normalized();
        SolveOptions sol; sol.toolLength = 50.0; sol.previous = axl; sol.checkLimits = true;
        auto rl = solveWorkpiecePose(dl, pl, sol);
        CHECK(rl.ok);
        bool warnL = false; for (auto& w : rl.warnings) warnL |= w.find("A") != std::string::npos;
        CHECK(warnL);
        // 倾斜刀轴在 XYZ / XYZ-C 上拒绝
        WorkpiecePose tilted; tilted.tip = {0,0,10}; tilted.toolAxis = Vec3{0.2,0,0.98}.normalized();
        CHECK(!solveWorkpiecePose(MachineDefinition::presetXyz(), tilted, {}).ok);
        CHECK(!solveWorkpiecePose(MachineDefinition::presetXyzC(), tilted, {}).ok);
    }
    return camx::test::reportAndExit();
}
