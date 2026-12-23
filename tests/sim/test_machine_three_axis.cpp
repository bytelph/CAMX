// 用现有三轴演示刀路(三轴双刀/下刀/整圆/方环/三角环)在真实机床上验证
// 机床仿真是否让刀尖在工件坐标系下严格走完同一刀路。
#include "test_runner.h"

#include "Sim/Demo/three_axis_demo.h"
#include "Sim/Machine/kinematics.h"
#include "Sim/Machine/machine_nc.h"
#include "Sim/Machine/machine_trajectory.h"
#include "Sim/Machine/qmch_importer.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace {

using namespace camx::sim;

std::filesystem::path sourcePath(const char* rel) {
    return std::filesystem::path(std::filesystem::u8path(CAMX_SOURCE_DIR)) /
           std::filesystem::u8path(rel);
}

std::vector<ToolpathPoseSample> toSamples(const std::vector<ToolPose>& poses) {
    std::vector<ToolpathPoseSample> out;
    out.reserve(poses.size());
    for (const ToolPose& p : poses) {
        ToolpathPoseSample s;
        s.pose = p;
        out.push_back(s);
    }
    return out;
}

// 对一段直线插值位姿检查：机床正解回工件坐标后刀尖/刀轴必须等于目标。
bool checkOp(const MachineDefinition& def, const std::vector<ToolPose>& poses,
             double toolLength, const char* name) {
    MachineTrajectoryOptions opts;
    opts.toolLength = toolLength;
    opts.maxLinearStepMm = 2.0;
    opts.maxAngularStepDeg = 2.0;
    const MachineTrajectory tr = buildTrajectoryFromPoses(def, toSamples(poses), opts);
    std::printf("  op %s: ok=%d samples=%zu err=%s\n", name, int(tr.ok),
                tr.samples.size(), tr.error.c_str());
    bool ok = tr.ok && !tr.samples.empty();
    if (!ok) return false;

    KinematicsOptions ko;
    ko.toolLength = toolLength;
    const Vec3 up{0, 0, 1};
    double worstTip = 0.0, worstAxis = 0.0;
    for (const MachineTrajectorySample& s : tr.samples) {
        Vec3 target;
        if (s.sourceBlock == 1) {
            target = poses[0].tipPosition;
        } else {
            if (s.sourceBlock > poses.size()) continue;
            const double t = s.segmentProgress;
            const ToolPose& a = poses[s.sourceBlock - 2];
            const ToolPose& b = poses[s.sourceBlock - 1];
            target = a.tipPosition + (b.tipPosition - a.tipPosition) * t;
        }
        const KinematicsState k = evaluateKinematics(def, s.axes, ko);
        const Mat4 w2w = k.worldToWorkpiece();
        const Vec3 tipWp = w2w.transformPoint(k.toolTip);
        const Vec3 axisWp = w2w.transformDirection(k.toolAxis).normalized();
        worstTip = std::max(worstTip, (tipWp - target).length());
        worstAxis = std::max(worstAxis, (axisWp - up).length());
    }
    std::printf("    worstTip=%.3g worstAxis=%.3g\n", worstTip, worstAxis);
    if (worstTip > 1e-4 || worstAxis > 1e-6) ok = false;
    // 最后一个样本必须精确落在末位姿
    {
        const auto& last = tr.samples.back();
        const KinematicsState k = evaluateKinematics(def, last.axes, ko);
        const Vec3 tipWp = k.worldToWorkpiece().transformPoint(k.toolTip);
        if ((tipWp - poses.back().tipPosition).length() > 1e-4) ok = false;
    }
    return ok;
}

// 把三轴演示刀路的离散位姿写成普通 G 代码(G90/G21, G0 首点 + G1 后续点)。
std::string makeNcFromPoses(const std::vector<ToolPose>& poses) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(6);
    out << "G90 G21\n";
    for (std::size_t i = 0; i < poses.size(); ++i) {
        const Vec3& p = poses[i].tipPosition;
        out << (i == 0 ? "G0" : "G1") << " X" << p.x << " Y" << p.y << " Z" << p.z << "\n";
    }
    return out.str();
}

// 同一操作分别走「NC 工件坐标」与「位姿流」两条入口,验证真实机床上刀尖路径一致。
bool checkOpViaNc(const MachineDefinition& def, const std::vector<ToolPose>& poses,
                  double toolLength, const Vec3& offset, const char* name) {
    auto nc = parseMachineNcText(makeNcFromPoses(poses));
    MachineTrajectoryOptions opts;
    opts.toolLength = toolLength;
    opts.workpieceOffset = offset;
    opts.maxLinearStepMm = 2.0;
    opts.maxAngularStepDeg = 2.0;
    const MachineTrajectory tr = buildTrajectoryFromNc(def, nc, opts);
    const MachineTrajectory trPose = buildTrajectoryFromPoses(def, toSamples(poses), opts);
    std::printf("  nc %s: ok=%d samples=%zu err=%s\n", name, int(tr.ok),
                tr.samples.size(), tr.error.c_str());
    bool ok = tr.ok && !tr.samples.empty() && trPose.ok && !trPose.samples.empty();
    if (!ok) return false;

    KinematicsOptions ko;
    ko.toolLength = toolLength;
    ko.workpieceOffset = offset;
    const Vec3 up{0, 0, 1};
    double worstTip = 0.0, worstAxis = 0.0;
    for (const MachineTrajectorySample& s : tr.samples) {
        if (s.sourceBlock == 0) continue; // 初始样本
        Vec3 target;
        if (s.sourceBlock == 1) {
            if (s.segmentProgress < 1.0 - 1e-12) continue; // 首块 G0 从初始位姿趋近
            target = poses[0].tipPosition;
        } else {
            if (s.sourceBlock > poses.size()) continue;
            if (s.sourceBlock == 2) {
                const ToolPose& a = poses[0];
                const ToolPose& b = poses[1];
                target = a.tipPosition + (b.tipPosition - a.tipPosition) * s.segmentProgress;
            } else {
                const ToolPose& a = poses[s.sourceBlock - 2];
                const ToolPose& b = poses[s.sourceBlock - 1];
                target = a.tipPosition + (b.tipPosition - a.tipPosition) * s.segmentProgress;
            }
            if (s.sourceBlock == 2 && s.segmentProgress >= 1.0 - 1e-12) {
                target = poses[1].tipPosition;
            }
        }
        const KinematicsState k = evaluateKinematics(def, s.axes, ko);
        const Mat4 w2w = k.worldToWorkpiece();
        const Vec3 tipWp = w2w.transformPoint(k.toolTip);
        const Vec3 axisWp = w2w.transformDirection(k.toolAxis).normalized();
        worstTip = std::max(worstTip, (tipWp - target).length());
        worstAxis = std::max(worstAxis, (axisWp - up).length());
    }
    std::printf("    worstTip=%.3g worstAxis=%.3g\n", worstTip, worstAxis);
    if (worstTip > 1e-4 || worstAxis > 1e-6) ok = false;
    // 末位姿精确一致
    {
        const KinematicsState k = evaluateKinematics(def, tr.samples.back().axes, ko);
        const Vec3 tipWp = k.worldToWorkpiece().transformPoint(k.toolTip);
        if ((tipWp - poses.back().tipPosition).length() > 1e-4) ok = false;
    }
    return ok;
}

} // namespace

int main() {
    using namespace camx::sim;

    const char* machines[][2] = {
        {"library/machine/Mill_3Axis_MikronHEM800/Mill_3Axis_MikronHEM800.qmch", "Mikron"},
        {"library/machine/Mill_5Axis_AC_Hermle42/Mill_5Axis_AC_Hermle42.qmch", "Hermle42"},
        {"library/machine/Mill_5Axis_BC_DMU80P/Mill_5Axis_BC_DMU80P.qmch", "DMU80P"},
    };

    const ThreeAxisTwoLineDemo twoLine = buildThreeAxisTwoLineDemo(1.0, 10);
    const BallHoleDemo ballHole = buildBallHoleDemo(1.0, 12);
    const FlatCircleDemo circle = buildFlatCircleDemo(1.0, 48);
    const SquareRingDemo square = buildSquareRingDemo(1.0, 12);
    const TriangleRingDemo triangle = buildTriangleRingDemo(1.0, 12);

    for (const auto& m : machines) {
        const auto path = sourcePath(m[0]);
        if (!std::filesystem::exists(path)) {
            std::printf("SKIP: missing %s\n", m[1]);
            continue;
        }
        const QmchImportResult imported = importQmch(path);
        CHECK(imported.ok);
        if (!imported.ok) continue;
        const MachineDefinition& def = imported.definition;
        std::printf("machine %s topology=%s\n", m[1], toString(classifyTopology(def)).c_str());

        CHECK(imported.ok && classifyTopology(def) != MachineTopology::Unsupported);
        CHECK(checkOp(def, twoLine.flatOp.poses, 50.0, "threeAxisFlatLine"));
        CHECK(checkOp(def, twoLine.ballOp.poses, 50.0, "threeAxisBallLine"));
        CHECK(checkOp(def, ballHole.op.poses, 50.0, "ballHole"));
        CHECK(checkOp(def, circle.op.poses, 50.0, "flatCircle"));
        CHECK(checkOp(def, square.op.poses, 50.0, "squareRing"));
        CHECK(checkOp(def, triangle.op.poses, 50.0, "triangleRing"));

        // NC 工件坐标入口与位姿流入口走同一批三轴案例(含非零工件偏置)
        const Vec3 offset{0, 0, 0};
        CHECK(checkOpViaNc(def, twoLine.flatOp.poses, 50.0, offset, "flatLine"));
        CHECK(checkOpViaNc(def, twoLine.ballOp.poses, 50.0, offset, "ballLine"));
        CHECK(checkOpViaNc(def, ballHole.op.poses, 50.0, offset, "ballHole"));
        CHECK(checkOpViaNc(def, circle.op.poses, 50.0, offset, "flatCircle"));
        CHECK(checkOpViaNc(def, square.op.poses, 50.0, offset, "squareRing"));
        CHECK(checkOpViaNc(def, triangle.op.poses, 50.0, offset, "triangleRing"));
        const Vec3 shifted{10.0, -5.0, 20.0};
        CHECK(checkOpViaNc(def, square.op.poses, 50.0, shifted, "squareRingOffset"));
    }
    return camx::test::reportAndExit();
}
