#include "Sim/Machine/machine_trajectory.h"

#include "Sim/Machine/machine_ik.h"

#include <algorithm>
#include <cmath>

namespace camx::sim {

namespace {

constexpr AxisRegister kWordRegisters[6] = {
    AxisRegister::X, AxisRegister::Y, AxisRegister::Z,
    AxisRegister::A, AxisRegister::B, AxisRegister::C};

int stepsFor(double linearDelta, double angularDelta, const MachineTrajectoryOptions& opts) {
    double steps = 1.0;
    if (opts.maxLinearStepMm > 0.0) {
        steps = std::max(steps, std::ceil(linearDelta / opts.maxLinearStepMm - 1e-9));
    }
    if (opts.maxAngularStepDeg > 0.0) {
        steps = std::max(steps, std::ceil(angularDelta / opts.maxAngularStepDeg - 1e-9));
    }
    return std::max(1, static_cast<int>(steps));
}

double maxAbsRotaryDelta(const AxisValues& a, const AxisValues& b) {
    return std::max({std::fabs(b.a - a.a), std::fabs(b.b - a.b), std::fabs(b.c - a.c)});
}

void addWarning(MachineTrajectory& tr, const std::string& msg) {
    if (std::find(tr.warnings.begin(), tr.warnings.end(), msg) == tr.warnings.end()) {
        tr.warnings.push_back(msg);
    }
}

std::string blockPrefix(std::uint32_t index, const MachineNcBlock& block) {
    return "块 " + std::to_string(index) + "（行 " + std::to_string(block.line) + "）: ";
}

double polylineLength(const std::vector<Vec3>& points) {
    double total = 0.0;
    for (std::size_t i = 1; i < points.size(); ++i) {
        total += (points[i] - points[i - 1]).length();
    }
    return total;
}

// 按折线弧长比例 t∈[0,1] 取点;空/退化折线返回末点。
Vec3 pointAlongPolyline(const std::vector<Vec3>& points, double t, double totalLen) {
    if (points.empty()) return Vec3{};
    if (points.size() == 1) return points.front();
    if (totalLen <= 1e-12) return points.back();
    double remaining = totalLen * std::clamp(t, 0.0, 1.0);
    for (std::size_t i = 1; i < points.size(); ++i) {
        const double segLen = (points[i] - points[i - 1]).length();
        if (remaining <= segLen || i + 1 == points.size()) {
            const double frac = segLen > 1e-12 ? std::clamp(remaining / segLen, 0.0, 1.0)
                                               : 1.0;
            return points[i - 1] + (points[i] - points[i - 1]) * frac;
        }
        remaining -= segLen;
    }
    return points.back();
}

} // namespace

MachineTrajectory buildTrajectoryFromNc(const MachineDefinition& def,
                                        const MachineNcProgram& program,
                                        const MachineTrajectoryOptions& opts) {
    MachineTrajectory result;
    result.topology = classifyTopology(def);
    if (result.topology == MachineTopology::Unsupported) {
        result.error = "不支持的机床拓扑（首期仅支持铣削）";
        return result;
    }
    if (!program.ok) {
        result.error = program.error;
        return result;
    }

    AxisValues axes = initialAxisValues(def);
    result.samples.push_back(MachineTrajectorySample{axes, 0, 0.0});
    result.ok = true;

    if (program.skipped > 0 || program.unsupported > 0) {
        addWarning(result, "NC 中有未生成轨迹的块：跳过 " +
                               std::to_string(program.skipped) + "，不支持 " +
                               std::to_string(program.unsupported));
    }

    AxisValues rotaryModal = axes;   // 工件坐标模式转轴模态
    Vec3 tipModalWp{0, 0, 0};        // 工件坐标刀尖模态
    bool inWorkpieceMode = false;

    for (std::size_t bi = 0; bi < program.blocks.size(); ++bi) {
        const MachineNcBlock& block = program.blocks[bi];
        const auto lengthIt = opts.assemblyLengths.find(block.tool);
        const double toolLength = lengthIt == opts.assemblyLengths.end() ? opts.toolLength : lengthIt->second;
        const std::uint32_t sourceBlock = static_cast<std::uint32_t>(bi + 1);
        const std::string prefix = blockPrefix(sourceBlock, block);

        if (block.kind == MachineMoveKind::Arc && block.plane != MachinePlane::XY) {
            result.ok = false;
            result.error = prefix + "仅支持 G17 圆弧";
            return result;
        }

        if (block.machineCoords) {
            // G53:直接按机床轴坐标执行,不改变工件坐标模态(G53 之后的非 G53 块
            // 仍回到原工件坐标模态)。
            AxisValues next = axes;
            for (int i = 0; i < 6; ++i) {
                if (!block.hasWord[i]) continue;
                const AxisRegister reg = kWordRegisters[i];
                if (def.findByRegister(reg) < 0) {
                    addWarning(result, prefix + std::string(1, "XYZABC"[i]) +
                                           " 轴未在机床配置中，已忽略");
                    continue;
                }
                next[reg] = block.incremental ? axes[reg] + block.word[i] : block.word[i];
            }

            if (opts.checkLimits) {
                std::vector<std::string> limitWarnings;
                appendAxisLimitWarnings(def, next, limitWarnings);
                for (const std::string& w : limitWarnings) addWarning(result, prefix + w);
            }

            if (block.kind == MachineMoveKind::Arc && (block.hasI || block.hasJ)) {
                NcMove move;
                move.kind = NcMoveKind::Arc;
                move.start = Vec3{axes.x, axes.y, axes.z};
                move.end = Vec3{next.x, next.y, next.z};
                move.arcCenter = Vec3{move.start.x + block.i, move.start.y + block.j,
                                      move.start.z};
                move.clockwise = block.clockwise;
                move.line = block.line;
                move.tool = block.tool;
                const std::vector<Vec3> points = flattenArc(move, opts.arc);
                const double totalLen = polylineLength(points);
                const double totalRot = maxAbsRotaryDelta(axes, next);
                const int steps = stepsFor(totalLen, totalRot, opts);
                for (int k = 1; k <= steps; ++k) {
                    const double progress = static_cast<double>(k) / steps;
                    MachineTrajectorySample sample;
                    sample.sourceBlock = sourceBlock;
                    sample.segmentProgress = progress;
                    if (k == steps) {
                        sample.axes = next;
                    } else {
                        const Vec3 p = pointAlongPolyline(points, progress, totalLen);
                        sample.axes = axes;
                        sample.axes.x = p.x;
                        sample.axes.y = p.y;
                        sample.axes.z = p.z;
                        sample.axes.a = axes.a + (next.a - axes.a) * progress;
                        sample.axes.b = axes.b + (next.b - axes.b) * progress;
                        sample.axes.c = axes.c + (next.c - axes.c) * progress;
                    }
                    result.samples.push_back(sample);
                }
                axes = next;
                continue;
            }

            const double linDelta = std::sqrt(
                (next.x - axes.x) * (next.x - axes.x) +
                (next.y - axes.y) * (next.y - axes.y) +
                (next.z - axes.z) * (next.z - axes.z));
            const double rotDelta = maxAbsRotaryDelta(axes, next);
            const int steps = stepsFor(linDelta, rotDelta, opts);
            const AxisValues start = axes;
            for (int k = 1; k <= steps; ++k) {
                const double t = static_cast<double>(k) / steps;
                MachineTrajectorySample sample;
                sample.sourceBlock = sourceBlock;
                sample.segmentProgress = t;
                if (k == steps) {
                    sample.axes = next;
                } else {
                    sample.axes = start;
                    sample.axes.x = start.x + (next.x - start.x) * t;
                    sample.axes.y = start.y + (next.y - start.y) * t;
                    sample.axes.z = start.z + (next.z - start.z) * t;
                    sample.axes.a = start.a + (next.a - start.a) * t;
                    sample.axes.b = start.b + (next.b - start.b) * t;
                    sample.axes.c = start.c + (next.c - start.c) * t;
                }
                result.samples.push_back(sample);
            }
            axes = next;
            continue;
        }

        // 工件坐标模式:非 G53 块的 X/Y/Z 为工件坐标刀尖(G54/装夹系由
        // workpieceOffset 决定),A/B/C 为转轴指令角度;与材料去除仿真保持同一
        // 刀尖路径。首次进入时用当前轴位姿 FK 得到工件坐标刀尖初值。
        if (!inWorkpieceMode) {
            const KinematicsState ks = evaluateKinematics(
                def, axes, KinematicsOptions{toolLength, opts.workpieceOffset});
            tipModalWp = ks.worldToWorkpiece().transformPoint(ks.toolTip);
            rotaryModal = axes;
            inWorkpieceMode = true;
        }

        const Vec3 startTip = tipModalWp;
        const AxisValues startRot = rotaryModal;
        Vec3 nextTip = startTip;
        AxisValues nextRot = startRot;

        for (int i = 0; i < 6; ++i) {
            if (!block.hasWord[i]) continue;
            const AxisRegister reg = kWordRegisters[i];
            if (def.findByRegister(reg) < 0) {
                addWarning(result, prefix + std::string(1, "XYZABC"[i]) +
                                       " 轴未在机床配置中，已忽略");
                continue;
            }
            if (i < 3) {
                const double cur = startTip[i];
                nextTip[i] = block.incremental ? cur + block.word[i] : block.word[i];
            } else {
                const double cur = startRot[reg];
                nextRot[reg] = block.incremental ? cur + block.word[i] : block.word[i];
            }
        }
        tipModalWp = nextTip;
        rotaryModal = nextRot;

        std::vector<Vec3> path;
        if (block.kind == MachineMoveKind::Arc && (block.hasI || block.hasJ)) {
            NcMove move;
            move.kind = NcMoveKind::Arc;
            move.start = startTip;
            move.end = nextTip;
            move.arcCenter = Vec3{startTip.x + block.i, startTip.y + block.j, startTip.z};
            move.clockwise = block.clockwise;
            move.line = block.line;
            move.tool = block.tool;
            path = flattenArc(move, opts.arc);
        } else {
            path = {startTip, nextTip};
        }
        const double totalLen = polylineLength(path);
        const double totalRot = maxAbsRotaryDelta(startRot, nextRot);
        const int steps = stepsFor(totalLen, totalRot, opts);
        for (int k = 1; k <= steps; ++k) {
            const double progress = static_cast<double>(k) / steps;
            const bool isFinal = (k == steps);
            const Vec3 interpTip = isFinal ? nextTip : pointAlongPolyline(path, progress, totalLen);
            AxisValues interpRot = startRot;
            interpRot.a = startRot.a + (nextRot.a - startRot.a) * progress;
            interpRot.b = startRot.b + (nextRot.b - startRot.b) * progress;
            interpRot.c = startRot.c + (nextRot.c - startRot.c) * progress;

            SolveOptions solveOpts;
            solveOpts.toolLength = toolLength;
            solveOpts.workpieceOffset = opts.workpieceOffset;
            solveOpts.previous = axes;
            solveOpts.checkLimits = opts.checkLimits;
            const SolveResult sr = solveLinearForTip(def, interpRot, interpTip, solveOpts);
            if (!sr.ok) {
                result.ok = false;
                result.error = prefix + "刀位求解失败: " + sr.error;
                return result;
            }
            for (const std::string& w : sr.warnings) addWarning(result, prefix + w);
            axes = sr.axes;
            result.samples.push_back(MachineTrajectorySample{axes, sourceBlock, progress});
        }
    }

    for (auto& sample : result.samples) {
        if (!sample.sourceBlock) continue;
        const auto& block = program.blocks.at(sample.sourceBlock - 1);
        sample.cutting = block.kind != MachineMoveKind::Rapid && !block.spindleStopped;
        sample.tool = block.tool;
        sample.line = block.line;
    }
    return result;
}

MachineTrajectory buildTrajectoryFromPoses(const MachineDefinition& def,
                                           const std::vector<ToolpathPoseSample>& poses,
                                           const MachineTrajectoryOptions& opts) {
    MachineTrajectory result;
    result.topology = classifyTopology(def);
    if (result.topology == MachineTopology::Unsupported) {
        result.error = "不支持的机床拓扑（首期仅支持铣削）";
        return result;
    }
    if (poses.empty()) {
        result.error = "没有刀路位姿";
        return result;
    }

    const double degToRad = kPi / 180.0;
    AxisValues prevAxes = initialAxisValues(def);

    auto makeSolveOptions = [&](const AxisValues& previous) {
        SolveOptions so;
        so.toolLength = opts.toolLength;
        so.workpieceOffset = opts.workpieceOffset;
        so.previous = previous;
        so.checkLimits = opts.checkLimits;
        return so;
    };

    // 首样本直接取第一个位姿解出的轴值。
    {
        WorkpiecePose wp;
        wp.tip = poses[0].pose.tipPosition;
        wp.toolAxis = poses[0].pose.toolAxis;
        wp.hasHint = poses[0].hasAxisHint;
        if (poses[0].hasAxisHint) wp.rotationHint = poses[0].axisHint;
        const SolveResult sr = solveWorkpiecePose(def, wp, makeSolveOptions(prevAxes));
        if (!sr.ok) {
            result.error = "首样本逆解失败: " + sr.error;
            return result;
        }
        for (const std::string& w : sr.warnings) addWarning(result, w);
        prevAxes = sr.axes;
        result.samples.push_back(MachineTrajectorySample{prevAxes, 1, 0.0});
    }

    for (std::size_t i = 1; i < poses.size(); ++i) {
        const ToolPose& prevPose = poses[i - 1].pose;
        const ToolPose& curPose = poses[i].pose;
        const Vec3 tipPrev = prevPose.tipPosition;
        const Vec3 tipCur = curPose.tipPosition;
        const Vec3 axisPrev = prevPose.toolAxis.normalized();
        const Vec3 axisCur = curPose.toolAxis.normalized();
        const Vec3 deltaTip = tipCur - tipPrev;
        const double linearDelta = deltaTip.length();
        const double angularDeltaDeg =
            std::acos(std::clamp(axisPrev.dot(axisCur), -1.0, 1.0)) / degToRad;
        const Quat deltaQuat = Quat::fromTwoVectors(axisPrev, axisCur);
        const int steps = stepsFor(linearDelta, angularDeltaDeg, opts);

        const AxisValues segStartAxes = prevAxes;   // 提示插值的起点(上一段末解出的轴值)
        const AxisValues hintTarget = poses[i].axisHint;
        const bool hasHint = poses[i].hasAxisHint;
        const std::uint32_t sourceBlock = static_cast<std::uint32_t>(i + 1);

        for (int k = 1; k <= steps; ++k) {
            const double t = static_cast<double>(k) / static_cast<double>(steps);
            const bool isFinal = (k == steps);

            WorkpiecePose wp;
            wp.tip = isFinal ? tipCur : tipPrev + deltaTip * t;
            wp.toolAxis = isFinal
                              ? axisCur
                              : Quat::slerp(Quat::identity(), deltaQuat, t)
                                    .rotate(axisPrev)
                                    .normalized();
            if (hasHint) {
                wp.hasHint = true;
                wp.rotationHint.a = segStartAxes.a + (hintTarget.a - segStartAxes.a) * t;
                wp.rotationHint.b = segStartAxes.b + (hintTarget.b - segStartAxes.b) * t;
                wp.rotationHint.c = segStartAxes.c + (hintTarget.c - segStartAxes.c) * t;
            } else {
                wp.hasHint = false;
            }

            const SolveResult sr = solveWorkpiecePose(def, wp, makeSolveOptions(prevAxes));
            if (!sr.ok) {
                result.ok = false;
                result.error = "段 " + std::to_string(i) + " 逆解失败: " + sr.error;
                return result;
            }
            for (const std::string& w : sr.warnings) addWarning(result, w);
            prevAxes = sr.axes;
            result.samples.push_back(MachineTrajectorySample{prevAxes, sourceBlock, t});
        }
    }

    if (result.topology == MachineTopology::XyzC) {
        bool anyAxisHint = false;
        for (const ToolpathPoseSample& p : poses) {
            if (p.hasAxisHint) {
                anyAxisHint = true;
                break;
            }
        }
        if (!anyAxisHint) {
            addWarning(result, "XYZ-C 拓扑刀轴竖直，位姿流未提供 C 轴提示，C 角保持上一值");
        }
    }

    result.ok = true;
    return result;
}

std::vector<ToolpathPoseSample> makeDemoToolpathPoses(int segments) {
    std::vector<ToolpathPoseSample> poses;
    if (segments <= 0) return poses;
    poses.reserve(static_cast<std::size_t>(segments) + 1);
    const double degToRad = kPi / 180.0;
    for (int i = 0; i <= segments; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(segments);
        const Vec3 tip{20.0 + 160.0 * t,
                       40.0 + 15.0 * std::sin(2.0 * kPi * t),
                       35.0};
        // 倾角保持在 5°..25°:既演示五轴摆动又避开刀轴竖直时的 C 轴奇异点。
        const double tilt = (15.0 + 10.0 * std::sin(2.0 * kPi * t)) * degToRad;
        const double az = 2.0 * kPi * t;
        const Vec3 toolAxis{std::sin(tilt) * std::cos(az),
                            std::sin(tilt) * std::sin(az),
                            std::cos(tilt)};
        ToolpathPoseSample sample;
        sample.pose = makeToolPose(tip, toolAxis);
        sample.hasAxisHint = false;
        poses.push_back(sample);
    }
    return poses;
}

std::vector<ToolPose> makeFiveAxisSPoses(int segments) {
    std::vector<ToolPose> poses;
    if (segments <= 0) return poses;
    const double x0 = 20.0, x1 = 180.0;
    const double yCenter = 40.0, amp = 18.0;
    const double zCut = 35.0;
    const double L = x1 - x0;
    const double k = 2.0 * kPi / L;
    poses.reserve(static_cast<std::size_t>(segments) + 1);
    for (int i = 0; i <= segments; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(segments);
        const double x = x0 + L * t;
        const double y = yCenter + amp * std::sin(k * (x - x0));
        const double a = -0.35 * std::cos(k * (x - x0));
        const double b = 0.35 * std::sin(k * (x - x0));
        const Vec3 dir{std::sin(b) * std::cos(a), -std::sin(a),
                       std::cos(a) * std::cos(b)};
        poses.push_back(makeToolPose({x, y, zCut}, dir));
    }
    return poses;
}

} // namespace camx::sim
