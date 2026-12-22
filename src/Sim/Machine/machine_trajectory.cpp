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

    AxisValues rotaryModal = axes;   // RTCP 转轴模态
    Vec3 tipModalWp{0, 0, 0};        // RTCP 工件坐标刀尖模态
    bool inRtcp = false;

    for (std::size_t bi = 0; bi < program.blocks.size(); ++bi) {
        const MachineNcBlock& block = program.blocks[bi];
        const std::uint32_t sourceBlock = static_cast<std::uint32_t>(bi + 1);
        const std::string prefix = blockPrefix(sourceBlock, block);

        if (block.kind == MachineMoveKind::Arc && block.plane != MachinePlane::XY) {
            result.ok = false;
            result.error = prefix + "仅支持 G17 圆弧";
            return result;
        }

        const bool rtcpMode = block.rtcp && !block.machineCoords;
        if (!rtcpMode) {
            // 轴坐标模式(含 G53)。G53 不改变 inRtcp/tipModalWp 模态。
            if (!block.machineCoords && inRtcp) inRtcp = false;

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

            if (block.kind == MachineMoveKind::Arc && block.hasI && block.hasJ) {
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

        // RTCP 模式。
        if (!inRtcp) {
            const KinematicsState ks = evaluateKinematics(
                def, axes, KinematicsOptions{opts.toolLength, opts.workpieceOffset});
            tipModalWp = ks.worldToWorkpiece().transformPoint(ks.toolTip);
            rotaryModal = axes;
            inRtcp = true;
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
        if (block.kind == MachineMoveKind::Arc && block.hasI && block.hasJ) {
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
            solveOpts.toolLength = opts.toolLength;
            solveOpts.workpieceOffset = opts.workpieceOffset;
            solveOpts.previous = axes;
            solveOpts.checkLimits = opts.checkLimits;
            const SolveResult sr = solveRtcpBlock(def, interpRot, interpTip, solveOpts);
            if (!sr.ok) {
                result.ok = false;
                result.error = prefix + "RTCP 求解失败: " + sr.error;
                return result;
            }
            for (const std::string& w : sr.warnings) addWarning(result, prefix + w);
            axes = sr.axes;
            result.samples.push_back(MachineTrajectorySample{axes, sourceBlock, progress});
        }
    }

    return result;
}

} // namespace camx::sim
