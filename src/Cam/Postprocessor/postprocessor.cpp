#include "Cam/Postprocessor/postprocessor.h"

#include "Cam/Kinematics/three_axis.h"
#include "Cam/Toolpath/path_utils.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <type_traits>

namespace camx::cam {

namespace {

std::string fmtNum(double v, int decimals) {
    std::ostringstream os;
    os << std::fixed << std::setprecision(decimals) << v;
    std::string s = os.str();
    // 去掉多余的 0（保留至少一位小数）
    if (s.find('.') != std::string::npos) {
        while (s.size() > 1 && s.back() == '0')
            s.pop_back();
        if (!s.empty() && s.back() == '.')
            s.push_back('0');
    }
    if (s == "-0.0" || s == "-0")
        s = "0.0";
    return s;
}

bool isThreeAxis(const MachineDefinition& m) {
    return m.axes.size() == 3 && m.axes[0].name == "X" && m.axes[1].name == "Y" &&
           m.axes[2].name == "Z";
}

std::string axisWord(const std::string& name, double value, int decimals) {
    return name + fmtNum(value, decimals);
}

std::string motionWords(const MachineMotion& motion, const MachineDefinition& machine,
                        int decimals) {
    std::string out;
    for (const auto& axis : machine.axes) {
        const double v = motion.axes.get(axis.name, 0.0);
        if (std::abs(v) < 1e-12 && axis.kind == AxisKind::Rotary)
            continue;   // 省略 0 度旋转轴
        out += " " + axisWord(axis.name, v, decimals);
    }
    return out;
}

} // namespace

ValidationResult GenericFanucPost::validate(const PostContext& context) const {
    ValidationResult r;
    const auto& m = context.machine;
    if (!m.axis("X") || !m.axis("Y") || !m.axis("Z"))
        r.error(ErrorCode::PostInvalid, "后处理需要 X/Y/Z 三根直线轴");
    if (context.programName.empty())
        r.warning("程序名为空，将使用 CAMX");
    return r;
}

GenericFanucPost::GenericFanucPost(PostOptions options) : m_options(std::move(options)) {}

std::string GenericFanucPost::generate(const MachineMotionProgram& motion,
                                       const PostContext& context) {
    std::ostringstream os;
    const auto& machine = context.machine.axes.empty() ? motion.machine : context.machine;
    const int dec = std::max(0, m_options.decimals);

    const int programNumber = context.programNumber > 0 ? context.programNumber : 1;
    std::string programName = context.programName.empty() ? "CAMX" : context.programName;

    int lineNo = m_options.lineNumberStart;
    auto emitLine = [&](const std::string& s) {
        if (m_options.includeLineNumbers) {
            os << "N" << lineNo << " " << s << "\n";
            lineNo += m_options.lineNumberStep;
        } else {
            os << s << "\n";
        }
    };

    // —— 程序头 ——
    os << "%\n";
    os << "O" << std::setw(4) << std::setfill('0') << programNumber << std::setfill(' ') << "\n";
    emitLine("(" + programName + ")");
    emitLine("(CAMX CAM generic fanuc post)");
    if (m_options.useInches)
        emitLine("G20 G17 G40 G49 G80 G90");
    else
        emitLine("G21 G17 G40 G49 G80 G90");

    double spindle = 0.0;
    for (const auto& m : motion.motions) {
        if (m.spindleSpeed > spindle)
            spindle = m.spindleSpeed;
    }
    if (spindle <= 0.0)
        spindle = 3000.0;

    if (m_options.outputToolChange) {
        emitLine("T1 M6");
        emitLine("S" + fmtNum(spindle, 0) + " M3");
    }
    if (m_options.outputCoolant)
        emitLine(m_options.coolantOn);

    // 刀长补偿：取第一条运动的 Z 作为安全高度。
    double safeZ = 0.0;
    for (const auto& m : motion.motions) {
        if (m.motionType == MotionType::Rapid || m.motionType == MotionType::Retract) {
            safeZ = std::max(safeZ, m.axes.get("Z", 0.0));
        }
    }
    if (safeZ > 0.0)
        emitLine("G43 H1 Z" + fmtNum(safeZ, dec));

    Vec3 lastPos;
    bool hasLast = false;
    double lastFeed = -1.0;
    bool cycleActive = false;
    DrillCycleType activeCycleType = DrillCycleType::Drill;
    int activeCycleIndex = -1;

    auto closeCycle = [&]() {
        if (cycleActive) {
            emitLine("G80");
            cycleActive = false;
            activeCycleIndex = -1;
        }
    };

    auto emitCycle = [&](const DrillCycle& c) {
        if (!cycleActive || activeCycleType != c.type) {
            closeCycle();
            std::string code;
            switch (c.type) {
            case DrillCycleType::Drill: code = "G81"; break;
            case DrillCycleType::Peck: code = "G83"; break;
            case DrillCycleType::Dwell: code = "G82"; break;
            case DrillCycleType::Tap: code = "G84"; break;
            }
            // G98：循环结束后返回初始平面。
            std::string line = "G98 " + code;
            line += " X" + fmtNum(c.position.x, dec);
            line += " Y" + fmtNum(c.position.y, dec);
            line += " Z" + fmtNum(c.depth, dec);
            line += " R" + fmtNum(c.rPlane, dec);
            if (c.peck > 0.0)
                line += " Q" + fmtNum(c.peck, dec);
            if (c.dwell > 0.0)
                line += " P" + fmtNum(c.dwell, dec);
            if (c.feed > 0.0) {
                line += " F" + fmtNum(c.feed, dec);
                lastFeed = c.feed;
            }
            emitLine(line);
            cycleActive = true;
            activeCycleType = c.type;
            activeCycleIndex = -1;
        } else {
            // 同类型循环：模态坐标，仅更新 X/Y/Z/R/Q（为清晰起见输出完整坐标）。
            std::string code;
            switch (c.type) {
            case DrillCycleType::Drill: code = "G81"; break;
            case DrillCycleType::Peck: code = "G83"; break;
            case DrillCycleType::Dwell: code = "G82"; break;
            case DrillCycleType::Tap: code = "G84"; break;
            }
            std::string line = code;
            line += " X" + fmtNum(c.position.x, dec);
            line += " Y" + fmtNum(c.position.y, dec);
            line += " Z" + fmtNum(c.depth, dec);
            line += " R" + fmtNum(c.rPlane, dec);
            if (c.peck > 0.0)
                line += " Q" + fmtNum(c.peck, dec);
            if (c.feed > 0.0 && std::abs(c.feed - lastFeed) > 1e-9) {
                line += " F" + fmtNum(c.feed, dec);
                lastFeed = c.feed;
            }
            emitLine(line);
            activeCycleIndex = -1;
        }
    };

    for (const auto& m : motion.motions) {
        // 固定循环占位段：输出循环指令，跳过普通轴运动。
        if (m.cycleIndex >= 0 && m_options.useCannedCycles &&
            static_cast<std::size_t>(m.cycleIndex) < motion.cycles.size()) {
            if (activeCycleIndex != m.cycleIndex) {
                emitCycle(motion.cycles[static_cast<std::size_t>(m.cycleIndex)]);
                activeCycleIndex = m.cycleIndex;
            }
            continue;
        }

        // 非循环运动打断循环模态。
        if (m.motionType != MotionType::Rapid && m.motionType != MotionType::Retract)
            closeCycle();

        const Vec3 pos{m.axes.get("X", 0.0), m.axes.get("Y", 0.0), m.axes.get("Z", 0.0)};

        if (m.arc && isThreeAxis(machine)) {
            const ArcGeometry& a = *m.arc;
            const double nz = a.normal.z;
            if (std::abs(std::abs(nz) - 1.0) < 1e-6 && hasLast) {
                const bool ccw = (a.sweepAngle > 0.0) == (nz > 0.0);
                std::string line = ccw ? "G3" : "G2";
                line += " X" + fmtNum(pos.x, dec);
                line += " Y" + fmtNum(pos.y, dec);
                if (std::abs(pos.z - lastPos.z) > 1e-9)
                    line += " Z" + fmtNum(pos.z, dec);
                line += " I" + fmtNum(a.center.x - lastPos.x, dec);
                line += " J" + fmtNum(a.center.y - lastPos.y, dec);
                if (m.feedRate > 0.0 && std::abs(m.feedRate - lastFeed) > 1e-9) {
                    line += " F" + fmtNum(m.feedRate, dec);
                    lastFeed = m.feedRate;
                }
                emitLine(line);
                lastPos = pos;
                continue;
            }
        }

        std::string line;
        if (m.motionType == MotionType::Rapid) {
            line = "G0" + motionWords(m, machine, dec);
        } else {
            line = "G1" + motionWords(m, machine, dec);
            if (m.feedRate > 0.0 && std::abs(m.feedRate - lastFeed) > 1e-9) {
                line += " F" + fmtNum(m.feedRate, dec);
                lastFeed = m.feedRate;
            }
        }
        emitLine(line);
        lastPos = pos;
        hasLast = true;
    }
    closeCycle();

    // —— 程序尾 ——
    if (m_options.outputCoolant)
        emitLine(m_options.coolantOff);
    emitLine("M5");
    emitLine("G91 G28 Z0");
    emitLine("G90");
    emitLine("M30");
    os << "%\n";
    return os.str();
}

MachineMotionProgram buildMachineMotionProgram(const Toolpath& path,
                                               const IKinematicsSolver& solver,
                                               const Mat4& workCoordinate,
                                               const SamplingOptions& sampling,
                                               double spindleSpeed) {
    MachineMotionProgram program;
    program.machine = solver.machine();
    program.cycles = path.drillCycles;

    MachineAxisPosition seed;
    for (const auto& axis : program.machine.axes)
        seed.set(axis.name, 0.0);

    // 工件坐标系把 CL 点变换到世界坐标；后处理只接收世界（机床）坐标。
    auto toWorld = [&](const Vec3& p) { return workCoordinate.transformPoint(p); };

    // 初始种子：若路径首点在 X/Y/Z 轴限位内，用它减少逆解跳变。
    Vec3 first;
    if (toolpathFirstPoint(path, first)) {
        const Vec3 w = toWorld(first);
        seed.set("X", w.x);
        seed.set("Y", w.y);
        seed.set("Z", w.z);
    }
    MachineAxisPosition previous = seed;

    auto appendMotion = [&](const ToolPose& pose, MotionType motion, double feed, int cycleIndex) {
        IKResult ik = solver.inverse(pose, previous);
        if (!ik.reachable || ik.candidates.empty())
            return;
        const auto sel = selectContinuousSolution(program.machine, ik, previous);
        if (!sel.valid)
            return;
        MachineMotion mm;
        mm.axes = sel.position;
        mm.motionType = motion;
        mm.feedRate = feed;
        mm.spindleSpeed = spindleSpeed;
        mm.cycleIndex = cycleIndex;
        program.motions.push_back(mm);
        previous = sel.position;
    };

    for (const auto& seg : path.segments) {
        if (seg.cycleIndex >= 0) {
            // 循环占位段：给后处理一个位置锚点（机床轴坐标）。
            const Vec3 w = toWorld(segmentEnd(seg.geometry));
            ToolPose pose;
            pose.tcpPosition = w;
            appendMotion(pose, seg.motionType, seg.feedRate, seg.cycleIndex);
            continue;
        }

        std::visit(
            [&](const auto& g) {
                using T = std::decay_t<decltype(g)>;
                if constexpr (std::is_same_v<T, LineGeometry>) {
                    ToolPose pose;
                    pose.tcpPosition = toWorld(g.end);
                    appendMotion(pose, seg.motionType, seg.feedRate, -1);
                } else if constexpr (std::is_same_v<T, ArcGeometry>) {
                    const Vec3 startW = toWorld(arcPoint(g, g.startAngle));
                    const Vec3 endW = toWorld(arcPoint(g, g.startAngle + g.sweepAngle));
                    ToolPose pose;
                    pose.tcpPosition = endW;
                    IKResult ik = solver.inverse(pose, previous);
                    if (ik.reachable && !ik.candidates.empty()) {
                        const auto sel = selectContinuousSolution(program.machine, ik, previous);
                        if (sel.valid) {
                            MachineMotion mm;
                            mm.axes = sel.position;
                            mm.motionType = seg.motionType;
                            mm.feedRate = seg.feedRate;
                            mm.spindleSpeed = spindleSpeed;
                            ArcGeometry a;
                            a.center = toWorld(g.center);
                            a.normal = workCoordinate.transformDirection(g.normal).normalized();
                            a.radius = g.radius;
                            a.startAngle = g.startAngle;
                            a.sweepAngle = g.sweepAngle;
                            mm.arc = a;
                            program.motions.push_back(mm);
                            previous = sel.position;
                            (void)startW;
                            return;
                        }
                    }
                    // 逆解失败或非 3 轴：线性化。
                    const auto samples = sampleSegment(seg, sampling);
                    for (const auto& s : samples) {
                        ToolPose p = s.pose;
                        p.tcpPosition = toWorld(p.tcpPosition);
                        appendMotion(p, seg.motionType, seg.feedRate, -1);
                    }
                } else {
                    const auto samples = sampleSegment(seg, sampling);
                    for (const auto& s : samples) {
                        ToolPose p = s.pose;
                        p.tcpPosition = toWorld(p.tcpPosition);
                        p.toolAxis = workCoordinate.transformDirection(p.toolAxis).normalized();
                        p.orientation = Quat::fromMat4(
                            workCoordinate * p.orientation.toMat4());
                        appendMotion(p, seg.motionType, seg.feedRate, -1);
                    }
                }
            },
            seg.geometry);
    }

    program.estimatedTime = path.estimatedTime;
    return program;
}

std::string postProcessThreeAxis(const Toolpath& path, const PostContext& context,
                                 const PostOptions& options) {
    ThreeAxisKinematics solver(context.machine.axes.empty()
                                   ? MachineDefinition::threeAxisMill()
                                   : context.machine);
    const auto program = buildMachineMotionProgram(path, solver, Mat4::identity(), {},
                                                   /*spindleSpeed=*/0.0);
    GenericFanucPost post(options);
    return post.generate(program, context);
}

} // namespace camx::cam
