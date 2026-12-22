#include "Sim/Machine/machine_ik.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace camx::sim {

namespace {

constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

// 奇异判定阈值:目标刀轴在 XY 平面的投影长度小于此值,视为与 C 转台轴平行。
constexpr double kSingularTol = 1e-9;
constexpr double kTipPositionTol = 1e-5;  // mm
constexpr double kToolAxisTol = 1e-7;     // 单位方向

bool isFiniteVec(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool allFinite(const AxisValues& a) {
    return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z) &&
           std::isfinite(a.a) && std::isfinite(a.b) && std::isfinite(a.c);
}

// 归一化角度到 (-180, 180]。
double normalizeDeg(double deg) {
    double d = std::fmod(deg, 360.0);
    if (d <= -180.0) d += 360.0;
    if (d > 180.0) d -= 360.0;
    return d;
}

Vec3 rotateAround(const Vec3& axis, double deg, const Vec3& v) {
    const Vec3 u = axis.normalized();
    return Quat::fromAxisAngle(u, deg * kDegToRad).rotate(v);
}

double square(double v) { return v * v; }

// F(axes) = workpieceWorld(axes) * targetTipWp - toolTip(axes)(世界坐标)。
Vec3 residual(const MachineDefinition& def, const AxisValues& axes, const Vec3& targetTipWp,
              const KinematicsOptions& ko) {
    const KinematicsState s = evaluateKinematics(def, axes, ko);
    return s.workpieceWorld.transformPoint(targetTipWp) - s.toolTip;
}

// 线性轴求解:旋转轴已定时 F 对配置的线性寄存器仿射,用数值差分精确求系数。
// 旋转轴取值来自 axes,结果写入 axes 的 X/Y/Z。
bool solveLinearAxes(const MachineDefinition& def, AxisValues& axes, const Vec3& targetTipWp,
                     const KinematicsOptions& ko) {
    AxisValues base = axes;
    base.x = 0.0;
    base.y = 0.0;
    base.z = 0.0;

    const Vec3 F0 = residual(def, base, targetTipWp, ko);
    if (!isFiniteVec(F0)) return false;

    const AxisRegister regs[3] = {AxisRegister::X, AxisRegister::Y, AxisRegister::Z};
    Vec3 d[3];
    int active[3] = {-1, -1, -1};
    int activeCount = 0;
    for (int i = 0; i < 3; ++i) {
        if (def.findByRegister(regs[i]) < 0) {
            d[i] = Vec3{};
            continue;
        }
        AxisValues probe = base;
        probe[regs[i]] = 1.0;
        const Vec3 F1 = residual(def, probe, targetTipWp, ko);
        if (!isFiniteVec(F1)) return false;
        d[i] = F1 - F0;
        active[activeCount++] = i;
    }

    const Vec3 rhs = -F0;
    double q[3] = {0.0, 0.0, 0.0};
    if (activeCount == 3) {
        const Vec3& dx = d[0];
        const Vec3& dy = d[1];
        const Vec3& dz = d[2];
        const double det = dx.dot(dy.cross(dz));
        if (!(std::fabs(det) > 1e-12)) return false;
        q[0] = rhs.dot(dy.cross(dz)) / det;
        q[1] = dx.dot(rhs.cross(dz)) / det;
        q[2] = dx.dot(dy.cross(rhs)) / det;
    } else if (activeCount > 0) {
        // 缺轴退化:对已配置列做最小二乘(正规方程)。
        const int k = activeCount;
        double ata[3][3] = {{0.0}};
        double atb[3] = {0.0, 0.0, 0.0};
        for (int r = 0; r < k; ++r) {
            for (int c = 0; c < k; ++c) {
                ata[r][c] = d[active[r]].dot(d[active[c]]);
            }
            atb[r] = d[active[r]].dot(rhs);
        }
        // 高斯消元(部分主元)。
        bool singular = false;
        for (int col = 0; col < k; ++col) {
            int pivot = col;
            for (int r = col + 1; r < k; ++r) {
                if (std::fabs(ata[r][col]) > std::fabs(ata[pivot][col])) pivot = r;
            }
            if (!(std::fabs(ata[pivot][col]) > 1e-12)) {
                singular = true;
                break;
            }
            if (pivot != col) {
                for (int c = 0; c < k; ++c) std::swap(ata[col][c], ata[pivot][c]);
                std::swap(atb[col], atb[pivot]);
            }
            for (int r = col + 1; r < k; ++r) {
                const double f = ata[r][col] / ata[col][col];
                for (int c = col; c < k; ++c) ata[r][c] -= f * ata[col][c];
                atb[r] -= f * atb[col];
            }
        }
        if (singular) return false;
        double sol[3] = {0.0, 0.0, 0.0};
        for (int r = k - 1; r >= 0; --r) {
            double sum = atb[r];
            for (int c = r + 1; c < k; ++c) sum -= ata[r][c] * sol[c];
            sol[r] = sum / ata[r][r];
        }
        for (int r = 0; r < k; ++r) q[active[r]] = sol[r];
    }

    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(q[i])) return false;
        axes[regs[i]] = q[i];
    }
    return allFinite(axes);
}

bool axisInLimits(const MachineDefinition& def, const AxisValues& axes) {
    const AxisRegister regs[6] = {AxisRegister::X, AxisRegister::Y, AxisRegister::Z,
                                  AxisRegister::A, AxisRegister::B, AxisRegister::C};
    for (AxisRegister r : regs) {
        const int i = def.findByRegister(r);
        if (i < 0) continue;
        const AxisLink& link = def.components[static_cast<std::size_t>(i)].link;
        if (!link.finiteLimits()) continue;
        const double v = axes[r];
        if (v < link.minValue || v > link.maxValue) return false;
    }
    return true;
}

// FK 正向验证:tipWp 误差 < 1e-5 mm,toolAxisWp 误差 < 1e-7。
bool validPose(const MachineDefinition& def, const AxisValues& axes, const Vec3& targetTip,
               const Vec3& targetAxis, const KinematicsOptions& ko) {
    const KinematicsState s = evaluateKinematics(def, axes, ko);
    const Mat4 w2wp = s.worldToWorkpiece();
    const Vec3 tipWp = w2wp.transformPoint(s.toolTip);
    if (!isFiniteVec(tipWp)) return false;
    if (!((tipWp - targetTip).length() <= kTipPositionTol)) return false;
    Vec3 axisWp = w2wp.transformDirection(s.toolAxis);
    const double len = axisWp.length();
    if (!(len > 1e-12)) return false;
    axisWp = axisWp / len;
    if (!isFiniteVec(axisWp)) return false;
    if (!((axisWp - targetAxis).length() <= kToolAxisTol)) return false;
    return true;
}

struct RotaryCandidate {
    double a = 0.0;
    double b = 0.0;
    double c = 0.0;
    bool singular = false;
    std::string singularWarning;
    AxisValues axes;
    bool inLimits = true;
    double cost = 0.0;
};

double cAxisSign(const MachineDefinition& def) {
    const int ic = def.findByRegister(AxisRegister::C);
    if (ic < 0) return 1.0;
    const Vec3 dir = def.components[static_cast<std::size_t>(ic)].link.axisDir.normalized();
    return dir.z < 0.0 ? -1.0 : 1.0;
}

// XYZ-AC:A 绕 X、C 绕 Z。标准约定 W_wp 旋转 = Rx(signA*A) * Rz(signC*C),
// 分量方程 Rx(alpha) * Rz(gamma) * v = a,其中 alpha = signA*A, gamma = signC*C。
std::vector<RotaryCandidate> solveAcAngles(const MachineDefinition& def,
                                           const WorkpiecePose& pose, const Vec3& targetAxis,
                                           const Vec3& aToolMachine, const SolveOptions& opts) {
    std::vector<RotaryCandidate> out;
    const Vec3 v = targetAxis;
    const Vec3 a = aToolMachine.normalized();
    if (!isFiniteVec(v) || !isFiniteVec(a)) return out;

    double signA = 1.0;
    const int ia = def.findByRegister(AxisRegister::A);
    if (ia >= 0) {
        const Vec3 dir =
            def.components[static_cast<std::size_t>(ia)].link.axisDir.normalized();
        if (dir.x < 0.0) signA = -1.0;
    }
    const double signC = cAxisSign(def);

    const double r = std::hypot(v.x, v.y);
    if (r < kSingularTol) {
        // 刀轴与 C 转台轴平行(A≈0):C 无法由刀轴确定,保持 hint/previous。
        if (std::fabs(a.x) > 1e-7) return out;
        const double cDeg = normalizeDeg(pose.hasHint ? pose.rotationHint.c : opts.previous.c);
        const double gamma = signC * cDeg * kDegToRad;
        const Vec3 u = Quat::fromAxisAngle(Vec3{0, 0, 1}, gamma).rotate(v);
        const double sinAl = a.z * u.y - a.y * u.z;
        const double cosAl = a.y * u.y + a.z * u.z;
        if (!(std::hypot(sinAl, cosAl) > 1e-9)) return out;
        const double alpha = std::atan2(sinAl, cosAl);
        RotaryCandidate cand;
        cand.a = normalizeDeg(signA * alpha * kRadToDeg);
        cand.c = cDeg;
        cand.singular = true;
        cand.singularWarning = "奇异：刀轴与 C 转台轴平行（A≈0），C 角由提示/历史值保持";
        out.push_back(cand);
        return out;
    }

    const double phi = std::atan2(v.y, v.x);
    double q = a.x / r;
    if (q > 1.0 + 1e-12 || q < -1.0 - 1e-12) return out;
    q = std::max(-1.0, std::min(1.0, q));
    const double ac = std::acos(q);

    for (int branch = 0; branch < 2; ++branch) {
        const double gamma = -phi + (branch == 0 ? ac : -ac);
        const Vec3 u = Quat::fromAxisAngle(Vec3{0, 0, 1}, gamma).rotate(v);
        if (!((std::fabs(u.x - a.x)) <= 1e-7)) continue;
        const double sinAl = a.z * u.y - a.y * u.z;
        const double cosAl = a.y * u.y + a.z * u.z;
        if (!(std::hypot(sinAl, cosAl) > 1e-9)) continue;
        const double alpha = std::atan2(sinAl, cosAl);
        const Vec3 check = Quat::fromAxisAngle(Vec3{1, 0, 0}, alpha).rotate(u);
        if (!((check - a).length() <= 1e-7)) continue;

        RotaryCandidate cand;
        cand.a = normalizeDeg(signA * alpha * kRadToDeg);
        cand.c = normalizeDeg(signC * gamma * kRadToDeg);
        bool duplicate = false;
        for (const RotaryCandidate& existing : out) {
            if (std::fabs(normalizeDeg(existing.a - cand.a)) < 1e-6 &&
                std::fabs(normalizeDeg(existing.c - cand.c)) < 1e-6) {
                duplicate = true;
                break;
            }
        }
        if (!duplicate) out.push_back(cand);
    }
    return out;
}

// XYZ-BC:B 绕刀具链上的 Y 轴,C 绕工件链上的 Z 轴。
// 刀轴机床方向 u(B) = Rot(k, B) * a0(k 为 B 轴世界方向,a0 为零旋转轴刀轴)。
// 工件坐标:v = Rz(-gamma) * u(B),gamma = signC * C。
std::vector<RotaryCandidate> solveBcAngles(const MachineDefinition& def,
                                           const WorkpiecePose& pose, const Vec3& targetAxis,
                                           const Vec3& aToolMachine, const KinematicsOptions& ko,
                                           const SolveOptions& opts) {
    std::vector<RotaryCandidate> out;
    const Vec3 v = targetAxis;
    const Vec3 a = aToolMachine.normalized();
    if (!isFiniteVec(v) || !isFiniteVec(a)) return out;

    const int ib = def.findByRegister(AxisRegister::B);
    if (ib < 0) return out;
    const AxisValues zero;
    const KinematicsState s0 = evaluateKinematics(def, zero, ko);
    const Vec3 localAxis =
        def.components[static_cast<std::size_t>(ib)].link.axisDir.normalized();
    const Vec3 k =
        s0.componentWorld[static_cast<std::size_t>(ib)].transformDirection(localAxis).normalized();
    if (!(k.lengthSq() > 1e-12)) return out;
    const double signC = cAxisSign(def);

    // u(B).z = d + R*cos(B - delta)。
    const double kd = k.dot(a);
    const double d = k.z * kd;
    const double acoeff = a.z - d;
    const double ccoeff = k.cross(a).z;
    const double R = std::hypot(acoeff, ccoeff);

    std::vector<double> bCandidates;
    if (R < 1e-12) {
        if (std::fabs(v.z - d) > 1e-7) return out;
        const double bDeg =
            normalizeDeg(pose.hasHint ? pose.rotationHint.b : opts.previous.b);
        bCandidates.push_back(bDeg);
    } else {
        double q = (v.z - d) / R;
        if (q > 1.0 + 1e-9 || q < -1.0 - 1e-9) return out;
        q = std::max(-1.0, std::min(1.0, q));
        const double delta = std::atan2(ccoeff, acoeff);
        const double beta = std::acos(q);
        for (int branch = 0; branch < 2; ++branch) {
            const double bRad = delta + (branch == 0 ? beta : -beta);
            const double bDeg = normalizeDeg(bRad * kRadToDeg);
            bool duplicate = false;
            for (double existing : bCandidates) {
                if (std::fabs(normalizeDeg(existing - bDeg)) < 1e-9) {
                    duplicate = true;
                    break;
                }
            }
            if (!duplicate) bCandidates.push_back(bDeg);
        }
    }

    for (double bDeg : bCandidates) {
        const Vec3 u = rotateAround(k, bDeg, a);
        if (!((std::fabs(u.z - v.z)) <= 1e-7)) continue;
        RotaryCandidate cand;
        cand.b = bDeg;
        const double uxy = std::hypot(u.x, u.y);
        if (uxy < kSingularTol) {
            // 刀轴近竖直(B≈0):C 无法由刀轴确定,保持 hint/previous。
            if (!(std::hypot(v.x, v.y) <= 1e-7)) continue;
            cand.c = normalizeDeg(pose.hasHint ? pose.rotationHint.c : opts.previous.c);
            cand.singular = true;
            cand.singularWarning = "奇异：刀轴与 C 转台轴平行（B≈0），C 角由提示/历史值保持";
            out.push_back(cand);
            continue;
        }
        const double gamma = std::atan2(u.y, u.x) - std::atan2(v.y, v.x);
        cand.c = normalizeDeg(signC * gamma * kRadToDeg);
        out.push_back(cand);
    }
    return out;
}

} // namespace

void appendAxisLimitWarnings(const MachineDefinition& def, const AxisValues& axes,
                             std::vector<std::string>& warnings) {
    const AxisRegister regs[6] = {AxisRegister::X, AxisRegister::Y, AxisRegister::Z,
                                  AxisRegister::A, AxisRegister::B, AxisRegister::C};
    for (AxisRegister r : regs) {
        const int i = def.findByRegister(r);
        if (i < 0) continue;
        const AxisLink& link = def.components[static_cast<std::size_t>(i)].link;
        if (!link.finiteLimits()) continue;
        const double v = axes[r];
        if (v < link.minValue || v > link.maxValue) {
            warnings.push_back("轴 " + axisRegisterName(r) + " 超程: 当前值 " +
                               std::to_string(v) + " 不在限位 [" +
                               std::to_string(link.minValue) + ", " +
                               std::to_string(link.maxValue) + "] 内");
        }
    }
}

SolveResult solveLinearForTip(const MachineDefinition& def, const AxisValues& commandedRotary,
                              const Vec3& targetTipWp, const SolveOptions& opts) {
    SolveResult result;
    const MachineTopology topology = classifyTopology(def);
    if (topology == MachineTopology::Unsupported) {
        result.error = "不支持的机床拓扑";
        return result;
    }
    if (!isFiniteVec(targetTipWp)) {
        result.error = "逆解失败：目标位姿不可达";
        return result;
    }

    // 只取机床实际配置的旋转轴指令值(未配置的轴字段保持 0)。
    AxisValues axes;
    const AxisRegister rotaryRegs[3] = {AxisRegister::A, AxisRegister::B, AxisRegister::C};
    for (AxisRegister r : rotaryRegs) {
        if (def.findByRegister(r) >= 0) axes[r] = commandedRotary[r];
    }
    if (!allFinite(axes)) {
        result.error = "逆解失败：目标位姿不可达";
        return result;
    }

    KinematicsOptions ko;
    ko.toolLength = opts.toolLength;
    ko.workpieceOffset = opts.workpieceOffset;

    if (!solveLinearAxes(def, axes, targetTipWp, ko) || !allFinite(axes)) {
        result.error = "逆解失败：目标位姿不可达";
        return result;
    }

    const KinematicsState s = evaluateKinematics(def, axes, ko);
    const Vec3 tipWp = s.worldToWorkpiece().transformPoint(s.toolTip);
    if (!isFiniteVec(tipWp) ||
        !((tipWp - targetTipWp).length() <= kTipPositionTol)) {
        result.error = "逆解失败：目标位姿不可达";
        return result;
    }

    if (opts.checkLimits) appendAxisLimitWarnings(def, axes, result.warnings);
    result.axes = axes;
    result.ok = true;
    return result;
}

SolveResult solveRtcpBlock(const MachineDefinition& def, const AxisValues& commandedRotary,
                           const Vec3& targetTipWp, const SolveOptions& opts) {
    SolveResult result;
    const MachineTopology topology = classifyTopology(def);
    if (topology == MachineTopology::Unsupported) {
        result.error = "不支持的机床拓扑";
        return result;
    }
    if (topology != MachineTopology::XyzAC && topology != MachineTopology::XyzBC) {
        result.error = "拓扑不支持 RTCP: " + toString(topology);
        return result;
    }
    return solveLinearForTip(def, commandedRotary, targetTipWp, opts);
}

SolveResult solveWorkpiecePose(const MachineDefinition& def, const WorkpiecePose& pose,
                               const SolveOptions& opts) {
    SolveResult result;
    const MachineTopology topology = classifyTopology(def);
    if (topology == MachineTopology::Unsupported) {
        result.error = "不支持的机床拓扑";
        return result;
    }

    if (!isFiniteVec(pose.tip) || !isFiniteVec(pose.toolAxis)) {
        result.error = "逆解失败：目标位姿不可达";
        return result;
    }
    const double axisLenSq = pose.toolAxis.lengthSq();
    if (!(axisLenSq > 1e-12)) {
        result.error = "逆解失败：目标位姿不可达";
        return result;
    }
    const Vec3 targetAxis = pose.toolAxis.normalized();
    if (!isFiniteVec(targetAxis)) {
        result.error = "逆解失败：目标位姿不可达";
        return result;
    }

    KinematicsOptions ko;
    ko.toolLength = opts.toolLength;
    ko.workpieceOffset = opts.workpieceOffset;

    if (topology == MachineTopology::Xyz || topology == MachineTopology::XyzC) {
        if (targetAxis.dot(Vec3{0, 0, 1}) < 1.0 - 1e-9) {
            result.error = "该拓扑无法实现倾斜刀轴";
            return result;
        }
        AxisValues axes;
        if (topology == MachineTopology::XyzC) {
            axes.c = pose.hasHint ? pose.rotationHint.c : opts.previous.c;
        }
        if (!allFinite(axes) || !solveLinearAxes(def, axes, pose.tip, ko) ||
            !allFinite(axes)) {
            result.error = "逆解失败：目标位姿不可达";
            return result;
        }
        // 拓扑仅能实现竖直刀轴:验证 FK 刀轴为 (0,0,1) 及刀尖位置匹配。
        // (输入端已按 dot >= 1-1e-9 接受近竖直刀轴,此处不再以更严容差回拒。)
        if (!validPose(def, axes, pose.tip, Vec3{0, 0, 1}, ko)) {
            result.error = "逆解失败：目标位姿不可达";
            return result;
        }
        if (opts.checkLimits) appendAxisLimitWarnings(def, axes, result.warnings);
        result.axes = axes;
        result.ok = true;
        return result;
    }

    // XyzAC / XyzBC:零旋转轴 FK 得到机床刀轴基准方向。
    const AxisValues zeroAxes;
    const KinematicsState s0 = evaluateKinematics(def, zeroAxes, ko);
    const Vec3 aToolMachine = s0.toolAxis;

    std::vector<RotaryCandidate> candidates;
    if (topology == MachineTopology::XyzAC) {
        candidates = solveAcAngles(def, pose, targetAxis, aToolMachine, opts);
    } else {
        candidates = solveBcAngles(def, pose, targetAxis, aToolMachine, ko, opts);
    }

    std::vector<RotaryCandidate> valid;
    for (RotaryCandidate& cand : candidates) {
        AxisValues axes;
        if (topology == MachineTopology::XyzAC) {
            axes.a = cand.a;
            axes.c = cand.c;
        } else {
            axes.b = cand.b;
            axes.c = cand.c;
        }
        if (!allFinite(axes)) continue;
        if (!solveLinearAxes(def, axes, pose.tip, ko) || !allFinite(axes)) continue;
        if (!validPose(def, axes, pose.tip, targetAxis, ko)) continue;
        cand.axes = axes;
        cand.inLimits = axisInLimits(def, axes);
        cand.cost = (topology == MachineTopology::XyzAC)
                        ? square(normalizeDeg(cand.a - opts.previous.a)) +
                              square(normalizeDeg(cand.c - opts.previous.c))
                        : square(normalizeDeg(cand.b - opts.previous.b)) +
                              square(normalizeDeg(cand.c - opts.previous.c));
        valid.push_back(cand);
    }

    if (valid.empty()) {
        result.error = "逆解失败：目标位姿不可达";
        return result;
    }

    bool anyInLimits = false;
    for (const RotaryCandidate& cand : valid) {
        if (cand.inLimits) anyInLimits = true;
    }

    const RotaryCandidate* best = nullptr;
    for (const RotaryCandidate& cand : valid) {
        if (opts.checkLimits && anyInLimits && !cand.inLimits) continue;
        if (!best || cand.cost < best->cost) best = &cand;
    }
    if (!best) best = &valid.front();

    result.axes = best->axes;
    if (best->singular) result.warnings.push_back(best->singularWarning);
    if (opts.checkLimits) appendAxisLimitWarnings(def, result.axes, result.warnings);
    result.ok = true;
    return result;
}

} // namespace camx::sim
