#include "Sim/Machine/kinematics.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

namespace camx::sim {

namespace {

constexpr double kDegToRad = kPi / 180.0;
constexpr double kDirTolerance = 1e-6;

// 沿 parent 链求深度(根为 0);带环保护,非法定义时返回已走过的步数。
int depthOf(const MachineDefinition& def, int index) {
    const int n = static_cast<int>(def.components.size());
    int depth = 0;
    int cur = index;
    int guard = 0;
    while (cur >= 0 && cur < n && guard++ <= n) {
        cur = def.components[static_cast<std::size_t>(cur)].parent;
        if (cur >= 0 && cur < n) ++depth;
    }
    return depth;
}

// 同类型多个部件时取根链最深者(同深度取文档序首个)。
int findDeepestOfType(const MachineDefinition& def, MachineComponentType type) {
    const int n = static_cast<int>(def.components.size());
    int best = -1;
    int bestDepth = -1;
    for (int i = 0; i < n; ++i) {
        if (def.components[static_cast<std::size_t>(i)].type != type) continue;
        const int d = depthOf(def, i);
        if (d > bestDepth) {
            best = i;
            bestDepth = d;
        }
    }
    return best;
}

// 刀具链末端:Spindle -> Tool -> 最后一个部件。
int findToolEnd(const MachineDefinition& def) {
    int i = findDeepestOfType(def, MachineComponentType::Spindle);
    if (i < 0) i = findDeepestOfType(def, MachineComponentType::Tool);
    if (i < 0 && !def.components.empty()) {
        i = static_cast<int>(def.components.size()) - 1;
    }
    return i;
}

// 沿 parent 链标记 root -> end 上的所有部件。
void markAncestorChain(const MachineDefinition& def, int end, std::vector<char>& mark) {
    const int n = static_cast<int>(def.components.size());
    int cur = end;
    int guard = 0;
    while (cur >= 0 && cur < n && guard++ <= n) {
        if (mark[static_cast<std::size_t>(cur)]) break;
        mark[static_cast<std::size_t>(cur)] = 1;
        cur = def.components[static_cast<std::size_t>(cur)].parent;
    }
}

} // namespace

double& AxisValues::operator[](AxisRegister r) {
    switch (r) {
        case AxisRegister::X: return x;
        case AxisRegister::Y: return y;
        case AxisRegister::Z: return z;
        case AxisRegister::A: return a;
        case AxisRegister::B: return b;
        case AxisRegister::C: return c;
        case AxisRegister::None: break;
    }
    static thread_local double unused = 0.0;
    return unused;
}

double AxisValues::operator[](AxisRegister r) const {
    switch (r) {
        case AxisRegister::X: return x;
        case AxisRegister::Y: return y;
        case AxisRegister::Z: return z;
        case AxisRegister::A: return a;
        case AxisRegister::B: return b;
        case AxisRegister::C: return c;
        case AxisRegister::None: break;
    }
    return 0.0;
}

AxisValues initialAxisValues(const MachineDefinition& def) {
    AxisValues values;
    const AxisRegister regs[] = {AxisRegister::X, AxisRegister::Y, AxisRegister::Z,
                                 AxisRegister::A, AxisRegister::B, AxisRegister::C};
    for (AxisRegister r : regs) {
        const int i = def.findByRegister(r);
        if (i >= 0) values[r] = def.components[static_cast<std::size_t>(i)].link.initValue;
    }
    return values;
}

Mat4 rotationFromIJK(const Vec3& deg) {
    // R = Rz(K) * Ry(J) * Rx(I);Hamilton 积 q1*q2 表示先 q2 再 q1。
    const Quat qx = Quat::fromAxisAngle(Vec3{1, 0, 0}, deg.x * kDegToRad);
    const Quat qy = Quat::fromAxisAngle(Vec3{0, 1, 0}, deg.y * kDegToRad);
    const Quat qz = Quat::fromAxisAngle(Vec3{0, 0, 1}, deg.z * kDegToRad);
    return (qz * qy * qx).toMat4();
}

Mat4 KinematicsState::worldToWorkpiece() const {
    return workpieceWorld.inverseRigid();
}

KinematicsState evaluateKinematics(const MachineDefinition& def, const AxisValues& axes,
                                   const KinematicsOptions& opts) {
    KinematicsState state;
    const int n = static_cast<int>(def.components.size());
    state.componentWorld.assign(static_cast<std::size_t>(n), Mat4::identity());

    if (n == 0) {
        state.toolFrame = Mat4::identity();
        state.toolAxis = Vec3{0, 0, 1};
        state.toolTip = Vec3{0, 0, -opts.toolLength};
        state.workpieceWorld = Mat4::translation(opts.workpieceOffset);
        return state;
    }

    // 递归/记忆化按 parent 求世界矩阵,兼容 components 的任意文档序。
    std::vector<char> visit(static_cast<std::size_t>(n), 0); // 0 未访问 / 1 访问中 / 2 完成
    std::function<Mat4(int)> worldOf = [&](int i) -> Mat4 {
        if (visit[static_cast<std::size_t>(i)] == 2) {
            return state.componentWorld[static_cast<std::size_t>(i)];
        }
        if (visit[static_cast<std::size_t>(i)] == 1) {
            // 成环(validateMachine 应已拒绝):退化为单位阵。
            return Mat4::identity();
        }
        visit[static_cast<std::size_t>(i)] = 1;
        const MachineComponent& comp = def.components[static_cast<std::size_t>(i)];

        Mat4 parentWorld = Mat4::identity();
        if (comp.parent >= 0 && comp.parent < n && comp.parent != i) {
            parentWorld = worldOf(comp.parent);
        }

        Mat4 local = Mat4::translation(comp.position) * rotationFromIJK(comp.rotationDeg);

        const AxisRegister reg = comp.link.reg;
        if (reg != AxisRegister::None) {
            const double q = axes[reg];
            if (isRotaryRegister(reg)) {
                const Vec3 axis = comp.link.axisDir.normalized();
                if (axis.lengthSq() > 1e-12) {
                    local = local * Quat::fromAxisAngle(axis, q * kDegToRad).toMat4();
                }
            } else {
                local = local * Mat4::translation(comp.link.axisDir * q);
            }
        }

        state.componentWorld[static_cast<std::size_t>(i)] = parentWorld * local;
        visit[static_cast<std::size_t>(i)] = 2;
        return state.componentWorld[static_cast<std::size_t>(i)];
    };

    for (int i = 0; i < n; ++i) worldOf(i);

    const int toolEnd = findToolEnd(def);
    state.toolFrame = state.componentWorld[static_cast<std::size_t>(toolEnd)];
    state.toolAxis = state.toolFrame.transformDirection(Vec3{0, 0, 1}).normalized();
    if (state.toolAxis.lengthSq() < 1e-12) state.toolAxis = Vec3{0, 0, 1};
    state.toolTip = state.toolFrame.transformPoint(Vec3{0, 0, -opts.toolLength});

    const int attach = def.findWorkpieceAttach();
    const Mat4 attachWorld = (attach >= 0 && attach < n)
                                 ? state.componentWorld[static_cast<std::size_t>(attach)]
                                 : Mat4::identity();
    state.workpieceWorld = attachWorld * Mat4::translation(opts.workpieceOffset);

    return state;
}

namespace {

bool isAlongAxis(const Vec3& dir, int axisIndex) {
    if (std::fabs(std::fabs(dir[axisIndex]) - 1.0) > kDirTolerance) return false;
    for (int j = 0; j < 3; ++j) {
        if (j == axisIndex) continue;
        if (std::fabs(dir[j]) > kDirTolerance) return false;
    }
    return true;
}

bool isStrictAncestor(const MachineDefinition& def, int ancestor, int node) {
    const int n = static_cast<int>(def.components.size());
    int cur = (node >= 0 && node < n)
                  ? def.components[static_cast<std::size_t>(node)].parent
                  : -1;
    int guard = 0;
    while (cur >= 0 && cur < n && guard++ <= n) {
        if (cur == ancestor) return true;
        cur = def.components[static_cast<std::size_t>(cur)].parent;
    }
    return false;
}

struct RotaryEntry {
    AxisRegister reg;
    Vec3 axisDir;
    int index;
};

} // namespace

MachineTopology classifyTopology(const MachineDefinition& def) {
    if (!validateMachine(def).ok()) return MachineTopology::Unsupported;
    if (def.machineType == "Lathe") return MachineTopology::Unsupported;

    const int n = static_cast<int>(def.components.size());
    if (n == 0) return MachineTopology::Unsupported;

    // 刀具侧链(根 -> Spindle/Tool)与工件侧链(根 -> attach)分别收集寄存器。
    const int toolEnd = findToolEnd(def);
    if (toolEnd < 0) return MachineTopology::Unsupported;
    const int attach = def.findWorkpieceAttach();
    if (attach < 0) return MachineTopology::Unsupported;

    std::vector<char> onToolChain(static_cast<std::size_t>(n), 0);
    std::vector<char> onWorkChain(static_cast<std::size_t>(n), 0);
    markAncestorChain(def, toolEnd, onToolChain);
    markAncestorChain(def, attach, onWorkChain);

    bool seenReg[7] = {false, false, false, false, false, false, false};
    int linearMask = 0; // bit0=X, bit1=Y, bit2=Z
    std::vector<RotaryEntry> toolRotary;
    std::vector<RotaryEntry> workRotary;

    for (int i = 0; i < n; ++i) {
        const bool onTool = onToolChain[static_cast<std::size_t>(i)] != 0;
        const bool onWork = onWorkChain[static_cast<std::size_t>(i)] != 0;
        if (!onTool && !onWork) continue;

        const AxisRegister reg = def.components[static_cast<std::size_t>(i)].link.reg;
        if (reg == AxisRegister::None) continue;

        const int key = static_cast<int>(reg);
        if (seenReg[key]) return MachineTopology::Unsupported; // 寄存器重复
        seenReg[key] = true;

        switch (reg) {
            case AxisRegister::X: linearMask |= 1; break;
            case AxisRegister::Y: linearMask |= 2; break;
            case AxisRegister::Z: linearMask |= 4; break;
            default: break;
        }
        if (isRotaryRegister(reg)) {
            const RotaryEntry entry{reg, def.components[static_cast<std::size_t>(i)].link.axisDir, i};
            if (onTool) toolRotary.push_back(entry);
            if (onWork) workRotary.push_back(entry);
        }
    }

    // 线性轴集合必须恰好为 {X, Y, Z}(可分布在两侧)。
    if (linearMask != 7) return MachineTopology::Unsupported;

    // 只有 X/Y/Z 线性轴。
    if (toolRotary.empty() && workRotary.empty()) return MachineTopology::Xyz;

    // 工件侧单个 C(绕 Z 轴),无刀具侧旋转轴。
    if (toolRotary.empty() && workRotary.size() == 1 &&
        workRotary[0].reg == AxisRegister::C && isAlongAxis(workRotary[0].axisDir, 2)) {
        return MachineTopology::XyzC;
    }

    // 工件侧 A(绕 X 轴)且其下挂 C,无刀具侧旋转轴。
    if (toolRotary.empty() && workRotary.size() == 2) {
        const RotaryEntry* a = nullptr;
        const RotaryEntry* c = nullptr;
        for (const RotaryEntry& e : workRotary) {
            if (e.reg == AxisRegister::A) a = &e;
            if (e.reg == AxisRegister::C) c = &e;
        }
        if (a && c && isAlongAxis(a->axisDir, 0) &&
            isStrictAncestor(def, a->index, c->index)) {
            return MachineTopology::XyzAC;
        }
    }

    // 刀具侧 B(绕 Y 轴) + 工件侧 C。
    if (workRotary.size() == 1 && workRotary[0].reg == AxisRegister::C &&
        toolRotary.size() == 1 && toolRotary[0].reg == AxisRegister::B &&
        isAlongAxis(toolRotary[0].axisDir, 1)) {
        return MachineTopology::XyzBC;
    }

    return MachineTopology::Unsupported;
}

std::string toString(MachineTopology t) {
    switch (t) {
        case MachineTopology::Xyz: return "Xyz";
        case MachineTopology::XyzC: return "XyzC";
        case MachineTopology::XyzAC: return "XyzAC";
        case MachineTopology::XyzBC: return "XyzBC";
        case MachineTopology::Unsupported: return "Unsupported";
    }
    return "Unsupported";
}

} // namespace camx::sim
