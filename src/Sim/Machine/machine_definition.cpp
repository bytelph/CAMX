#include "Sim/Machine/machine_definition.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

namespace camx::sim {

namespace {

constexpr double kLimitSentinelThreshold = 1e6;

std::string trim(const std::string& s) {
    std::size_t a = 0;
    std::size_t b = s.size();
    while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

std::string toLower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return s;
}

MachineComponent makeComponent(const char* name, MachineComponentType type, int parent) {
    MachineComponent c;
    c.name = name;
    c.type = type;
    c.parent = parent;
    return c;
}

MachineComponent makeAxis(const char* name, MachineComponentType type, int parent,
                          const char* axis, AxisRegister reg) {
    MachineComponent c = makeComponent(name, type, parent);
    parseAxisLink(axis, axisRegisterName(reg), c.link);
    return c;
}

void setWorkpieceParent(MachineDefinition& d, int parentIndex) {
    for (auto& c : d.components) {
        if (c.type == MachineComponentType::Attach) {
            c.parent = parentIndex;
        }
    }
}

} // namespace

bool AxisLink::finiteLimits() const {
    // 非 ±1e7 级别默认视为无限位:任一限位不是哨兵值即认为配置了有限限位。
    return std::fabs(minValue) < kLimitSentinelThreshold ||
           std::fabs(maxValue) < kLimitSentinelThreshold;
}

bool MachineValidation::hasErrors() const {
    for (const auto& issue : issues) {
        if (issue.isError) return true;
    }
    return false;
}

bool MachineValidation::ok() const {
    return !hasErrors();
}

int MachineDefinition::findByRegister(AxisRegister r) const {
    if (r == AxisRegister::None) return -1;
    for (std::size_t i = 0; i < components.size(); ++i) {
        if (components[i].link.reg == r) return static_cast<int>(i);
    }
    return -1;
}

int MachineDefinition::findWorkpieceAttach() const {
    if (components.empty()) return -1;
    for (std::size_t i = 0; i < components.size(); ++i) {
        if (components[i].type == MachineComponentType::Attach) {
            return static_cast<int>(i);
        }
    }

    // 否则取转台链末端:不作为任何其他旋转轴祖先的旋转轴。
    const int n = static_cast<int>(components.size());
    auto isAncestorOf = [&](int ancestor, int node) {
        int cur = node;
        int guard = 0;
        while (cur >= 0 && cur < n && guard++ <= n) {
            if (cur == ancestor) return true;
            cur = components[cur].parent;
        }
        return false;
    };
    int best = -1;
    for (int i = 0; i < n; ++i) {
        if (components[i].type != MachineComponentType::Rotary) continue;
        bool hasRotaryDescendant = false;
        for (int j = 0; j < n; ++j) {
            if (j == i || components[j].type != MachineComponentType::Rotary) continue;
            if (isAncestorOf(i, j)) {
                hasRotaryDescendant = true;
                break;
            }
        }
        if (!hasRotaryDescendant) best = i;
    }
    if (best >= 0) return best;

    // 否则根部件。
    for (int i = 0; i < n; ++i) {
        if (components[i].parent == -1) return i;
    }
    return 0;
}

MachineDefinition MachineDefinition::presetXyz() {
    MachineDefinition d;
    d.name = "PresetXYZ";
    d.machineType = "Mill";

    // 0: Base
    d.components.push_back(makeComponent("Base", MachineComponentType::Base, -1));
    // 1..3: X -> Y -> Z
    d.components.push_back(
        makeAxis("X", MachineComponentType::Linear, 0, "+X", AxisRegister::X));
    d.components.push_back(
        makeAxis("Y", MachineComponentType::Linear, 1, "+Y", AxisRegister::Y));
    d.components.push_back(
        makeAxis("Z", MachineComponentType::Linear, 2, "+Z", AxisRegister::Z));
    // 4..5: Spindle(position {0,0,100}) -> Tool
    {
        MachineComponent spindle = makeComponent("Spindle", MachineComponentType::Spindle, 3);
        spindle.position = Vec3{0, 0, 100};
        d.components.push_back(spindle);
    }
    d.components.push_back(makeComponent("Tool", MachineComponentType::Tool, 4));
    // 6: Workpiece(attach) 挂在 Base
    d.components.push_back(makeComponent("Workpiece", MachineComponentType::Attach, 0));
    return d;
}

MachineDefinition MachineDefinition::presetXyzC() {
    MachineDefinition d = presetXyz();
    d.name = "PresetXYZC";

    // 追加 C 旋转轴(parent Base),Workpiece 父改为 C。
    const int ci = static_cast<int>(d.components.size());
    d.components.push_back(makeAxis("C", MachineComponentType::Rotary, 0, "+Z", AxisRegister::C));
    setWorkpieceParent(d, ci);
    return d;
}

MachineDefinition MachineDefinition::presetXyzAC() {
    MachineDefinition d = presetXyz();
    d.name = "PresetXYZAC";

    // A(parent Base) -> C(parent A),Workpiece 父改为 C。
    const int ai = static_cast<int>(d.components.size());
    d.components.push_back(makeAxis("A", MachineComponentType::Rotary, 0, "+X", AxisRegister::A));
    const int ci = static_cast<int>(d.components.size());
    d.components.push_back(
        makeAxis("C", MachineComponentType::Rotary, ai, "+Z", AxisRegister::C));
    setWorkpieceParent(d, ci);
    return d;
}

MachineDefinition MachineDefinition::presetXyzBC() {
    MachineDefinition d = presetXyz();
    d.name = "PresetXYZBC";

    // Z 下改挂 B(rotary reg B axisDir +Y),Spindle(position {0,0,100}) 父改为 B;
    // 工件侧 Base 下挂 C(rotary reg C axisDir +Z) -> Workpiece。
    const int zi = d.findByRegister(AxisRegister::Z);
    const int bi = static_cast<int>(d.components.size());
    d.components.push_back(makeAxis("B", MachineComponentType::Rotary, zi, "+Y", AxisRegister::B));
    for (auto& c : d.components) {
        if (c.type == MachineComponentType::Spindle) c.parent = bi;
    }
    const int ci = static_cast<int>(d.components.size());
    d.components.push_back(makeAxis("C", MachineComponentType::Rotary, 0, "+Z", AxisRegister::C));
    setWorkpieceParent(d, ci);
    return d;
}

MachineValidation validateMachine(const MachineDefinition& def) {
    MachineValidation v;
    auto addError = [&](const std::string& msg) {
        v.issues.push_back({true, msg});
    };
    auto addWarning = [&](const std::string& msg) {
        v.issues.push_back({false, msg});
    };

    const int n = static_cast<int>(def.components.size());
    if (n == 0) {
        addError("机床没有任何部件");
        return v;
    }

    // 根数量必须为 1。
    int rootCount = 0;
    for (int i = 0; i < n; ++i) {
        if (def.components[i].parent == -1) ++rootCount;
    }
    if (rootCount != 1) {
        addError("机床根部件数量必须为 1，实际为 " + std::to_string(rootCount));
    }

    // parent 合法性。
    for (int i = 0; i < n; ++i) {
        const int p = def.components[i].parent;
        if (p == -1) continue;
        if (p < -1 || p >= n) {
            addError("部件 \"" + def.components[i].name + "\" 的父部件下标非法: " +
                     std::to_string(p));
        } else if (p == i) {
            addError("部件 \"" + def.components[i].name + "\" 的父部件指向自身(成环)");
        }
    }

    // 环检测:沿 parent 链移动,遇到当前路径上的节点即为环。
    std::vector<int> state(static_cast<std::size_t>(n), 0);  // 0 未访问 / 1 当前路径 / 2 已完成
    for (int start = 0; start < n; ++start) {
        if (state[start] != 0) continue;
        std::vector<int> path;
        int cur = start;
        while (cur >= 0 && cur < n && state[cur] == 0 && def.components[cur].parent != cur) {
            state[cur] = 1;
            path.push_back(cur);
            cur = def.components[cur].parent;
        }
        if (cur >= 0 && cur < n && state[cur] == 1) {
            addError("部件父子关系存在环(涉及 \"" + def.components[cur].name + "\")");
        }
        for (int node : path) state[node] = 2;
    }

    // 轴类型与 Register 匹配 + 未知类型 warning。
    for (int i = 0; i < n; ++i) {
        const MachineComponent& c = def.components[i];
        const AxisRegister r = c.link.reg;
        if (c.type == MachineComponentType::Linear) {
            if (r != AxisRegister::None && r != AxisRegister::X &&
                r != AxisRegister::Y && r != AxisRegister::Z) {
                addError("线性轴部件 \"" + c.name +
                         "\" 的 Register 必须为 X/Y/Z/None，实际为 " +
                         axisRegisterName(r));
            }
        } else if (c.type == MachineComponentType::Rotary) {
            if (r != AxisRegister::None && !isRotaryRegister(r)) {
                addError("旋转轴部件 \"" + c.name +
                         "\" 的 Register 必须为 A/B/C/None，实际为 " +
                         axisRegisterName(r));
            }
        } else if (c.type == MachineComponentType::Other) {
            addWarning("部件 \"" + c.name + "\" 类型未知，按 Other 处理");
        }
    }

    // 重复 Register 仅 warning(车床双子系统的 X/Y/Z/C 重复属正常)。
    std::vector<AxisRegister> seen;
    for (int i = 0; i < n; ++i) {
        const AxisRegister r = def.components[i].link.reg;
        if (r == AxisRegister::None) continue;
        if (std::find(seen.begin(), seen.end(), r) != seen.end()) {
            addWarning("Register " + axisRegisterName(r) + " 重复(部件 \"" +
                       def.components[i].name + "\")");
        } else {
            seen.push_back(r);
        }
    }

    // 无 Attach 部件 warning。
    bool hasAttach = false;
    for (const auto& c : def.components) {
        if (c.type == MachineComponentType::Attach) {
            hasAttach = true;
            break;
        }
    }
    if (!hasAttach) {
        addWarning("机床没有 Attach 类型部件，将使用转台链末端或根作为工件装夹系");
    }

    return v;
}

AxisRegister parseAxisRegister(const std::string& s) {
    const std::string t = trim(s);
    if (t == "X") return AxisRegister::X;
    if (t == "Y") return AxisRegister::Y;
    if (t == "Z") return AxisRegister::Z;
    if (t == "A") return AxisRegister::A;
    if (t == "B") return AxisRegister::B;
    if (t == "C") return AxisRegister::C;
    return AxisRegister::None;
}

std::string axisRegisterName(AxisRegister r) {
    switch (r) {
        case AxisRegister::X: return "X";
        case AxisRegister::Y: return "Y";
        case AxisRegister::Z: return "Z";
        case AxisRegister::A: return "A";
        case AxisRegister::B: return "B";
        case AxisRegister::C: return "C";
        case AxisRegister::None: return "None";
    }
    return "None";
}

bool isRotaryRegister(AxisRegister r) {
    return r == AxisRegister::A || r == AxisRegister::B || r == AxisRegister::C;
}

bool parseAxisLink(const std::string& axis, const std::string& registerName,
                   AxisLink& out, std::string* error) {
    const std::string a = trim(axis);
    int sign = 1;
    std::size_t i = 0;
    if (i < a.size() && (a[i] == '+' || a[i] == '-')) {
        sign = (a[i] == '-') ? -1 : 1;
        ++i;
    }
    if (i + 1 != a.size()) {
        if (error) *error = "非法轴方向: '" + axis + "'";
        return false;
    }
    Vec3 base;
    const char letter = a[i];
    switch (letter) {
        case 'X': base = Vec3{1, 0, 0}; break;
        case 'Y': base = Vec3{0, 1, 0}; break;
        case 'Z': base = Vec3{0, 0, 1}; break;
        default:
            if (error) *error = "非法轴方向: '" + axis + "'";
            return false;
    }

    AxisLink tmp;
    tmp.axisLetter = letter;
    tmp.axisSign = sign;
    tmp.axisDir = base * static_cast<double>(sign);
    tmp.reg = parseAxisRegister(registerName);
    out = tmp;
    if (error) error->clear();
    return true;
}

MachineComponentType parseComponentType(const std::string& qmchType) {
    const std::string t = toLower(trim(qmchType));
    if (t == "base") return MachineComponentType::Base;
    if (t == "linear") return MachineComponentType::Linear;
    if (t == "rotary") return MachineComponentType::Rotary;
    if (t == "spindle") return MachineComponentType::Spindle;
    if (t == "tool") return MachineComponentType::Tool;
    if (t == "workpiece") return MachineComponentType::Workpiece;
    if (t == "attach") return MachineComponentType::Attach;
    if (t == "gang_tooling_post" || t == "gang_tool_post") {
        return MachineComponentType::GangToolPost;
    }
    if (t == "enclosure") return MachineComponentType::Enclosure;
    if (t == "door") return MachineComponentType::Door;
    return MachineComponentType::Other;
}

} // namespace camx::sim
