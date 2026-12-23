#pragma once

// 仿真数据模型选择规则：
//   - 三轴（刀轴恒 +Z，无旋转轴）：Z-MAP 高度场，每个 XY 节点只存材料顶面 Z；
//   - 四轴、3+2（固定倾斜刀轴）、五轴联动：Tri-Dexel 三向 Dexel，支持任意刀轴姿态、
//     倒扣与多材料区间。
//
// 新增机床/刀路场景必须通过本映射选择引擎，不得把多轴运动送入 Z-MAP。

namespace camx::sim {

enum class MachiningMode {
    ThreeAxis,      // X/Y/Z 三轴，刀轴 +Z
    FourAxis,       // 三轴 + 一个旋转轴
    ThreePlusTwo,   // 3+2 定位（空间倾斜固定刀轴）
    FiveAxisLinked, // 五轴联动
};

enum class SimulationModelKind {
    ZMap,
    TriDexel,
};

inline SimulationModelKind simulationModelFor(MachiningMode mode) {
    return mode == MachiningMode::ThreeAxis ? SimulationModelKind::ZMap
                                            : SimulationModelKind::TriDexel;
}

inline const char* simulationModelName(SimulationModelKind kind) {
    return kind == SimulationModelKind::ZMap ? "Z-MAP" : "Tri-Dexel";
}

} // namespace camx::sim
