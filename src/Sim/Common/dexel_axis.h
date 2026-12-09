#pragma once

// Dexel 采样方向与区间端类型(技术方案 §3.2、§9.2)。

#include <cstdint>

namespace camx::sim {

// 三个正交 Dexel 采样方向。
//   X-Dexel:YZ 平面网格,沿 +X 方向记录深度;
//   Y-Dexel:XZ 平面网格,沿 +Y 方向记录深度;
//   Z-Dexel:XY 平面网格,沿 +Z 方向记录深度。
enum class DexelAxis : std::uint8_t { X = 0, Y = 1, Z = 2 };

// 区间端点类型:进入深度(Begin) / 离开深度(End)。表面重建(Phase 4)使用。
enum class IntervalSide : std::uint8_t { Begin = 0, End = 1 };

// 三个采样方向,便于遍历。
inline constexpr DexelAxis kAllAxes[3] = {DexelAxis::X, DexelAxis::Y, DexelAxis::Z};

inline const char* axisName(DexelAxis a) {
    switch (a) {
        case DexelAxis::X: return "X";
        case DexelAxis::Y: return "Y";
        case DexelAxis::Z: return "Z";
    }
    return "?";
}

} // namespace camx::sim
