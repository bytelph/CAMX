#pragma once

// CAM 内核单位规范（方案 §4.2）：
//   长度 mm、角度 rad、进给 mm/min、转速 rpm、时间 min（刀路估算用）。
// 所有策略与 CL 数据内部只使用这些基准单位；UI 层负责显示/输入换算。

namespace camx::cam {

inline constexpr double kMillimeter = 1.0;
inline constexpr double kMeter = 1000.0;
inline constexpr double kInch = 25.4;

inline constexpr double mmToInch(double mm) { return mm / kInch; }
inline constexpr double inchToMm(double inch) { return inch * kInch; }
inline constexpr double meterToMm(double m) { return m * kMeter; }
inline constexpr double mmToMeter(double mm) { return mm / kMeter; }

inline constexpr double rpmToRadPerSec(double rpm) { return rpm * kTwoPi / 60.0; }
inline constexpr double radPerSecToRpm(double rps) { return rps * 60.0 / kTwoPi; }

// 线速度（m/min）与转速（rpm）、直径（mm）的关系：vc = pi * D * n / 1000。
inline constexpr double cuttingSpeedToRpm(double speedMPerMin, double diameterMm) {
    return diameterMm > 1e-9 ? speedMPerMin * 1000.0 / (kPi * diameterMm) : 0.0;
}
inline constexpr double rpmToCuttingSpeed(double rpm, double diameterMm) {
    return kPi * diameterMm * rpm / 1000.0;
}

// 每齿进给：fz = f / (n * z)。
inline constexpr double feedPerTooth(double feedMmPerMin, double rpm, int flutes) {
    return (rpm > 1e-9 && flutes > 0) ? feedMmPerMin / (rpm * static_cast<double>(flutes)) : 0.0;
}

} // namespace camx::cam
