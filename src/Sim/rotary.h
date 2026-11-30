#pragma once

// 旋转轴角度 → 刀轴方向(I,J,K)换算(D2)。
// 五轴机床常用 A/B/C 旋转轴表达刀轴姿态;几何仿真内核只关心「刀尖 + 单位刀轴方向」,
// 故提供此换算把 A/B/C 转成 Posture.direction。注意:这里只做**姿态**(方向)换算,
// 不含 RTCP 刀尖跟随 / 转台支点偏移(那是机床运动学,留待后续)。
//
// 约定(右手系,角度单位弧度):
//   初始刀轴 = +Z;
//   先绕 X 轴旋转 A,再绕 Y 轴旋转 B,最后绕 Z 轴旋转 C。
// 该约定下:B=+90° → +X;A=+90° → -Y;C 不改变 +Z 轴本身(绕自身轴)。
// Qt-free / 无 OCCT / 无 OpenVDB。

#include "Sim/sim_types.h"

#include <cmath>

namespace camx::sim {

namespace detail {

// 右手旋转:绕 X 轴
inline Vec3 rotateX(const Vec3& v, double a) {
    const double c = std::cos(a), s = std::sin(a);
    return {v.x, v.y * c - v.z * s, v.y * s + v.z * c};
}

// 右手旋转:绕 Y 轴
inline Vec3 rotateY(const Vec3& v, double a) {
    const double c = std::cos(a), s = std::sin(a);
    return {v.x * c + v.z * s, v.y, -v.x * s + v.z * c};
}

// 右手旋转:绕 Z 轴
inline Vec3 rotateZ(const Vec3& v, double a) {
    const double c = std::cos(a), s = std::sin(a);
    return {v.x * c - v.y * s, v.x * s + v.y * c, v.z};
}

} // namespace detail

// A/B/C 旋转轴(弧度)→ 刀轴单位方向(I,J,K)。
inline Vec3 rotaryToDirection(double a, double b, double c) {
    Vec3 d{0.0, 0.0, 1.0};
    d = detail::rotateX(d, a);
    d = detail::rotateY(d, b);
    d = detail::rotateZ(d, c);
    return d.normalized();
}

} // namespace camx::sim
