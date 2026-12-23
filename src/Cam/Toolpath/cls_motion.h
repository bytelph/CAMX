#pragma once

// NX CLS（APT/CLData）刀路运动分类：
//   * CLS 用 PAINT/COLOR,<n> 标记每一段刀路的运动类型，颜色码是 NX 的事实标准；
//   * 本文件提供「颜色码 → MotionType」与「MotionType → 显示颜色」两个映射，
//     供 APT 解析器（apt_parser）与显示层共用。
// Qt/OCCT 无关，仅依赖 Cam/Core/cam_math.h 与 Toolpath/toolpath.h。

#include "Cam/Toolpath/toolpath.h"

namespace camx::cam {

// 显示用颜色（RGB 0..1），不引入 OCCT Quantity_Color / Qt QColor。
struct DisplayColor {
    double r = 0.0;
    double g = 0.0;
    double b = 0.0;
};

// CLS PAINT/COLOR 码 → 运动类型。
// 参考 NX 约定（demo 的 findColorByMotion）：186 快速、211 接近/穿越/离开、6/37 进刀、
// 31 first-cut/cut、36 步进、1/42 退刀。未知码回退为 Cutting（与 demo 默认一致）。
inline MotionType motionTypeFromClsColor(int color) {
    switch (color) {
    case 186: return MotionType::Rapid;
    case 211: return MotionType::Approach;   // approach / traversal / departure 共用
    case 6:   return MotionType::Engage;
    case 37:  return MotionType::Engage;
    case 31:  return MotionType::Cutting;    // first cut / cut 共用
    case 36:  return MotionType::StepOver;
    case 1:   return MotionType::Retract;
    case 42:  return MotionType::Retract;
    default:  return MotionType::Cutting;
    }
}

// 反向映射：取每个运动类型的代表 CLS 颜色码（供 CLS 回写）。
inline int clsColorForMotion(MotionType m) {
    switch (m) {
    case MotionType::Rapid:    return 186;
    case MotionType::Approach: return 211;
    case MotionType::Engage:   return 6;
    case MotionType::StepOver: return 36;
    case MotionType::Retract:  return 42;
    case MotionType::Cutting:  return 31;
    default:                   return 31;
    }
}

// MotionType → 显示颜色。
// 快速=纯红、接近=纯蓝（二者为过渡刀路，显示层用虚线表示）；进刀=粉红、切削=亮青（蓝:绿=1:1）、
// 步进=绿、退刀=黄。颜色取高饱和纯色，便于与模型区分。
inline DisplayColor motionDisplayColor(MotionType m) {
    switch (m) {
    case MotionType::Rapid:    return {1.00, 0.00, 0.00};   // 纯红（过渡，虚线）
    case MotionType::Approach: return {0.00, 0.00, 1.00};   // 纯蓝（过渡，虚线）
    case MotionType::Engage:   return {1.00, 0.41, 0.71};   // 粉红
    case MotionType::Cutting:  return {0.00, 1.00, 1.00};   // 亮青（蓝:绿 = 1:1）
    case MotionType::StepOver: return {0.10, 0.70, 0.35};   // 绿
    case MotionType::Retract:  return {1.00, 1.00, 0.00};   // 黄
    case MotionType::Linking:  return {0.60, 0.60, 0.60};   // 灰
    case MotionType::LeadIn:   return {0.00, 0.45, 0.45};
    case MotionType::LeadOut:  return {0.00, 0.45, 0.45};
    case MotionType::Dwell:    return {0.50, 0.50, 0.50};
    case MotionType::Indexing: return {0.50, 0.50, 0.50};
    case MotionType::RotarySync: return {0.50, 0.50, 0.50};
    }
    return {0.00, 1.00, 1.00};
}

} // namespace camx::cam
