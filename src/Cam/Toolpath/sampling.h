#pragma once

// 采样与公差控制（方案 §9.1）：
//   * 解析直线/圆弧/螺旋线尽量保留，只在需要时（显示、后处理线性化、姿态插补）采样；
//   * 按弦高误差 + 角步长 + 最大步长联合控制；
//   * 记录采样点对应的原始段与运动类型（SampledPose 携带 motion/feed）。

#include "Cam/Toolpath/toolpath.h"

namespace camx::cam {

// 采样策略：按秒/按段限制点数，避免病理曲线生成海量点。
struct SamplingStats {
    std::size_t segments = 0;
    std::size_t samples = 0;
    double maxChordError = 0.0;
};

SamplingStats measureSampling(const Toolpath& path, const SamplingOptions& options);

} // namespace camx::cam
