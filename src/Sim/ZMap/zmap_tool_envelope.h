#pragma once

// 回转刀具的「下表面」高度函数：给定到刀轴的径向距离 r，返回刀具实体最低点的
// ToolLocal Z（刀尖在原点、刀轴 +Z）。仅用于三轴 Z-MAP。

#include "Sim/Tool/revolved_profile.h"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace camx::sim {

class ZMapToolEnvelope {
public:
    ZMapToolEnvelope() = default;
    explicit ZMapToolEnvelope(const ToolProfile& profile);

    bool valid() const { return maxRadius_ > 0.0; }
    double maxRadius() const { return maxRadius_; }
    double minLowerZ() const { return minLowerZ_; }

    // r 超出刀具最大半径时返回 +infinity。
    // 使用构造时预计算的自适应查找表（线性插值，误差 <= 1e-7 mm）。
    double lowerZ(double r) const;

    // 预计算查找表的节点数（无效刀具为 0）。
    std::size_t lutKnotCount() const { return lutR_.size(); }

    // 与工具实体相交判定（含边界容差）。
    bool covers(double r) const { return r <= maxRadius_ + 1e-9; }

private:
    // 解析下表面（遍历母线各段），用于构建查找表与特殊点回退。
    double exactLowerZ(double r) const;
    void buildLut();

    ToolProfile profile_;
    double maxRadius_ = 0.0;
    double minLowerZ_ = 0.0;
    int arcSubdiv_ = 64;

    // 自适应 LUT：lutR_ 严格递增，lutZ_[i] = exactLowerZ(lutR_[i])。
    // lowerZ 在相邻节点间线性插值。
    std::vector<double> lutR_;
    std::vector<double> lutZ_;
    // 均匀桶目录：桶 b 覆盖 [b*w,(b+1)*w)，的起点所在区间下标。
    std::vector<std::uint32_t> lutBucketStart_;
    double lutBucketInvWidth_ = 0.0;
    // 半径方向竖直母线段导致的孤立跳变点（精确半径处才生效）。
    struct SpecialPoint {
        double r = 0.0;
        double z = 0.0;
    };
    std::vector<SpecialPoint> specialPoints_;
};

} // namespace camx::sim
