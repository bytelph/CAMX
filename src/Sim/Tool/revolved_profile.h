#pragma once

// 回转刀具母线(技术方案 §6.1)。
// 母线在 (r,z) 平面(r=半径,z=沿刀轴高度,刀尖原点、刀轴 +Z),由若干 Line / Arc 段
// 顺序拼接成从轴底(0,0)到轴顶(0,L)的折线;绕 +Z 回转即得刀具表面。

#include "Sim/Common/sim_types.h"

#include <cstdint>
#include <vector>

namespace camx::sim {

enum class ProfileSegmentType : std::uint8_t { Line = 0, Arc = 1 };

struct ProfileSegment {
    ProfileSegmentType type = ProfileSegmentType::Line;
    std::uint32_t segmentId = 0;

    // Line:(r0,z0) → (r1,z1)。
    double r0 = 0.0, z0 = 0.0, r1 = 0.0, z1 = 0.0;

    // Arc:圆心 (centerR, centerZ)、半径 radius,从 startAngle 到 endAngle(弧度,
    // 逆时针,startAngle < endAngle)。点 = 圆心 + radius*(cos a, sin a)。
    double centerR = 0.0, centerZ = 0.0, radius = 0.0;
    double startAngle = 0.0, endAngle = 0.0;

    static ProfileSegment line(std::uint32_t id, double r0, double z0, double r1,
                               double z1);
    static ProfileSegment arc(std::uint32_t id, double centerR, double centerZ,
                              double radius, double startAngle, double endAngle);

    // 采样为 (r,z) 点列(含首尾)。Line 返回 2 点;Arc 返回 arcSubdiv+1 点。
    void sample(std::vector<Vec2>& out, int arcSubdiv) const;
};

struct ToolProfile {
    std::vector<ProfileSegment> segments;
};

// 母线折线点及其所属母线段 id(拼接各 segment 采样,按容差去重相邻重复点)。
struct Generatrix {
    std::vector<Vec2> points;
    std::vector<std::uint32_t> segmentId;
};

Generatrix buildGeneratrix(const ToolProfile& profile, int arcSubdiv);

// 由弦高容差求圆弧采样数(含首尾点)。spanRad 为圆弧张角(整圆用 2π);
// 采样步长 Δ 满足 radius*(1-cos(Δ/2)) <= chordTolerance。
int samplesForChord(double radius, double spanRad, double chordTolerance,
                    int minSamples = 8, int maxSamples = 256);

} // namespace camx::sim
