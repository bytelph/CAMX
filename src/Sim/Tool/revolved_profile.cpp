#include "Sim/Tool/revolved_profile.h"

#include <cmath>

namespace camx::sim {

ProfileSegment ProfileSegment::line(std::uint32_t id, double r0_, double z0_,
                                    double r1_, double z1_) {
    ProfileSegment s;
    s.type = ProfileSegmentType::Line;
    s.segmentId = id;
    s.r0 = r0_; s.z0 = z0_; s.r1 = r1_; s.z1 = z1_;
    return s;
}

ProfileSegment ProfileSegment::arc(std::uint32_t id, double centerR_, double centerZ_,
                                   double radius_, double startAngle_, double endAngle_) {
    ProfileSegment s;
    s.type = ProfileSegmentType::Arc;
    s.segmentId = id;
    s.centerR = centerR_; s.centerZ = centerZ_; s.radius = radius_;
    s.startAngle = startAngle_; s.endAngle = endAngle_;
    return s;
}

void ProfileSegment::sample(std::vector<Vec2>& out, int arcSubdiv) const {
    if (type == ProfileSegmentType::Line) {
        out.push_back({r0, z0});
        out.push_back({r1, z1});
        return;
    }
    const int k = arcSubdiv < 1 ? 1 : arcSubdiv;
    out.reserve(out.size() + static_cast<std::size_t>(k) + 1);
    for (int i = 0; i <= k; ++i) {
        const double a = startAngle + (endAngle - startAngle) *
                                          (static_cast<double>(i) / static_cast<double>(k));
        out.push_back({centerR + radius * std::cos(a), centerZ + radius * std::sin(a)});
    }
}

int samplesForChord(double radius, double spanRad, double chordTolerance, int minSamples,
                    int maxSamples) {
    if (minSamples < 2) minSamples = 2;
    if (maxSamples < minSamples) maxSamples = minSamples;
    if (!(spanRad > 0.0)) return minSamples;
    if (!(chordTolerance > 0.0) || !(radius > 0.0)) return maxSamples;
    const double ratio = 1.0 - chordTolerance / radius;
    if (ratio <= -1.0) return minSamples;
    const double step = 2.0 * std::acos(ratio <= -1.0 ? -1.0 : ratio); // 单步张角上界
    if (!(step > 1e-9)) return maxSamples;
    const int n = static_cast<int>(std::ceil(spanRad / step)) + 1;
    if (n < minSamples) return minSamples;
    if (n > maxSamples) return maxSamples;
    return n;
}

Generatrix buildGeneratrix(const ToolProfile& profile, int arcSubdiv) {
    Generatrix g;
    const double weld = 1e-9; // 相邻重复点焊接容差(浮点误差)
    for (const auto& s : profile.segments) {
        std::vector<Vec2> tmp;
        s.sample(tmp, arcSubdiv);
        for (const Vec2& p : tmp) {
            if (!g.points.empty() && (g.points.back() - p).lengthSq() < weld * weld) {
                continue;
            }
            g.points.push_back(p);
            g.segmentId.push_back(s.segmentId);
        }
    }
    return g;
}

} // namespace camx::sim
