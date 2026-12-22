#include "Sim/ZMap/zmap_tool_envelope.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace camx::sim {

namespace {

constexpr double kTwoPi = 6.28318530717958647692;

bool angleInArcRange(double angle, double start, double end) {
    // 把 angle 平移 2π 的整数倍落入 [start, end]（start < end）。
    const double eps = 1e-12;
    if (angle < start - eps) {
        const double k = std::ceil((start - eps - angle) / kTwoPi);
        angle += k * kTwoPi;
    } else if (angle > end + eps) {
        const double k = std::floor((angle - end - eps) / kTwoPi);
        angle -= k * kTwoPi;
    }
    return angle >= start - eps && angle <= end + eps;
}

double lineZAtRadius(const ProfileSegment& s, double r, double& best) {
    const double dr = s.r1 - s.r0;
    if (std::fabs(dr) < 1e-12) {
        if (std::fabs(r - s.r0) <= 1e-9) best = std::min(best, std::min(s.z0, s.z1));
        return best;
    }
    const double t = (r - s.r0) / dr;
    if (t >= -1e-9 && t <= 1.0 + 1e-9) {
        const double z = s.z0 + (s.z1 - s.z0) * std::clamp(t, 0.0, 1.0);
        best = std::min(best, z);
    }
    return best;
}

double arcZAtRadius(const ProfileSegment& s, double r, double& best) {
    if (s.radius <= 0.0) return best;
    const double c = (r - s.centerR) / s.radius;
    if (c < -1.0 - 1e-9 || c > 1.0 + 1e-9) return best;
    const double cClamped = std::clamp(c, -1.0, 1.0);
    const double a0 = std::acos(cClamped);
    for (double a : {a0, -a0}) {
        if (!angleInArcRange(a, s.startAngle, s.endAngle)) continue;
        const double z = s.centerZ + s.radius * std::sin(a);
        best = std::min(best, z);
    }
    return best;
}

} // namespace

ZMapToolEnvelope::ZMapToolEnvelope(const ToolProfile& profile) : profile_(profile) {
    const Generatrix gen = buildGeneratrix(profile_, arcSubdiv_);
    if (gen.points.empty()) return;
    maxRadius_ = 0.0;
    minLowerZ_ = std::numeric_limits<double>::infinity();
    for (const Vec2& p : gen.points) {
        maxRadius_ = std::max(maxRadius_, p.x);
        minLowerZ_ = std::min(minLowerZ_, p.y);
    }
    if (!std::isfinite(minLowerZ_)) minLowerZ_ = 0.0;
}

double ZMapToolEnvelope::lowerZ(double r) const {
    if (!valid() || r < -1e-9 || r > maxRadius_ + 1e-9) {
        return std::numeric_limits<double>::infinity();
    }
    const double rr = std::max(0.0, r);
    double best = std::numeric_limits<double>::infinity();
    for (const ProfileSegment& s : profile_.segments) {
        if (s.type == ProfileSegmentType::Line) {
            lineZAtRadius(s, rr, best);
        } else {
            arcZAtRadius(s, rr, best);
        }
    }
    return best;
}

} // namespace camx::sim
