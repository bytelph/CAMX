#include "Sim/Sweep/planar_tool_sweep.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Sweep/dexel_projection.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace camx::sim {
namespace {
constexpr GeometryTolerance tol{};
double crossXY(const Vec3& a, const Vec3& b) { return a.x * b.y - a.y * b.x; }
double normXY(const Vec3& p) { return std::hypot(p.x, p.y); }
} // namespace

bool PlanarToolSweep::supports(const NcMove& m, double corner, double length) {
    if (length < corner) return false;
    if (m.kind != NcMoveKind::Arc)
        return m.start.z == m.end.z || (m.start.x == m.end.x && m.start.y == m.end.y);
    const double r = normXY(m.start - m.arcCenter);
    return m.start.z == m.end.z && r > tol.intersectionEpsilon &&
           std::abs(r - normXY(m.end - m.arcCenter)) <= tol.intersectionEpsilon;
}

PlanarToolSweep::PlanarToolSweep(const NcMove& m, double radius, double corner, double length)
    : move_(m), radius_(radius), corner_(std::clamp(corner, 0., radius)),
      orbit_(normXY(m.start - m.arcCenter)), lineLength_(normXY(m.end - m.start)),
      full_(lineLength_ <= tol.intersectionEpsilon),
      major_((m.clockwise ? -1 : 1) * crossXY(m.start - m.arcCenter, m.end - m.arcCenter) < 0) {
    for (int i = 0; i < 3; ++i) {
        box_.min[i] = std::min(m.start[i], m.end[i]);
        box_.max[i] = std::max(m.start[i], m.end[i]);
    }
    box_.max.z += length;
    for (int i = 0; i < 2; ++i) {
        // 仅纳入弧段覆盖的坐标极值，避免短弧扫描整个外接圆。
        if (m.kind == NcMoveKind::Arc) {
            if (onArc(i == 0 ? -1 : 0, i == 1 ? -1 : 0)) box_.min[i] = m.arcCenter[i] - orbit_;
            if (onArc(i == 0 ? 1 : 0, i == 1 ? 1 : 0)) box_.max[i] = m.arcCenter[i] + orbit_;
        }
        box_.min[i] -= radius_;
        box_.max[i] += radius_;
    }
}

bool PlanarToolSweep::onArc(double x, double y) const {
    if (full_) return true;
    const Vec3 p{x, y, 0};
    const int sign = move_.clockwise ? -1 : 1;
    const bool after = sign * crossXY(move_.start - move_.arcCenter, p) >= 0;
    const bool before = sign * crossXY(p, move_.end - move_.arcCenter) >= 0;
    return major_ ? after || before : after && before;
}

double PlanarToolSweep::distanceXY(double x, double y) const {
    const Vec3 p{x, y, 0};
    if (move_.kind == NcMoveKind::Arc) {
        const Vec3 offset = p - move_.arcCenter;
        if (onArc(offset.x, offset.y)) return std::abs(normXY(offset) - orbit_);
    } else if (lineLength_ > 0) {
        const auto d = move_.end - move_.start, q = p - move_.start;
        const double t = q.x * d.x + q.y * d.y;
        if (t >= 0 && t <= lineLength_ * lineLength_)
            return std::abs(crossXY(q, d)) / lineLength_;
    }
    return std::min(normXY(p - move_.start), normXY(p - move_.end));
}

void PlanarToolSweep::intersect(DexelAxis axis, double u, double v, DexelIntervals& out) const {
    const double flat = radius_ - corner_;
    if (axis == DexelAxis::Z) {
        const double d = distanceXY(u, v);
        if (d > radius_ + tol.intersectionEpsilon) return;
        const double q = std::max(0., d - flat);
        const double low = box_.min.z + corner_ - std::sqrt(std::max(0., corner_*corner_ - q*q));
        if (box_.max.z - low > tol.minIntervalLength) out.push_back({low, box_.max.z});
        return;
    }
    if (v < box_.min.z || v > box_.max.z) return;
    const double z = std::max(0., box_.min.z + corner_ - v);
    const double r = flat + std::sqrt(std::max(0., corner_*corner_ - z*z));
    if (r <= 0) return;
    const auto pr = axisProjection(axis);
    const Vec3 a = projectWorld(move_.start, pr), b = projectWorld(move_.end, pr);
    // 边界仅可能来自两端圆、内外偏置圆或直线的两条公切线。
    // 对有序交点之间的开区间做包含测试，保留中心料芯和大圆弧的空隙。
    std::array<double, 8> roots{};
    int n = 0;
    auto circle = [&](const Vec3& center, double radius) {
        const double du = u - center.x;
        if (std::abs(du) > radius) return;
        const double half = std::sqrt(std::max(0., radius*radius - du*du));
        roots[n++] = center.z - half;
        roots[n++] = center.z + half;
    };
    if (move_.kind != NcMoveKind::Arc || !full_) {
        circle(a, r);
        circle(b, r);
    }
    if (move_.kind == NcMoveKind::Arc) {
        const Vec3 center = projectWorld(move_.arcCenter, pr);
        circle(center, orbit_ + r);
        if (orbit_ > r) circle(center, orbit_ - r);
    } else if (a.x != b.x) {
        for (double offset : {-r, r}) {
            const double t = (u - a.x + offset * (b.z - a.z) / lineLength_) / (b.x - a.x);
            if (t >= 0 && t <= 1)
                roots[n++] = a.z + t * (b.z - a.z) + offset * (b.x - a.x) / lineLength_;
        }
    }
    std::sort(roots.begin(), roots.begin() + n);
    for (int i = 1; i < n; ++i) {
        const double lo = roots[i-1], hi = roots[i], mid = (lo + hi) * .5;
        if (hi - lo <= tol.minIntervalLength) continue;
        const double distance = axis == DexelAxis::X ? distanceXY(mid, u) : distanceXY(u, mid);
        if (distance > r + tol.intersectionEpsilon) continue;
        if (!out.empty() && lo - out.back().end <= tol.intervalMergeEpsilon) out.back().end = hi;
        else out.push_back({lo, hi});
    }
}

} // namespace camx::sim
