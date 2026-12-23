#include "Cam/Toolpath/sampling.h"

#include <algorithm>
#include <cmath>
#include <type_traits>

namespace camx::cam {

namespace {

std::size_t stepsForLength(double length, const SamplingOptions& o) {
    if (length <= 0.0)
        return 1;
    const double step = std::max(o.maxStepLength, 1e-4);
    return static_cast<std::size_t>(std::ceil(length / step));
}

// 圆弧按弦高与角步长取步数。
std::size_t stepsForArc(double radius, double sweep, const SamplingOptions& o) {
    if (radius <= 1e-9 || std::abs(sweep) < 1e-12)
        return 1;
    double byAngle = std::abs(sweep) / std::max(o.angleTolerance, 1e-6);

    double chordAngle = kPi;
    if (o.chordTolerance > 0.0 && o.chordTolerance < radius) {
        chordAngle = 2.0 * std::acos(1.0 - o.chordTolerance / radius);
    } else if (o.chordTolerance >= radius) {
        chordAngle = kPi;
    }
    const double byChord = chordAngle > 1e-9 ? std::abs(sweep) / chordAngle : byAngle;

    const double arcLen = radius * std::abs(sweep);
    const double byLength = arcLen / std::max(o.maxStepLength, 1e-4);

    const double n = std::max({byAngle, byChord, byLength, 1.0});
    return std::min<std::size_t>(
        static_cast<std::size_t>(std::ceil(n)),
        o.maxSamplesPerSegment);
}

SampledPose makePose(const Vec3& p, MotionType motion, double feed, bool cutting,
                     const Quat& orientation) {
    SampledPose s;
    s.pose.tcpPosition = p;
    s.pose.toolAxis = orientation.rotate(Vec3{0, 0, 1});
    s.pose.orientation = orientation;
    s.motion = motion;
    s.feedRate = feed;
    s.isCutting = cutting;
    return s;
}

} // namespace

std::vector<SampledPose> sampleSegment(const ToolpathSegment& seg, const SamplingOptions& options,
                                       const Quat& orientation)
{
    std::vector<SampledPose> out;
    out.reserve(16);
    std::visit(
        [&](const auto& g) {
            using T = std::decay_t<decltype(g)>;
            if constexpr (std::is_same_v<T, LineGeometry>) {
                const std::size_t n = std::min<std::size_t>(
                    stepsForLength(distance(g.start, g.end), options),
                    options.maxSamplesPerSegment);
                for (std::size_t i = 0; i <= n; ++i) {
                    const double t = n ? static_cast<double>(i) / n : 1.0;
                    out.push_back(makePose(lerp(g.start, g.end, t), seg.motionType, seg.feedRate,
                                           seg.isCutting, orientation));
                }
            } else if constexpr (std::is_same_v<T, ArcGeometry>) {
                const std::size_t n = stepsForArc(g.radius, g.sweepAngle, options);
                for (std::size_t i = 0; i <= n; ++i) {
                    const double t = n ? static_cast<double>(i) / n : 1.0;
                    const double a = g.startAngle + g.sweepAngle * t;
                    out.push_back(makePose(arcPoint(g, a), seg.motionType, seg.feedRate,
                                           seg.isCutting, orientation));
                }
            } else if constexpr (std::is_same_v<T, HelixGeometry>) {
                std::size_t n = stepsForArc(g.radius, g.sweepAngle, options);
                const double helixLen = segmentLength(SegmentGeometry{g});
                n = std::max(n, stepsForLength(helixLen, options));
                n = std::min<std::size_t>(n, options.maxSamplesPerSegment);
                for (std::size_t i = 0; i <= n; ++i) {
                    const double t = n ? static_cast<double>(i) / n : 1.0;
                    const double a = g.startAngle + g.sweepAngle * t;
                    out.push_back(makePose(helixPoint(g, a), seg.motionType, seg.feedRate,
                                           seg.isCutting, orientation));
                }
            } else if constexpr (std::is_same_v<T, DiscreteGeometry>) {
                for (const auto& p : g.samples) {
                    SampledPose s;
                    s.pose = p;
                    if (s.pose.feedRate <= 0.0)
                        s.pose.feedRate = seg.feedRate;
                    s.motion = seg.motionType;
                    s.feedRate = seg.feedRate;
                    s.isCutting = seg.isCutting;
                    out.push_back(s);
                }
            } else {
                // BSpline：参数域均匀采样 + 弧长/步长约束。
                const double len = segmentLength(SegmentGeometry{g});
                std::size_t n = stepsForLength(len, options);
                n = std::min<std::size_t>(std::max<std::size_t>(n, 2),
                                          options.maxSamplesPerSegment);
                const double u0 = g.knots.size() > static_cast<std::size_t>(g.degree)
                                      ? g.knots[g.degree]
                                      : 0.0;
                const double u1 = g.knots.size() > static_cast<std::size_t>(g.controlPoints.size())
                                      ? g.knots[g.controlPoints.size()]
                                      : 1.0;
                for (std::size_t i = 0; i <= n; ++i) {
                    const double t = n ? static_cast<double>(i) / n : 1.0;
                    out.push_back(makePose(evaluateBSpline(g, u0 + (u1 - u0) * t), seg.motionType,
                                           seg.feedRate, seg.isCutting, orientation));
                }
            }
        },
        seg.geometry);
    return out;
}

std::vector<SampledPose> sampleToolpath(const Toolpath& path, const SamplingOptions& options) {
    std::vector<SampledPose> out;
    for (const auto& seg : path.segments) {
        auto s = sampleSegment(seg, options);
        out.insert(out.end(), s.begin(), s.end());
    }
    return out;
}

SamplingStats measureSampling(const Toolpath& path, const SamplingOptions& options) {
    SamplingStats stats;
    stats.segments = path.segments.size();
    for (const auto& seg : path.segments) {
        const auto s = sampleSegment(seg, options);
        stats.samples += s.size();
        if (seg.geometry.index() == 1) {   // ArcGeometry
            const auto& a = std::get<ArcGeometry>(seg.geometry);
            if (a.radius > 0.0) {
                const std::size_t n = s.size() > 1 ? s.size() - 1 : 1;
                const double step = std::abs(a.sweepAngle) / static_cast<double>(n);
                const double sag = a.radius * (1.0 - std::cos(0.5 * step));
                stats.maxChordError = std::max(stats.maxChordError, sag);
            }
        }
    }
    return stats;
}

} // namespace camx::cam
