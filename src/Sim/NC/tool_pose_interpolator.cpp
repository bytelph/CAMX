#include "Sim/NC/tool_pose_interpolator.h"

#include <algorithm>
#include <cmath>

namespace camx::sim {

InterpolationConfig adaptiveInterpolationForTool(double maxToolRadius,
                                                 double chordTolerance,
                                                 double maxLinearCap,
                                                 double maxAngularCap) {
    InterpolationConfig cfg;
    const double radius = std::max(1e-6, maxToolRadius);
    const double tol = std::max(1e-6, chordTolerance);
    cfg.maxLinearStep =
        std::clamp(std::sqrt(8.0 * radius * tol), 0.25, std::max(0.25, maxLinearCap));
    cfg.maxAngularStep =
        std::clamp(tol / radius, 1e-3, std::max(1e-3, maxAngularCap));
    return cfg;
}

ToolPoseSet ToolPoseInterpolator::interpolate(const ToolPose& from, const ToolPose& to,
                                              const InterpolationConfig& cfg) {
    ToolPoseSet out;

    const double dist = (to.tipPosition - from.tipPosition).length();
    const double cosA = std::max(-1.0, std::min(1.0, from.toolAxis.dot(to.toolAxis)));
    const double angle = std::acos(cosA);

    const int nLinear = static_cast<int>(std::ceil(dist / cfg.maxLinearStep));
    const int nAngular = static_cast<int>(std::ceil(angle / cfg.maxAngularStep));
    const int N = std::max(1, std::max(nLinear, nAngular));

    out.steps = N;
    out.poses.reserve(static_cast<std::size_t>(N) + 1);

    const Quat qFrom = Quat::fromTwoVectors({0, 0, 1}, from.toolAxis);
    const Quat qTo = Quat::fromTwoVectors({0, 0, 1}, to.toolAxis);

    for (int n = 0; n <= N; ++n) {
        const double t = static_cast<double>(n) / static_cast<double>(N);
        const Vec3 tip = from.tipPosition + (to.tipPosition - from.tipPosition) * t;
        const Quat q = Quat::slerp(qFrom, qTo, t);
        const Vec3 axis = q.rotate(Vec3{0, 0, 1});
        out.poses.push_back(makeToolPose(tip, axis));
    }
    return out;
}

} // namespace camx::sim
