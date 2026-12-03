// Phase 2 单元测试:位姿变换与 SLERP 离散插值(技术方案 §5.1-§5.3)。
// 覆盖:makeToolPose 的 ToolLocal→工件局部变换、四元数 SLERP、自适应步数插值。

#include "Sim/Common/mat4.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/NC/tool_pose_interpolator.h"
#include "test_runner.h"

#include <cmath>

namespace {
using camx::sim::Vec3;
bool near3(const Vec3& a, const Vec3& b, double tol = 1e-9) {
    return (a - b).length() <= tol;
}
} // namespace

int main() {
    using namespace camx::sim;

    // ---- makeToolPose:刀尖 + 刀轴 → 变换 ----
    {
        const ToolPose p = makeToolPose({1, 2, 3}, {0, 0, 1});
        CHECK(near3(p.toolToWorld.transformPoint({0, 0, 0}), {1, 2, 3})); // 刀尖原点
        CHECK(near3(p.toolToWorld.transformPoint({0, 0, 5}), {1, 2, 8})); // 沿刀轴
        CHECK(near3(p.toolAxis, {0, 0, 1}));
    }
    // 刀轴 +Z → +X
    {
        const ToolPose p = makeToolPose({0, 0, 0}, {1, 0, 0});
        CHECK(near3(p.toolToWorld.transformDirection({0, 0, 1}), {1, 0, 0}));
        CHECK(near3(p.toolAxis, {1, 0, 0}));
    }

    // ---- 四元数 SLERP:+Z → +X 的 90° 旋转,中点应为 45° ----
    {
        const Quat q0 = Quat::fromTwoVectors({0, 0, 1}, {0, 0, 1}); // 恒等
        const Quat q1 = Quat::fromTwoVectors({0, 0, 1}, {1, 0, 0}); // +Z→+X
        const Quat qm = Quat::slerp(q0, q1, 0.5);
        const Vec3 axis = qm.rotate({0, 0, 1});
        // 45°:x = sin45 = √2/2,z = cos45 = √2/2,y = 0
        const double s = std::sqrt(0.5);
        CHECK(near3(axis, {s, 0.0, s}, 1e-9));
    }

    // ---- 纯平移插值(刀轴不变) ----
    {
        const ToolPose from = makeToolPose({0, 0, 0}, {0, 0, 1});
        const ToolPose to = makeToolPose({10, 0, 0}, {0, 0, 1});
        InterpolationConfig cfg;
        cfg.maxLinearStep = 0.5;
        cfg.maxAngularStep = 0.03;
        const ToolPoseSet s = ToolPoseInterpolator::interpolate(from, to, cfg);
        CHECK(s.steps == 20);              // ceil(10/0.5)
        CHECK(s.poses.size() == 21u);       // N+1
        CHECK(near3(s.poses.front().tipPosition, {0, 0, 0}));
        CHECK(near3(s.poses.back().tipPosition, {10, 0, 0}));
        for (const auto& p : s.poses) {
            CHECK(near3(p.toolAxis, {0, 0, 1})); // 刀轴始终 +Z
        }
    }

    // ---- 大角度姿态插值:步数由角步长决定,首尾刀轴正确 ----
    {
        const ToolPose from = makeToolPose({0, 0, 0}, {0, 0, 1});
        const ToolPose to = makeToolPose({0, 0, 0}, {1, 0, 0}); // 90° 转角
        InterpolationConfig cfg;
        cfg.maxLinearStep = 0.5;
        cfg.maxAngularStep = 0.03; // ceil(π/2 / 0.03) = 53
        const ToolPoseSet s = ToolPoseInterpolator::interpolate(from, to, cfg);
        CHECK(s.poses.size() == static_cast<std::size_t>(s.steps) + 1);
        CHECK(near3(s.poses.front().toolAxis, {0, 0, 1}));
        CHECK(near3(s.poses.back().toolAxis, {1, 0, 0}, 1e-6));
        CHECK(s.steps >= 52);
    }

    return camx::test::reportAndExit();
}
