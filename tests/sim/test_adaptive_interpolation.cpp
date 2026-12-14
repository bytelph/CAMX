// 自适应位姿离散：线性步长按 sqrt(8R·tol)、角度步长按 tol/R。

#include "Sim/NC/tool_pose_interpolator.h"
#include "test_runner.h"

#include <cmath>

int main() {
    using namespace camx::sim;

    {
        const InterpolationConfig c =
            adaptiveInterpolationForTool(16.5, 0.25, 8.0, 0.05);
        CHECK_NEAR(c.maxLinearStep, std::sqrt(8.0 * 16.5 * 0.25), 1e-9);
        CHECK_NEAR(c.maxAngularStep, 0.25 / 16.5, 1e-9);
    }
    {
        const InterpolationConfig c =
            adaptiveInterpolationForTool(3.0, 0.25, 8.0, 0.05);
        CHECK_NEAR(c.maxLinearStep, std::sqrt(6.0), 1e-9);
        CHECK_NEAR(c.maxAngularStep, 0.05, 1e-12); // tol/R > cap → 取 cap
    }
    {
        const InterpolationConfig c =
            adaptiveInterpolationForTool(1000.0, 10.0, 8.0, 0.05);
        CHECK_NEAR(c.maxLinearStep, 8.0, 1e-12);
        CHECK_NEAR(c.maxAngularStep, 10.0 / 1000.0, 1e-12);
    }
    return camx::test::reportAndExit();
}
