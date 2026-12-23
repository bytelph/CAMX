// 阶段 3 显示侧:相机快照 → 视锥剔除 + 屏幕尺寸 LOD 决策(纯 CPU,无 GL)。

#include "Sim/Render/view_camera.h"
#include "test_runner.h"

#include <cmath>

namespace {

using namespace camx::sim;

// 透视相机沿 -Z 看:x/y 直接作横向裁剪,w = -z(用于背后剔除)。
ViewCameraSnapshot makeFrontCamera(int width, int height) {
    ViewCameraSnapshot c;
    c.valid = true;
    c.width = width;
    c.height = height;
    // 行主序 vp[row][col]
    c.vp[0][0] = 1.0;
    c.vp[1][1] = 1.0;
    c.vp[3][2] = -1.0; // w = -z
    return c;
}

// 正交/恒等投影:w = 1,横向仍由 x/y 判断。
ViewCameraSnapshot makeOrthoCamera(int width, int height) {
    ViewCameraSnapshot c;
    c.valid = true;
    c.width = width;
    c.height = height;
    c.vp[0][0] = 1.0;
    c.vp[1][1] = 1.0;
    c.vp[2][2] = 1.0;
    c.vp[3][3] = 1.0;
    return c;
}

} // namespace

int main() {
    // ---- 视锥剔除:横向越界 / 相机背后 -> 不可见 ----
    {
        const ViewCameraSnapshot cam = makeFrontCamera(200, 100);
        CHECK(aabbVisible(cam, Aabb{{-0.5, -0.5, -5.0}, {0.5, 0.5, -4.0}}));
        CHECK(!aabbVisible(cam, Aabb{{10.0, -0.5, -5.0}, {11.0, 0.5, -4.0}}));
        CHECK(!aabbVisible(cam, Aabb{{-0.5, -0.5, 4.0}, {0.5, 0.5, 5.0}})); // 背后
        // 横跨视锥、但四角都在侧平面外的 AABB 不能被误剔除。
        CHECK(aabbVisible(cam, Aabb{{-10.0, -0.5, -5.0}, {10.0, 0.5, -4.0}}));
        // 无效快照:一律可见(不做剔除)。
        CHECK(aabbVisible(ViewCameraSnapshot{}, Aabb{{10, 10, 10}, {11, 11, 11}}));
    }

    // ---- 屏幕投影尺寸 + LOD cellSize ----
    {
        ViewCameraSnapshot cam = makeOrthoCamera(100, 100);
        const Aabb box{{-0.5, -0.5, -0.5}, {0.5, 0.5, 0.5}}; // extent 1
        const double px100 = projectedSizePx(cam, box);
        CHECK_NEAR(px100, 50.0, 1e-9); // ndc 宽 1 → 0.5*1*100

        ViewLodPolicy policy;
        CHECK_NEAR(lodCellSize(cam, box, policy), 1.0 / policy.farDivisor, 1e-12);

        cam.width = 300;
        CHECK_NEAR(projectedSizePx(cam, box), 150.0, 1e-9);
        CHECK_NEAR(lodCellSize(cam, box, policy), 1.0 / policy.midDivisor, 1e-12);

        cam.width = 400;
        CHECK_NEAR(projectedSizePx(cam, box), 200.0, 1e-9);
        CHECK_NEAR(lodCellSize(cam, box, policy), 0.0, 1e-12); // 全分辨率

        // 自定义策略:阈值放大后全部走远档。
        ViewLodPolicy aggressive;
        aggressive.fullPx = 1000.0;
        aggressive.midPx = 500.0;
        aggressive.farDivisor = 16.0;
        cam.width = 400;
        CHECK_NEAR(lodCellSize(cam, box, aggressive), 1.0 / 16.0, 1e-12);
    }

    // ---- 相机背后(任一角 w<=0)保守按全分辨率 ----
    {
        const ViewCameraSnapshot cam = makeFrontCamera(200, 100);
        const Aabb straddle{{-0.5, -0.5, -1.0}, {0.5, 0.5, 1.0}}; // 跨越相机平面
        CHECK(projectedSizePx(cam, straddle) > 1e20);
        CHECK_NEAR(lodCellSize(cam, straddle), 0.0, 1e-12);
    }

    return camx::test::reportAndExit();
}
