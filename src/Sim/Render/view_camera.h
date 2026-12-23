#pragma once

// 视图相机快照与显示侧 LOD / 视锥裁剪(阶段 3,GUI 无关)。
//
// GraphicsViewport 的渲染线程每帧把 OCCT 相机的 view-projection 矩阵与视口像素尺寸
// 写入 ViewCameraSnapshot;SimulationController 在合并 chunk 网格时用它:
//   - 按 AABB 做视锥剔除(左/右/上/下 + 相机背后);
//   - 按 AABB 的屏幕投影尺寸选择 LOD cellSize(远处 chunk 抽稀后合并)。
// 快照是只读数据,可由任意线程读取(调用方负责发布时的同步)。

#include "Sim/Common/sim_types.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace camx::sim {

struct ViewCameraSnapshot {
    bool valid = false;
    double eye[3] = {0.0, 0.0, 0.0};
    // 行主序:clip = vp * [x, y, z, 1]^T;vp[r][c]。
    double vp[4][4] = {};
    int width = 0;  // 视口像素尺寸
    int height = 0;
};

struct ViewLodPolicy {
    double fullPx = 160.0;   // 屏幕尺寸 ≥ 该值用全分辨率
    double midPx = 64.0;     // 中档阈值
    double midDivisor = 4.0; // 中档 cellSize = maxExtent / midDivisor
    double farDivisor = 8.0; // 远档 cellSize = maxExtent / farDivisor
};

inline void viewProject(const ViewCameraSnapshot& cam, const Vec3& p, double out[4]) {
    const double x = p.x;
    const double y = p.y;
    const double z = p.z;
    for (int r = 0; r < 4; ++r) {
        out[r] = cam.vp[r][0] * x + cam.vp[r][1] * y + cam.vp[r][2] * z + cam.vp[r][3];
    }
}

// 视锥剔除:AABB 的 8 个角点若全部落在某个裁剪面外侧(或全部在相机背后)则不可见。
// 只使用左/右/上/下四个侧面 + w>0(避免依赖 OCCT 的 NDC z 范围约定)。
inline bool aabbVisible(const ViewCameraSnapshot& cam, const Aabb& box) {
    if (!cam.valid) return true;
    // 标准平面测试:每个裁剪面(含 w>0 的相机前侧)只要有任一角在内侧,该面就不
    // 构成「完全在外」的证据;所有面都至少有一角在内侧才可见。
    bool anyFront = false;
    bool anyInLeft = false;
    bool anyInRight = false;
    bool anyInBottom = false;
    bool anyInTop = false;
    for (int i = 0; i < 8; ++i) {
        double c[4];
        viewProject(cam, box.corner(i), c);
        if (c[3] > 1e-9) anyFront = true;
        if (c[3] + c[0] >= 0.0) anyInLeft = true;
        if (c[3] - c[0] >= 0.0) anyInRight = true;
        if (c[3] + c[1] >= 0.0) anyInBottom = true;
        if (c[3] - c[1] >= 0.0) anyInTop = true;
    }
    return anyFront && anyInLeft && anyInRight && anyInBottom && anyInTop;
}

// AABB 在屏幕上的近似像素尺寸(投影 8 角的 NDC 包围盒,取长边)。
// 任一角在相机背后时返回无穷大(保守地按全分辨率处理)。
inline double projectedSizePx(const ViewCameraSnapshot& cam, const Aabb& box) {
    if (!cam.valid || cam.width <= 0 || cam.height <= 0) return 1e30;
    double minX = 1e30, maxX = -1e30, minY = 1e30, maxY = -1e30;
    for (int i = 0; i < 8; ++i) {
        double c[4];
        viewProject(cam, box.corner(i), c);
        if (c[3] <= 1e-9) return 1e30;
        const double nx = c[0] / c[3];
        const double ny = c[1] / c[3];
        minX = std::min(minX, nx);
        maxX = std::max(maxX, nx);
        minY = std::min(minY, ny);
        maxY = std::max(maxY, ny);
    }
    const double px = 0.5 * (maxX - minX) * static_cast<double>(cam.width);
    const double py = 0.5 * (maxY - minY) * static_cast<double>(cam.height);
    return std::max(px, py);
}

// 按屏幕尺寸给出 LOD cellSize(0 表示全分辨率)。cellSize 相对 AABB 自身尺寸,
// 因此与 chunkSize / 分辨率解耦。
inline double lodCellSize(const ViewCameraSnapshot& cam, const Aabb& box,
                          const ViewLodPolicy& policy = {}) {
    if (!cam.valid) return 0.0;
    const Vec3 e = box.extent();
    const double maxExtent = std::max({e.x, e.y, e.z});
    if (maxExtent <= 0.0) return 0.0;
    const double px = projectedSizePx(cam, box);
    if (px >= policy.fullPx) return 0.0;
    if (px >= policy.midPx) return maxExtent / std::max(1.0, policy.midDivisor);
    return maxExtent / std::max(1.0, policy.farDivisor);
}

} // namespace camx::sim
