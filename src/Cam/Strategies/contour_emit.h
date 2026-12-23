#pragma once

// 轮廓刀路发射辅助：把 2D 环在给定 Z 层上写成 CL 段。

#include "Cam/Strategies/path_writer.h"

#include <vector>

namespace camx::cam {

inline Vec3 contourPoint(const Frame& frame, const Vec2& p, double z) {
    // z 是世界坐标系绝对 Z（策略按水平层规划），不叠加 frame.origin.z，
    // 否则以顶面为原点的区域会在 Z=origin+z 处生成刀路（双重偏移）。
    Vec3 world = frame.toWorld(p, 0.0);
    world.z = z;
    return world;
}

inline void emitContour(PathWriter& writer, const Frame& frame,
                        const std::vector<Vec2>& loop, double z, double safeZ,
                        double leadInLength = 0.0, double leadOutLength = 0.0) {
    if (loop.size() < 2)
        return;
    const Vec3 p0 = contourPoint(frame, loop.front(), z);
    Vec3 direction = contourPoint(frame, loop[1], z) - p0;
    direction = direction.normalized();
    if (direction.lengthSquared() < 1e-12)
        direction = {1.0, 0.0, 0.0};

    if (leadInLength > 1e-6) {
        const Vec3 lead = p0 - direction * leadInLength;
        writer.rapidTo({lead.x, lead.y, safeZ});
        writer.approachTo(lead);
        writer.leadInTo(p0);
    } else {
        writer.rapidTo({p0.x, p0.y, safeZ});
        writer.approachTo(p0);
    }

    for (std::size_t i = 1; i < loop.size(); ++i)
        writer.cutTo(contourPoint(frame, loop[i], z));
    writer.cutTo(p0);

    if (leadOutLength > 1e-6) {
        const Vec3 out = p0 + direction * leadOutLength;
        writer.leadOutTo(out);
    }
    writer.retractToSafe(safeZ);
}

inline void emitContourPass(PathWriter& writer, const Frame& frame,
                            const std::vector<std::vector<Vec2>>& loops, double z,
                            double safeZ, double leadInLength = 0.0,
                            double leadOutLength = 0.0) {
    for (const auto& loop : loops)
        if (loop.size() >= 3)
            emitContour(writer, frame, loop, z, safeZ, leadInLength, leadOutLength);
}

} // namespace camx::cam
