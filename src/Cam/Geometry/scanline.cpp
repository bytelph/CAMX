#include "Cam/Geometry/scanline.h"

#include "Cam/Geometry/planar_ops.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace camx::cam {

bool pointInLoops(const Vec2& p, const std::vector<std::vector<Vec2>>& loops) {
    bool inside = false;
    for (const auto& loop : loops) {
        if (pointInPolygon(p, loop))
            inside = !inside;
    }
    return inside;
}

double loopArea(const std::vector<std::vector<Vec2>>& loops) {
    return loopsMaterialArea(loops);
}

std::vector<ScanSegment> scanlinePasses(const std::vector<std::vector<Vec2>>& loops,
                                        double angleRad, double spacing, bool zigzag) {
    std::vector<ScanSegment> out;
    if (loops.empty() || spacing <= 1e-9)
        return out;

    const double c = std::cos(angleRad);
    const double s = std::sin(angleRad);
    const auto toLocal = [c, s](const Vec2& p) {
        return Vec2{p.x * c + p.y * s, -p.x * s + p.y * c};
    };
    const auto toWorld = [c, s](const Vec2& p) {
        return Vec2{p.x * c - p.y * s, p.x * s + p.y * c};
    };

    double vmin = std::numeric_limits<double>::max();
    double vmax = std::numeric_limits<double>::lowest();
    std::size_t pointCount = 0;
    for (const auto& loop : loops) {
        for (const auto& wp : loop) {
            const Vec2 p = toLocal(wp);
            vmin = std::min(vmin, p.y);
            vmax = std::max(vmax, p.y);
            ++pointCount;
        }
    }
    if (pointCount == 0 || !(vmax > vmin))
        return out;

    // 从区域内部半行距处开始，避免正好落在边界上。
    bool reverse = false;
    for (double v = vmin + spacing * 0.5; v <= vmax; v += spacing) {
        std::vector<double> crossings;
        for (const auto& loop : loops) {
            if (loop.size() < 3)
                continue;
            for (std::size_t i = 0; i < loop.size(); ++i) {
                const Vec2 p = toLocal(loop[i]);
                const Vec2 q = toLocal(loop[(i + 1) % loop.size()]);
                // 半开区间规则，顶点只计一次。
                if ((p.y <= v && q.y > v) || (q.y <= v && p.y > v)) {
                    const double t = (v - p.y) / (q.y - p.y);
                    crossings.push_back(p.x + t * (q.x - p.x));
                }
            }
        }
        if (crossings.size() < 2)
            continue;
        std::sort(crossings.begin(), crossings.end());
        const std::size_t pairs = crossings.size() / 2;
        for (std::size_t k = 0; k < pairs; ++k) {
            const double x0 = crossings[2 * k];
            const double x1 = crossings[2 * k + 1];
            if (x1 - x0 <= 1e-9)
                continue;
            Vec2 a = toWorld({x0, v});
            Vec2 b = toWorld({x1, v});
            if (zigzag && reverse)
                std::swap(a, b);
            out.push_back({a, b});
        }
        if (zigzag)
            reverse = !reverse;
    }
    return out;
}

} // namespace camx::cam
