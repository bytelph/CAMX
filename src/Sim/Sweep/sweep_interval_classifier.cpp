#include "Sim/Sweep/sweep_interval_classifier.h"

#include <algorithm>
#include <cmath>

namespace camx::sim {
namespace {

// 母线段细分数:圆弧段按此数量细分后再做凸性检查(设计 §5 的 128/段)。
constexpr int kConvexArcSubdiv = 128;

bool onAxis(const Vec2& p, double tol) { return std::fabs(p.x) <= tol; }

} // namespace

bool isProfileConvex(const ToolProfile& profile, double turnTolerance) {
    std::vector<Vec2> pts = buildGeneratrix(profile, kConvexArcSubdiv).points;

    // 去掉相邻重复点(相邻弧/线端点可能存在浮点误差)。
    std::vector<Vec2> poly;
    poly.reserve(pts.size() + 2);
    for (const Vec2& p : pts) {
        if (!poly.empty() && (poly.back() - p).lengthSq() <= turnTolerance * turnTolerance) {
            continue;
        }
        poly.push_back(p);
    }
    if (poly.size() < 3) {
        return false;
    }

    // 与轴闭合:首/尾不在轴上时,追加 (0,last.z) 与 (0,first.z)。
    if (!onAxis(poly.front(), turnTolerance) || !onAxis(poly.back(), turnTolerance)) {
        poly.push_back({0.0, poly.back().y});
        poly.push_back({0.0, poly.front().y});
    }
    if (poly.size() < 3) {
        return false;
    }

    // 有符号面积(shoelace),统一为正向(逆时针)绕序。
    double area2 = 0.0;
    const std::size_t n = poly.size();
    for (std::size_t i = 0; i < n; ++i) {
        const Vec2& a = poly[i];
        const Vec2& b = poly[(i + 1) % n];
        area2 += a.x * b.y - b.x * a.y;
    }
    if (area2 == 0.0) {
        return false; // 退化(共线 / 零面积),不视为凸。
    }
    if (area2 < 0.0) {
        std::reverse(poly.begin(), poly.end());
    }

    // 所有点半径非负。
    for (const Vec2& p : poly) {
        if (p.x < -turnTolerance) {
            return false;
        }
    }

    // 所有相邻边转向一致(正向绕序下叉积 >= 0)。
    for (std::size_t i = 0; i < n; ++i) {
        const Vec2& p0 = poly[i];
        const Vec2& p1 = poly[(i + 1) % n];
        const Vec2& p2 = poly[(i + 2) % n];
        const double e0x = p1.x - p0.x;
        const double e0y = p1.y - p0.y;
        const double e1x = p2.x - p1.x;
        const double e1y = p2.y - p1.y;
        const double crossZ = e0x * e1y - e0y * e1x;
        if (crossZ < -turnTolerance) {
            return false;
        }
    }
    return true;
}

bool isCollinearPosePath(const std::vector<ToolPose>& poses, double collinearEpsilon) {
    if (poses.size() <= 2) return true;
    const Vec3 a = poses.front().tipPosition;
    const Vec3 b = poses.back().tipPosition;
    const Vec3 d = b - a;
    const double len = d.length();
    if (len <= collinearEpsilon) {
        for (const ToolPose& p : poses) {
            if ((p.tipPosition - a).length() > collinearEpsilon) return false;
        }
        return true;
    }
    const Vec3 dir = d / len;
    for (const ToolPose& p : poses) {
        const Vec3 v = p.tipPosition - a;
        const Vec3 perp = v - dir * v.dot(dir);
        if (perp.length() > collinearEpsilon) return false;
    }
    return true;
}

SweepIntervalAnalysis analyzeSweepIntervals(const ToolProfile& profile,
                                            const std::vector<ToolPose>& poses,
                                            double angleEpsilon,
                                            double collinearEpsilon) {
    SweepIntervalAnalysis analysis;
    analysis.profileConvex = isProfileConvex(profile);

    analysis.orientationConstant = false;
    if (!poses.empty()) {
        const Vec3 axis0 = poses.front().toolAxis.normalized();
        analysis.orientationConstant = true;
        for (const ToolPose& pose : poses) {
            const Vec3 axis = pose.toolAxis.normalized();
            const double dot = std::clamp(axis.dot(axis0), -1.0, 1.0);
            if (std::acos(dot) > angleEpsilon) {
                analysis.orientationConstant = false;
                break;
            }
        }
    }

    analysis.collinearPath = isCollinearPosePath(poses, collinearEpsilon);

    analysis.singleIntervalProven = analysis.profileConvex &&
                                    analysis.orientationConstant &&
                                    analysis.collinearPath && !poses.empty();

    if (!analysis.profileConvex) {
        analysis.reason = "non-convex profile";
    } else if (poses.empty()) {
        analysis.reason = "empty pose set";
    } else if (!analysis.orientationConstant) {
        analysis.reason = "rotational motion";
    } else if (!analysis.collinearPath) {
        analysis.reason = "non-collinear tool path";
    }
    return analysis;
}

} // namespace camx::sim
