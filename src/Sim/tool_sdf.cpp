#include "Sim/tool_sdf.h"

#include <cmath>
#include <limits>
#include <vector>

namespace camx::sim {

namespace {

constexpr double kPi = 3.14159265358979323846;

// 归一化角度到 [0, 2π)
double normAngle(double a) {
    const double tpi = 2.0 * kPi;
    a = std::fmod(a, tpi);
    if (a < 0.0) a += tpi;
    return a;
}

// 点到线段的距离
double distPointSegment2D(const Vec2& q, const Vec2& a, const Vec2& b) {
    const Vec2 ab = b - a;
    const Vec2 aq = q - a;
    const double lenSq = ab.lengthSq();
    if (lenSq < 1e-30) return aq.length();
    double t = ab.dot(aq) / lenSq;
    t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
    const Vec2 closest = a + ab * t;
    return (q - closest).length();
}

// 点到圆弧的距离
double distPointArc2D(const Vec2& q, const Vec2& c, double radius, const Vec2& p0,
                      const Vec2& p1, bool ccw) {
    const Vec2 d = q - c;
    const double dist = d.length();
    if (dist < 1e-12) return radius;  // 查询点恰在圆心

    const double aq = std::atan2(d.y, d.x);
    const double a0 = std::atan2(p0.y - c.y, p0.x - c.x);
    const double a1 = std::atan2(p1.y - c.y, p1.x - c.x);
    const double sweep = ccw ? normAngle(a1 - a0) : normAngle(a0 - a1);
    const double rel = ccw ? normAngle(aq - a0) : normAngle(a0 - aq);

    if (rel <= sweep) return std::fabs(dist - radius);  // 在圆弧张角内
    return std::min((q - p0).length(), (q - p1).length());  // 取两端点较近者
}

// 点在凸多边形内(母线为 CCW 走向):对每条边(含末点回起点)q 均应在边左侧。
// 多边形为 makeTool 预建缓存的 profilePolygon(零分配,热路径上避免反复细分 + 分配)。
bool pointInsideRegion2D(const Vec2& q, const Tool& tool) {
    const std::vector<Vec2>& poly = tool.profilePolygon;
    const size_t n = poly.size();
    if (n < 3) return false;
    for (size_t i = 0; i < n; ++i) {
        const Vec2 a = poly[i];
        const Vec2 b = poly[(i + 1) % n];
        const Vec2 e = b - a;         // 边向量
        const Vec2 qv = q - a;        // 查询点相对边起点
        const double cross = e.x * qv.y - e.y * qv.x;
        if (cross < 0.0) return false;  // 在边右侧 -> 外部
    }
    return true;
}

} // namespace

double toolSdf(const Tool& tool, const Vec3& p) {
    if (tool.profile.empty()) return std::numeric_limits<double>::infinity();

    // 降维到 (ρ, z)
    const double rho = std::sqrt(p.x * p.x + p.y * p.y);
    const Vec2 q{rho, p.z};

    // 无向距离 = 到母线上各段的最小距离(母线即刀具表面,不含旋转轴)
    double dmin = std::numeric_limits<double>::infinity();
    for (const ToolSegment& s : tool.profile) {
        const double d = s.isLine()
                             ? distPointSegment2D(q, s.p0, s.p1)
                             : distPointArc2D(q, s.center, s.radius, s.p0, s.p1, s.ccw);
        if (d < dmin) dmin = d;
    }

    return pointInsideRegion2D(q, tool) ? -dmin : dmin;
}

} // namespace camx::sim
