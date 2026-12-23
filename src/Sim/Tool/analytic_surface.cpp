#include "Sim/Tool/analytic_surface.h"

#include <algorithm>
#include <cmath>

namespace camx::sim {

namespace {

// 求 a t^2 + b t + c = 0 的实根(升序写入 r0/r1,返回根数)。a≈0 退化为线性。
int solveQuadratic(double a, double b, double c, double& r0, double& r1) {
    if (std::fabs(a) < 1e-18) {
        if (std::fabs(b) < 1e-18) {
            return 0;
        }
        r0 = -c / b;
        return 1;
    }
    double disc = b * b - 4.0 * a * c;
    if (disc < -1e-20) {
        return 0;
    }
    if (disc < 0.0) {
        disc = 0.0;
    }
    const double sq = std::sqrt(disc);
    // 数值稳定求根:q = -0.5*(b + sign(b)*sqrt(disc)),根 = q/a 与 c/q(避免相减抵消)。
    const double q = -0.5 * (b + (b >= 0.0 ? sq : -sq));
    double x0 = q / a;
    double x1;
    if (std::fabs(q) > 1e-300) {
        x1 = c / q;
    } else {
        // q≈0 => b≈0,两根互为相反数。
        const double t = std::sqrt(std::max(0.0, -c / a));
        x0 = -t;
        x1 = t;
    }
    if (x0 > x1) {
        std::swap(x0, x1);
    }
    r0 = x0;
    r1 = x1;
    return 2;
}

// 从候选根列表里选离 tGuess 最近的有效根。
// 注意:t 是沿深度轴的世界坐标(射线起点深度分量为 0,方向 +轴),毛坯可位于
// 负坐标区域,负根同样是有效交点,不能按 t>=0 过滤。
bool nearestRoot(const double* roots, int count, double tGuess, double& tOut) {
    bool any = false;
    double best = 0.0;
    double bestDist = 0.0;
    for (int i = 0; i < count; ++i) {
        if (!std::isfinite(roots[i])) {
            continue;
        }
        const double d = std::fabs(roots[i] - tGuess);
        if (!any || d < bestDist) {
            any = true;
            best = roots[i];
            bestDist = d;
        }
    }
    if (any) {
        tOut = best;
    }
    return any;
}

} // namespace

bool intersectRevolvedLine(const ProfileSegment& seg, const Vec3& O, const Vec3& D,
                           double tGuess, double& tOut, const AnalyticConfig& cfg) {
    const double zLo = std::min(seg.z0, seg.z1);
    const double zHi = std::max(seg.z0, seg.z1);
    const double rLo = std::min(seg.r0, seg.r1);
    const double rHi = std::max(seg.r0, seg.r1);

    double roots[2];
    int count = 0;

    if (std::fabs(seg.z1 - seg.z0) < cfg.rangeEpsilon) {
        // 水平母线 → 圆盘(或环形盘)平面 z = z0。
        if (std::fabs(D.z) < 1e-18) {
            return false;
        }
        const double t = (seg.z0 - O.z) / D.z;
        const double x = O.x + t * D.x;
        const double y = O.y + t * D.y;
        const double r2 = x * x + y * y;
        if (r2 >= rLo * rLo - cfg.rangeEpsilon && r2 <= rHi * rHi + cfg.rangeEpsilon) {
            roots[0] = t;
            count = 1;
        }
    } else {
        // 斜/竖直母线 → 圆锥台侧面 r(z) = m z + c(竖直时 m=0 退化为圆柱)。
        const double m = (seg.r1 - seg.r0) / (seg.z1 - seg.z0);
        const double c = seg.r0 - m * seg.z0;
        // 方程: x^2 + y^2 = (m z + c)^2,代入射线 O + t D。
        const double A = D.x * D.x + D.y * D.y - m * m * D.z * D.z;
        const double B = 2.0 * (O.x * D.x + O.y * D.y) -
                         2.0 * m * D.z * (m * O.z + c);
        const double C = O.x * O.x + O.y * O.y - (m * O.z + c) * (m * O.z + c);
        double r0 = 0.0, r1 = 0.0;
        const int n = solveQuadratic(A, B, C, r0, r1);
        for (int i = 0; i < n; ++i) {
            const double t = i == 0 ? r0 : r1;
            const double z = O.z + t * D.z;
            if (z >= zLo - cfg.rangeEpsilon && z <= zHi + cfg.rangeEpsilon) {
                roots[count++] = t;
            }
        }
    }

    return nearestRoot(roots, count, tGuess, tOut);
}

bool intersectRevolvedArc(const ProfileSegment& seg, const Vec3& O, const Vec3& D,
                          double tGuess, double& tOut, const AnalyticConfig& cfg) {
    const double R = seg.centerR;
    const double zc = seg.centerZ;
    const double r = seg.radius;
    const double phiLo = seg.startAngle;
    const double phiHi = seg.endAngle;

    double roots[2];
    int count = 0;

    if (R < cfg.rangeEpsilon) {
        // 球面: x^2 + y^2 + (z - zc)^2 = r^2。令 q = O - (0,0,zc),|q + t D|^2 = r^2。
        const Vec3 q{O.x, O.y, O.z - zc};
        const double a = D.dot(D);
        const double b = 2.0 * q.dot(D);
        const double c = q.dot(q) - r * r;
        double r0 = 0.0, r1 = 0.0;
        const int n = solveQuadratic(a, b, c, r0, r1);
        for (int i = 0; i < n; ++i) {
            const double t = i == 0 ? r0 : r1;
            const double x = O.x + t * D.x;
            const double y = O.y + t * D.y;
            const double z = O.z + t * D.z;
            const double rho = std::sqrt(x * x + y * y);
            const double phi = std::atan2(z - zc, rho);
            if (phi >= phiLo - cfg.angleEpsilon && phi <= phiHi + cfg.angleEpsilon) {
                roots[count++] = t;
            }
        }
        return nearestRoot(roots, count, tGuess, tOut);
    }

    // 环面(四次方程,论文建议有界区间数值迭代): (ρ - R)^2 + (z - zc)^2 = r^2。
    // 以离散网格深度 tGuess 为初值做 Newton 迭代(凹/凸一侧收敛)。
    double t = tGuess;
    bool converged = false;
    for (int i = 0; i < cfg.torusIterations; ++i) {
        const double x = O.x + t * D.x;
        const double y = O.y + t * D.y;
        const double z = O.z + t * D.z;
        const double rho2 = x * x + y * y;
        const double rho = std::sqrt(rho2);
        if (rho < 1e-12) {
            return false; // 靠近刀轴,ρ' 无定义
        }
        const double dr = rho - R;
        const double dz = z - zc;
        const double F = dr * dr + dz * dz - r * r;
        const double rhoPrime = (x * D.x + y * D.y) / rho;
        const double Fprime = 2.0 * dr * rhoPrime + 2.0 * dz * D.z;
        if (std::fabs(Fprime) < 1e-18) {
            break;
        }
        const double dt = F / Fprime;
        t -= dt;
        if (!std::isfinite(t)) {
            break;
        }
        if (std::fabs(dt) < cfg.rangeEpsilon) {
            converged = true;
            break;
        }
    }
    // 收敛后仍须落在母线段的 φ 范围内(排除环面另一支)。
    {
        const double x = O.x + t * D.x;
        const double y = O.y + t * D.y;
        const double z = O.z + t * D.z;
        const double rho = std::sqrt(x * x + y * y);
        const double dr = rho - R;
        const double dz = z - zc;
        const double F = dr * dr + dz * dz - r * r;
        const double phi = std::atan2(dz, dr);
        if (std::fabs(F) <= cfg.torusValueTol &&
            phi >= phiLo - cfg.angleEpsilon && phi <= phiHi + cfg.angleEpsilon) {
            tOut = t;
            return true;
        }
    }
    (void)converged;
    return false;
}

bool intersectRevolvedSegmentNear(const ProfileSegment& seg, const Vec3& O, const Vec3& D,
                                  double tGuess, double& tOut, const AnalyticConfig& cfg) {
    if (seg.type == ProfileSegmentType::Line) {
        return intersectRevolvedLine(seg, O, D, tGuess, tOut, cfg);
    }
    return intersectRevolvedArc(seg, O, D, tGuess, tOut, cfg);
}

} // namespace camx::sim
