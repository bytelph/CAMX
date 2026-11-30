#include "Sim/distance_field.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace camx::sim {

namespace {

// 三角形上最近点(Christer Ericson, Real-Time Collision Detection, §5.1.5)
Vec3 closestPointOnTriangle(const Vec3& p, const Vec3& a, const Vec3& b,
                            const Vec3& c) {
    const Vec3 ab = b - a;
    const Vec3 ac = c - a;
    const Vec3 ap = p - a;

    const double d1 = ab.dot(ap);
    const double d2 = ac.dot(ap);
    if (d1 <= 0.0 && d2 <= 0.0) return a;  // 重心坐标 (1,0,0)

    const Vec3 bp = p - b;
    const double d3 = ab.dot(bp);
    const double d4 = ac.dot(bp);
    if (d3 >= 0.0 && d4 <= d3) return b;  // (0,1,0)

    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        const double v = d1 / (d1 - d3);
        return a + ab * v;  // 边 AB
    }

    const Vec3 cp = p - c;
    const double d5 = ab.dot(cp);
    const double d6 = ac.dot(cp);
    if (d6 >= 0.0 && d5 <= d6) return c;  // (0,0,1)

    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        const double w = d2 / (d2 - d6);
        return a + ac * w;  // 边 AC
    }

    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + (c - b) * w;  // 边 BC
    }

    const double denom = 1.0 / (va + vb + vc);
    const double v = vb * denom;
    const double w = vc * denom;
    return a + ab * v + ac * w;  // 面内
}

} // namespace

double pointTriangleDistance(const Vec3& p, const Vec3& v0, const Vec3& v1,
                             const Vec3& v2) {
    return (p - closestPointOnTriangle(p, v0, v1, v2)).length();
}

bool rayTriangleIntersect(const Vec3& origin, const Vec3& dir, const Vec3& v0,
                          const Vec3& v1, const Vec3& v2, double* t) {
    const double detEps = 1e-12;
    const Vec3 e1 = v1 - v0;
    const Vec3 e2 = v2 - v0;
    const Vec3 pvec = dir.cross(e2);
    const double det = e1.dot(pvec);
    if (std::fabs(det) < detEps) return false;

    const double invDet = 1.0 / det;
    const Vec3 tvec = origin - v0;
    const double u = tvec.dot(pvec) * invDet;
    // 重心坐标用容差:接受「恰在顶点/棱上」的命中。射线精确穿过共享顶点时,数值误差会使
    // 某侧三角形给出 u/v 恰在 0 或 1 上(±1e-16),若用严格 u>1 会漏判该交点,导致奇偶计数错误。
    // 顶点/棱共享造成的多重计数由 Dexel 去重消除;pointInsideMesh 用「一般方向」射线天然规避。
    const double baryEps = 1e-9;
    if (u < -baryEps || u > 1.0 + baryEps) return false;

    const Vec3 qvec = tvec.cross(e1);
    const double v = dir.dot(qvec) * invDet;
    if (v < -baryEps || u + v > 1.0 + baryEps) return false;

    const double tt = e2.dot(qvec) * invDet;
    if (tt < 0.0) return false;  // 仅接受沿射线正方向
    if (t) *t = tt;
    return true;
}

bool pointInsideMesh(const TriMesh& mesh, const Vec3& p) {
    // 用非轴向的"一般方向"射线,避免射线与体素棱 / 三角化边共线,
    // 导致同一交点被相邻三角形重复计数(奇偶性错误)。
    const Vec3 dir = Vec3(1.0, 0.37413, 0.61258).normalized();
    int hits = 0;
    for (const auto& tri : mesh.triangles) {
        double t = 0;
        if (rayTriangleIntersect(p, dir, mesh.vertices[tri[0]],
                                 mesh.vertices[tri[1]], mesh.vertices[tri[2]],
                                 &t)) {
            ++hits;
        }
    }
    return (hits & 1) != 0;
}

double signedDistance(const TriMesh& mesh, const Vec3& p) {
    double dmin = std::numeric_limits<double>::infinity();
    for (const auto& tri : mesh.triangles) {
        const double d = pointTriangleDistance(
            p, mesh.vertices[tri[0]], mesh.vertices[tri[1]],
            mesh.vertices[tri[2]]);
        if (d < dmin) dmin = d;
    }
    return pointInsideMesh(mesh, p) ? -dmin : dmin;
}

} // namespace camx::sim
