#include "Sim/generatrix_correct.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace camx::sim {

namespace {

constexpr double kPi = 3.14159265358979323846;

// 一元二次求根(稳定形式),返回是否有实根,x0 <= x1。
bool solveQuadratic(double a, double b, double c, double& x0, double& x1) {
    if (std::fabs(a) <= 1e-30) {
        if (std::fabs(b) <= 1e-30) return false;
        x0 = x1 = -c / b;
        return true;
    }
    double disc = b * b - 4.0 * a * c;
    if (disc < -1e-12) return false;
    if (disc < 0.0) disc = 0.0;
    const double sq = std::sqrt(disc);
    const double q = -0.5 * (b + (b >= 0.0 ? sq : -sq));
    x0 = q / a;
    x1 = (std::fabs(q) > 1e-30) ? c / q : x0;
    if (x0 > x1) std::swap(x0, x1);
    return true;
}

// 圆弧母线段的扫掠角是否包含角 phi(与 generateToolSurfaceMesh 同一约定)。
bool arcAngleContains(const ToolSegment& seg, double phi) {
    const double a0 = std::atan2(seg.p0.y - seg.center.y, seg.p0.x - seg.center.x);
    const double a1 = std::atan2(seg.p1.y - seg.center.y, seg.p1.x - seg.center.x);
    double sweep = a1 - a0;
    if (seg.ccw) {
        if (sweep < 0.0) sweep += 2.0 * kPi;
    } else {
        if (sweep > 0.0) sweep -= 2.0 * kPi;
    }
    double rel = phi - a0;
    if (sweep >= 0.0) {
        while (rel < 0.0) rel += 2.0 * kPi;
        while (rel >= 2.0 * kPi) rel -= 2.0 * kPi;
        return rel <= sweep + 1e-12;
    } else {
        while (rel > 0.0) rel -= 2.0 * kPi;
        while (rel <= -2.0 * kPi) rel += 2.0 * kPi;
        return rel >= sweep - 1e-12;
    }
}

} // namespace

RaySegHit intersectLineRevolute(const ToolSegment& seg, const Vec3& o, const Vec3& d) {
    RaySegHit h;
    const double r0 = seg.p0.x, z0 = seg.p0.y;
    const double r1 = seg.p1.x, z1 = seg.p1.y;
    const double rmin = std::min(r0, r1), rmax = std::max(r0, r1);
    const double zmin = std::min(z0, z1), zmax = std::max(z0, z1);
    const double dz = z1 - z0;
    const double dr = r1 - r0;
    const double eps = 1e-12;

    if (std::fabs(dz) <= eps) {
        // 水平线段 → 圆盘/圆环(z = z0 平面)。旋转后为平面 cap,单交点。
        if (std::fabs(d.z) <= 1e-15) return h;
        const double t = (z0 - o.z) / d.z;
        if (t < 0.0) return h;
        const double x = o.x + d.x * t;
        const double y = o.y + d.y * t;
        const double R = std::sqrt(x * x + y * y);
        if (R >= rmin - eps && R <= rmax + eps) h.add(t);
        return h;
    }

    if (std::fabs(dr) <= eps) {
        // 竖直线段 → 圆柱侧面(r = r0)。
        const double A = d.x * d.x + d.y * d.y;
        if (A <= 1e-30) return h;  // 平行于圆柱轴
        const double B = 2.0 * (o.x * d.x + o.y * d.y);
        const double C = o.x * o.x + o.y * o.y - r0 * r0;
        double t0, t1;
        if (!solveQuadratic(A, B, C, t0, t1)) return h;
        for (double t : {t0, t1}) {
            if (t < 0.0) continue;
            const double z = o.z + d.z * t;
            if (z >= zmin - eps && z <= zmax + eps) h.add(t);
        }
        return h;
    }

    // 斜线段 → 圆台/圆锥侧面(式 4-8~4-11)。
    const double slope = dr / dz;
    const double k = slope * d.z;                                    // 式 4-11 上半
    const double m = slope * (o.z - z0) + r0;                        // 式 4-11 下半
    const double A = d.x * d.x + d.y * d.y - k * k;                  // 式 4-10 a
    const double B = 2.0 * (o.x * d.x + o.y * d.y - k * m);          // 式 4-10 b
    const double C = o.x * o.x + o.y * o.y - m * m;                  // 式 4-10 c

    double t0, t1;
    if (!solveQuadratic(A, B, C, t0, t1)) return h;
    for (double t : {t0, t1}) {
        if (t < 0.0) continue;
        const double z = o.z + d.z * t;
        if (z < zmin - eps || z > zmax + eps) continue;
        const double Rlin = k * t + m;  // 相似三角形给出的 R(须非负,因平方去掉了符号)
        if (Rlin < -eps) continue;
        if (Rlin < rmin - eps || Rlin > rmax + eps) continue;
        h.add(t);
    }
    return h;
}

RaySegHit intersectArcRevolute(const ToolSegment& seg, const Vec3& o, const Vec3& d) {
    RaySegHit h;
    const double cr = seg.center.x;   // 圆心半径(圆环主半径)
    const double ch = seg.center.y;   // 圆心高度
    const double ar = seg.radius;     // 圆弧半径(圆环副半径)

    const double eps = 1e-12;

    // 球面特例(圆心在旋转轴上,cr = 0)。
    if (cr <= eps) {
        const Vec3 oc = {o.x, o.y, o.z - ch};  // 球心 (0,0,ch)
        const double A = d.dot(d);
        const double B = 2.0 * oc.dot(d);
        const double C = oc.dot(oc) - ar * ar;
        double t0, t1;
        if (!solveQuadratic(A, B, C, t0, t1)) return h;
        for (double t : {t0, t1}) {
            if (t < 0.0) continue;
            const double x = o.x + d.x * t;
            const double y = o.y + d.y * t;
            const double z = o.z + d.z * t;
            const double R = std::sqrt(x * x + y * y);
            const double phi = std::atan2(z - ch, R);
            if (arcAngleContains(seg, phi)) h.add(t);
        }
        return h;
    }

    // 一般圆环:g(t) = (z-ch)^2 + (R-cr)^2 - ar^2 = 0(式 4-13)。数值采样 + 二分求根。
    // 由于一元四次(式 4-16)求根在数值上不稳定(论文结论),此处用黄金分割思想的
    // 区间采样 + 二分逼近,再以圆弧扫掠角过滤,效果与论文图 4-17 一致。
    const double maxR = cr + ar;
    const Vec3 center = {0.0, 0.0, ch};
    const double distOC = (o - center).length();
    const double Tmax = maxR + distOC + 1e-6;  // 射线穿过圆环包围球的最远距离

    auto g = [&](double t) {
        const double x = o.x + d.x * t;
        const double y = o.y + d.y * t;
        const double z = o.z + d.z * t;
        const double R = std::sqrt(x * x + y * y);
        const double dzc = z - ch;
        const double drc = R - cr;
        return dzc * dzc + drc * drc - ar * ar;
    };

    const int M = 512;
    const double dt = Tmax / double(M);
    double tPrev = 0.0;
    double gPrev = g(0.0);

    // 记录接近零的采样点(切触)与符号变化区间(根)。
    std::vector<std::pair<double, double>> brackets;
    for (int i = 1; i <= M; ++i) {
        const double t = double(i) * dt;
        const double gt = g(t);
        if (std::fabs(gt) < 1e-9) {
            brackets.emplace_back(t, t);
        } else if (gPrev * gt < 0.0) {
            brackets.emplace_back(tPrev, t);
        }
        tPrev = t;
        gPrev = gt;
    }

    // 每个区间二分精化。
    std::vector<double> roots;
    roots.reserve(4);
    for (const auto& br : brackets) {
        double lo = br.first, hi = br.second;
        if (lo == hi) {
            roots.push_back(lo);
            continue;
        }
        double glo = g(lo), ghi = g(hi);
        if (glo * ghi > 0.0) continue;
        for (int it = 0; it < 80; ++it) {
            const double mid = 0.5 * (lo + hi);
            const double gm = g(mid);
            if (glo * gm <= 0.0) {
                hi = mid;
                ghi = gm;
            } else {
                lo = mid;
                glo = gm;
            }
        }
        roots.push_back(0.5 * (lo + hi));
    }

    std::sort(roots.begin(), roots.end());
    double prev = -1e30;
    for (double t : roots) {
        if (t < 0.0) continue;
        if (t - prev < 1e-9) continue;  // 去重
        prev = t;
        const double x = o.x + d.x * t;
        const double y = o.y + d.y * t;
        const double z = o.z + d.z * t;
        const double R = std::sqrt(x * x + y * y);
        const double phi = std::atan2(z - ch, R - cr);
        if (arcAngleContains(seg, phi)) h.add(t);
    }
    return h;
}

RaySegHit intersectToolAnalytic(const Tool& tool, const Vec3& rayO, const Vec3& rayD) {
    std::vector<double> ts;
    for (const auto& seg : tool.profile) {
        const RaySegHit hh = seg.isLine() ? intersectLineRevolute(seg, rayO, rayD)
                                          : intersectArcRevolute(seg, rayO, rayD);
        if (hh.hit) {
            if (hh.tNear == hh.tFar) {
                ts.push_back(hh.tNear);
            } else {
                ts.push_back(hh.tNear);
                ts.push_back(hh.tFar);
            }
        }
    }

    if (ts.empty()) return {};

    std::sort(ts.begin(), ts.end());
    double prev = -1e30;
    std::vector<double> uniq;
    for (double t : ts) {
        if (t - prev > 1e-9) uniq.push_back(t);
        prev = t;
    }

    RaySegHit out;
    if (uniq.size() == 1) {
        out.add(uniq[0]);
        return out;
    }
    if (uniq.size() >= 2) {
        out.tNear = uniq.front();
        out.tFar = uniq.back();
        out.hit = true;
    }
    return out;
}

SweptDepth sampleSweptDepthAnalytic(const Tool& tool, const Posture& last,
                                    const Posture& target, const TriDexelModel& model,
                                    Dir dir, double k) {
    SweptDepth out;
    out.dir = dir;
    out.modelBox = model.bounds();
    const DexelArray& arr = model.array(dir);
    out.N = arr.N;
    out.unitLength = arr.unitLength;

    const SweepSampleSetup setup = prepareSweepSample(tool, last, target, model, dir, k);
    out.range = setup.range;
    const int w = out.range.w;
    const int h = out.range.h;
    if (w <= 0 || h <= 0) return out;

    out.depth.assign(std::size_t(w) * std::size_t(h), {+1e30f, -1e30f});

    const int depthAxis = setup.depthAxis;
    std::vector<Mat4> invs = setup.matrices;
    for (auto& m : invs) m = invertModelMatrix(m);

    for (int b = 0; b < h; ++b) {
        for (int a = 0; a < w; ++a) {
            const int gi = out.range.minA + a;
            const int gj = out.range.minB + b;
            const Vec3 worldO = arr.rayOrigin(gi, gj);
            Vec3 worldD{};
            worldD[depthAxis] = 1.0;

            double tMin = std::numeric_limits<double>::infinity();
            double tMax = -std::numeric_limits<double>::infinity();

            for (const auto& inv : invs) {
                const Vec3 localO = transformPoint(inv, worldO);
                const Vec3 localD = transformDirection(inv, worldD).normalized();
                const RaySegHit hit = intersectToolAnalytic(tool, localO, localD);
                if (hit.hit && hit.tFar > hit.tNear) {
                    tMin = std::min(tMin, hit.tNear);
                    tMax = std::max(tMax, hit.tFar);
                }
            }

            if (tMax >= tMin) {
                out.depth[std::size_t(a) + std::size_t(b) * w] = {
                    float(worldO[depthAxis] + tMin), float(worldO[depthAxis] + tMax)};
            }
        }
    }
    return out;
}

} // namespace camx::sim
