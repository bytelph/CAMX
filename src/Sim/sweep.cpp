#include "Sim/sweep.h"

#include "Sim/tool_sdf.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace camx::sim {

namespace {

// 找一个与 v 正交的单位向量(v 非零):取 v 分量绝对值最小的坐标轴做叉乘,保证叉乘模长最大。
Vec3 orthogonalUnit(const Vec3& v) {
    const Vec3 ax = (std::fabs(v.x) <= std::fabs(v.y) && std::fabs(v.x) <= std::fabs(v.z))
                        ? Vec3{1, 0, 0}
                        : (std::fabs(v.y) <= std::fabs(v.z) ? Vec3{0, 1, 0} : Vec3{0, 0, 1});
    return v.cross(ax).normalized();
}

// 位姿插值:位置线性,刀轴用 SLERP(最短弧,角度均匀)。5 轴大角度刀轴变化下仍保持单位长度与正确包络。
Posture slerpPosture(const Posture& a, const Posture& b, double t) {
    Posture r;
    r.position = a.position + (b.position - a.position) * t;
    r.direction = slerpDirection(a.direction, b.direction, t);
    return r;
}

// 位姿插值(式 3-20/4-23):位置线性;刀轴按选项 LERP(默认)/SLERP。
// 注意:LERP 与 SLERP 的刀轴沿同一条大圆弧,仅参数化不同 → 扫掠体几何相同。
Posture interpolatePosture(const Posture& a, const Posture& b, double t, bool slerp) {
    return slerp ? slerpPosture(a, b, t) : lerpPosture(a, b, t);
}

// 扫掠采样步数:同时考虑刀尖位移与刀轴转角(以 charRadius 为臂长换算弧长),
// 避免纯旋转(刀尖几乎不动)时欠采样、漏掉扫掠包络。保留供 M5(TriDexel 实例化渲染)。
int sweepSamples(const Posture& a, const Posture& b, double stepSize, double charRadius) {
    const double dist = (b.position - a.position).length();
    const double d = std::clamp(a.direction.normalized().dot(b.direction.normalized()), -1.0, 1.0);
    const double angle = std::acos(d);
    const double arc = charRadius * angle;
    const double total = std::max(dist, arc);
    const double s = std::max(stepSize, 1e-12);
    return std::max(1, int(std::ceil(total / s)));
}

// 黄金分割(0.618)求 f 在 [a,b] 上的最小值;要求 f 在 [a,b] 上单峰。
// tol 为最终区间宽度;返回最小点 t*。这是论文「黄金比例搜索」的迭代细化。
template <typename F>
double goldenSectionMin(const F& f, double a, double b, double tol) {
    const double phi = (std::sqrt(5.0) - 1.0) / 2.0;  // 0.618...
    double x1 = b - phi * (b - a);
    double x2 = a + phi * (b - a);
    double f1 = f(x1);
    double f2 = f(x2);
    while (b - a > tol) {
        if (f1 < f2) {
            b = x2;
            x2 = x1;
            f2 = f1;
            x1 = b - phi * (b - a);
            f1 = f(x1);
        } else {
            a = x1;
            x1 = x2;
            f1 = f2;
            x2 = a + phi * (b - a);
            f2 = f(x2);
        }
    }
    return 0.5 * (a + b);
}

} // namespace

Vec3 slerpDirection(const Vec3& a, const Vec3& b, double t) {
    const Vec3 ua = a.normalized();
    const Vec3 ub = b.normalized();
    const double d = std::clamp(ua.dot(ub), -1.0, 1.0);
    const double angle = std::acos(d);
    if (angle < 1e-12) return ua;  // 平行:方向不变

    Vec3 axis = ua.cross(ub);
    if (axis.lengthSq() < 1e-24) {
        axis = orthogonalUnit(ua);  // 反平行:最短弧不唯一,任取正交轴
    } else {
        axis = axis.normalized();
    }

    const double theta = angle * t;
    // axis ⊥ ua,故 Rodrigues 第三项 axis·(axis·ua) 为 0,退化为绕正交轴旋转。
    return ua * std::cos(theta) + axis.cross(ua) * std::sin(theta);
}

double toolSdfAtPose(const Tool& tool, const Posture& pose, const Vec3& worldP) {
    const Vec3 d = worldP - pose.position;
    const double zLocal = d.dot(pose.direction);
    const Vec3 radial = d - pose.direction * zLocal;
    const double rho = radial.length();
    // 回转对称:可把径向分量放在局部 +X,仅需 (rho, zLocal)
    return toolSdf(tool, Vec3{rho, 0.0, zLocal});
}

double sweptToolSdf(const Tool& tool, const Posture& from, const Posture& to,
                    double stepSize, const Vec3& worldP, bool slerpDirections) {
    auto f = [&](double t) {
        const Posture pose = interpolatePosture(from, to, t, slerpDirections);
        return toolSdfAtPose(tool, pose, worldP);
    };

    // 少量粗扫描:定位 Tool_SDF(t) 的各局部极小(论文「非严格单峰」的多峰情形)。
    // 步数取旧均匀采样密度并夹在 [8,32];精度由黄金分割保证,与 stepSize 解耦。
    const int nFull = sweepSamples(from, to, stepSize, tool.diameter / 2.0);
    const int nCoarse = std::max(8, std::min(32, nFull));

    // 粗扫描样本存栈数组(最多 33 个),避免每体素热路径上的堆分配抖动。
    double fv[33];
    for (int i = 0; i <= nCoarse; ++i)
        fv[i] = f(double(i) / double(nCoarse));

    const double inf = std::numeric_limits<double>::infinity();
    double dmin = inf;

    // 对每个局部极小(含端点),在相邻采样点围成的区间内黄金分割细化,取全局最小。
    int prevMin = -2;  // 上一局部极小索引,用于跳过平坦谷中相邻的重复极小
    for (int i = 0; i <= nCoarse; ++i) {
        const double fl = (i > 0) ? fv[i - 1] : inf;
        const double fr = (i < nCoarse) ? fv[i + 1] : inf;
        if (fv[i] > fl || fv[i] > fr) continue;  // 非局部极小
        if (i == prevMin + 1) continue;  // 相邻重复极小(平坦谷),前一个区间已覆盖
        prevMin = i;

        const double a = (i > 0) ? double(i - 1) / double(nCoarse) : 0.0;
        const double b = (i < nCoarse) ? double(i + 1) / double(nCoarse) : 1.0;
        const double tmin = goldenSectionMin(f, a, b, 1e-6);
        dmin = std::min(dmin, f(tmin));
    }

    // 防御:端点亦为候选(理论上已由区间覆盖),确保不高于真值。
    dmin = std::min({dmin, f(0.0), f(1.0)});
    return dmin;
}

Aabb sweptToolBounds(const Tool& tool, const Posture& from, const Posture& to,
                     double stepSize, bool slerpDirections) {
    const double R = tool.diameter / 2.0;
    const int n = sweepSamples(from, to, stepSize, R);

    Aabb out;
    bool first = true;
    for (int i = 0; i <= n; ++i) {
        const Posture pose = interpolatePosture(from, to, double(i) / double(n), slerpDirections);
        const Vec3 tip = pose.position;
        const Vec3 top = tip + pose.direction * tool.length;

        Aabb tb;
        tb.min.x = std::min(tip.x, top.x) - R;
        tb.max.x = std::max(tip.x, top.x) + R;
        tb.min.y = std::min(tip.y, top.y) - R;
        tb.max.y = std::max(tip.y, top.y) + R;
        tb.min.z = std::min(tip.z, top.z) - R;
        tb.max.z = std::max(tip.z, top.z) + R;

        if (first) {
            out = tb;
            first = false;
        } else {
            out.min.x = std::min(out.min.x, tb.min.x);
            out.min.y = std::min(out.min.y, tb.min.y);
            out.min.z = std::min(out.min.z, tb.min.z);
            out.max.x = std::max(out.max.x, tb.max.x);
            out.max.y = std::max(out.max.y, tb.max.y);
            out.max.z = std::max(out.max.z, tb.max.z);
        }
    }
    return out;
}

} // namespace camx::sim
