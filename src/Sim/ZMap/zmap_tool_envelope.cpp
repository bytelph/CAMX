#include "Sim/ZMap/zmap_tool_envelope.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace camx::sim {

namespace {

constexpr double kTwoPi = 6.28318530717958647692;

bool angleInArcRange(double angle, double start, double end) {
    // 把 angle 平移 2π 的整数倍落入 [start, end]（start < end）。
    const double eps = 1e-12;
    if (angle < start - eps) {
        const double k = std::ceil((start - eps - angle) / kTwoPi);
        angle += k * kTwoPi;
    } else if (angle > end + eps) {
        const double k = std::floor((angle - end - eps) / kTwoPi);
        angle -= k * kTwoPi;
    }
    return angle >= start - eps && angle <= end + eps;
}

double lineZAtRadius(const ProfileSegment& s, double r, double& best) {
    const double dr = s.r1 - s.r0;
    if (std::fabs(dr) < 1e-12) {
        if (std::fabs(r - s.r0) <= 1e-9) best = std::min(best, std::min(s.z0, s.z1));
        return best;
    }
    const double t = (r - s.r0) / dr;
    if (t >= -1e-9 && t <= 1.0 + 1e-9) {
        const double z = s.z0 + (s.z1 - s.z0) * std::clamp(t, 0.0, 1.0);
        best = std::min(best, z);
    }
    return best;
}

double arcZAtRadius(const ProfileSegment& s, double r, double& best) {
    if (s.radius <= 0.0) return best;
    const double c = (r - s.centerR) / s.radius;
    if (c < -1.0 - 1e-9 || c > 1.0 + 1e-9) return best;
    const double cClamped = std::clamp(c, -1.0, 1.0);
    const double a0 = std::acos(cClamped);
    for (double a : {a0, -a0}) {
        if (!angleInArcRange(a, s.startAngle, s.endAngle)) continue;
        const double z = s.centerZ + s.radius * std::sin(a);
        best = std::min(best, z);
    }
    return best;
}

} // namespace

namespace {

// 自适应 LUT 的目标最大插值误差（mm）。
constexpr double kLutTolerance = 1e-7;

} // namespace

ZMapToolEnvelope::ZMapToolEnvelope(const ToolProfile& profile) : profile_(profile) {
    const Generatrix gen = buildGeneratrix(profile_, arcSubdiv_);
    if (gen.points.empty()) return;
    maxRadius_ = 0.0;
    minLowerZ_ = std::numeric_limits<double>::infinity();
    for (const Vec2& p : gen.points) {
        maxRadius_ = std::max(maxRadius_, p.x);
        minLowerZ_ = std::min(minLowerZ_, p.y);
    }
    if (!std::isfinite(minLowerZ_)) minLowerZ_ = 0.0;
    buildLut();
}

double ZMapToolEnvelope::exactLowerZ(double r) const {
    if (!valid() || r < -1e-9 || r > maxRadius_ + 1e-9) {
        return std::numeric_limits<double>::infinity();
    }
    const double rr = std::max(0.0, r);
    double best = std::numeric_limits<double>::infinity();
    for (const ProfileSegment& s : profile_.segments) {
        if (s.type == ProfileSegmentType::Line) {
            lineZAtRadius(s, rr, best);
        } else {
            arcZAtRadius(s, rr, best);
        }
    }
    return best;
}

void ZMapToolEnvelope::buildLut() {
    lutR_.clear();
    lutZ_.clear();
    lutBucketStart_.clear();
    lutBucketInvWidth_ = 0.0;
    specialPoints_.clear();
    if (!valid()) return;

    const double R = maxRadius_;

    // 半径方向竖直母线段只在精确半径处贡献高度，无法用连续表表达；
    // 检测与左右极限不一致的孤立跳变点，查找时单独回退精确求值。
    for (const ProfileSegment& s : profile_.segments) {
        if (s.type != ProfileSegmentType::Line || std::fabs(s.r1 - s.r0) >= 1e-12) {
            continue;
        }
        const double rs = s.r0;
        if (rs <= 1e-9 || rs >= R - 1e-9) continue;
        const double zs = exactLowerZ(rs);
        const double zl = exactLowerZ(rs - 1e-8);
        const double zr = exactLowerZ(rs + 1e-8);
        const bool finite = std::isfinite(zs) && std::isfinite(zl) && std::isfinite(zr);
        if (!finite || std::fabs(zs - zl) > kLutTolerance ||
            std::fabs(zs - zr) > kLutTolerance) {
            specialPoints_.push_back({rs, zs});
        }
    }

    // 初始断点：端点 + 母线段在半径方向的端点/极值（圆弧切线竖直处为插值误差
    // 峰值，单独布点让自适应从那里加密）。
    std::vector<double> seeds;
    seeds.reserve(4 + profile_.segments.size() * 4);
    seeds.push_back(0.0);
    seeds.push_back(R);
    auto addSeed = [&](double r) {
        if (r > 0.0 && r < R) seeds.push_back(r);
    };
    for (const ProfileSegment& s : profile_.segments) {
        if (s.type == ProfileSegmentType::Line) {
            addSeed(s.r0);
            addSeed(s.r1);
        } else {
            addSeed(s.centerR + s.radius * std::cos(s.startAngle));
            addSeed(s.centerR + s.radius * std::cos(s.endAngle));
            addSeed(s.centerR - s.radius);
            addSeed(s.centerR + s.radius);
        }
    }
    std::sort(seeds.begin(), seeds.end());
    std::vector<double> uniq;
    uniq.reserve(seeds.size());
    for (double r : seeds) {
        if (uniq.empty() || r - uniq.back() > 1e-12 * std::max(1.0, R)) {
            uniq.push_back(r);
        }
    }
    uniq.back() = R; // 数值上保证覆盖到最大半径

    struct Interval {
        double a = 0.0, b = 0.0, fa = 0.0, fb = 0.0;
        int depth = 0;
    };
    std::vector<Interval> stack;
    stack.reserve(uniq.size() * 2);
    for (std::size_t i = 0; i + 1 < uniq.size(); ++i) {
        const double a = uniq[i];
        const double b = uniq[i + 1];
        if (b - a <= 1e-12 * std::max(1.0, R)) continue;
        stack.push_back({a, b, exactLowerZ(a), exactLowerZ(b), 0});
    }
    if (stack.empty()) stack.push_back({0.0, R, exactLowerZ(0.0), exactLowerZ(R), 0});

    std::vector<Interval> leaves;
    leaves.reserve(1024);
    const double minSpan = 1e-14 * std::max(1.0, R);
    constexpr int kMaxDepth = 60;
    while (!stack.empty()) {
        const Interval iv = stack.back();
        stack.pop_back();
        const double span = iv.b - iv.a;
        const double fa = iv.fa;
        const double fb = iv.fb;
        if (!std::isfinite(fa) || !std::isfinite(fb) || span <= minSpan ||
            iv.depth >= kMaxDepth) {
            leaves.push_back(iv);
            continue;
        }
        const double m = 0.5 * (iv.a + iv.b);
        const double q1 = iv.a + 0.25 * span;
        const double q3 = iv.a + 0.75 * span;
        const double fm = exactLowerZ(m);
        const double fq1 = exactLowerZ(q1);
        const double fq3 = exactLowerZ(q3);
        if (!std::isfinite(fm) || !std::isfinite(fq1) || !std::isfinite(fq3)) {
            leaves.push_back(iv);
            continue;
        }
        const double slope = fb - fa;
        const double err = std::max(
            std::fabs(fm - (fa + 0.5 * slope)),
            std::max(std::fabs(fq1 - (fa + 0.25 * slope)),
                     std::fabs(fq3 - (fa + 0.75 * slope))));
        if (err <= kLutTolerance) {
            leaves.push_back(iv);
            continue;
        }
        stack.push_back({m, iv.b, fm, fb, iv.depth + 1});
        stack.push_back({iv.a, m, fa, fm, iv.depth + 1});
    }
    std::sort(leaves.begin(), leaves.end(),
              [](const Interval& x, const Interval& y) { return x.a < y.a; });

    lutR_.reserve(leaves.size() + 1);
    lutZ_.reserve(leaves.size() + 1);
    for (std::size_t i = 0; i < leaves.size(); ++i) {
        if (i == 0) {
            lutR_.push_back(leaves[i].a);
            lutZ_.push_back(leaves[i].fa);
        }
        lutR_.push_back(leaves[i].b);
        lutZ_.push_back(leaves[i].fb);
    }
    const std::size_t n = lutR_.size();
    if (n < 2) return;

    // 均匀桶目录：O(1) 定位起始区间，再线性前进少量区间。
    std::size_t buckets = n / 4;
    buckets = std::clamp<std::size_t>(buckets, 1, 256);
    lutBucketStart_.resize(buckets);
    lutBucketInvWidth_ = static_cast<double>(buckets) / R;
    for (std::size_t b = 0; b < buckets; ++b) {
        const double start = R * static_cast<double>(b) / static_cast<double>(buckets);
        auto it = std::upper_bound(lutR_.begin(), lutR_.end(), start);
        std::size_t idx = static_cast<std::size_t>(it - lutR_.begin());
        idx = idx > 0 ? idx - 1 : 0;
        if (idx + 1 >= n) idx = n - 2;
        lutBucketStart_[b] = static_cast<std::uint32_t>(idx);
    }
}

double ZMapToolEnvelope::lowerZ(double r) const {
    if (!valid() || r < -1e-9 || r > maxRadius_ + 1e-9) {
        return std::numeric_limits<double>::infinity();
    }
    // 超出最大半径的边界容差范围、孤立跳变点：走解析精确求值（极低频）。
    if (r > maxRadius_) return exactLowerZ(r);
    if (!specialPoints_.empty()) {
        for (const SpecialPoint& sp : specialPoints_) {
            if (std::fabs(r - sp.r) <= 1e-9) return exactLowerZ(r);
        }
    }
    if (lutR_.size() < 2) return exactLowerZ(r);

    const double rc = std::max(0.0, r);
    const std::size_t n = lutR_.size();
    std::size_t b = static_cast<std::size_t>(rc * lutBucketInvWidth_);
    if (b >= lutBucketStart_.size()) b = lutBucketStart_.size() - 1;
    std::size_t idx = lutBucketStart_[b];
    while (idx + 1 < n && lutR_[idx + 1] < rc) ++idx;
    if (idx + 1 >= n) idx = n - 2;

    const double z0 = lutZ_[idx];
    const double z1 = lutZ_[idx + 1];
    if (!std::isfinite(z0) || !std::isfinite(z1)) return exactLowerZ(rc);
    const double r0 = lutR_[idx];
    const double dr = lutR_[idx + 1] - r0;
    if (dr <= 0.0) return z0;
    const double t = (rc - r0) / dr;
    return z0 + (z1 - z0) * t;
}

} // namespace camx::sim
