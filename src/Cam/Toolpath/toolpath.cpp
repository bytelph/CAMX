#include "Cam/Toolpath/toolpath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <type_traits>

namespace camx::cam {

namespace {
constexpr double kEps = 1e-9;

Vec3 variantStart(const SegmentGeometry& g) {
    return std::visit(
        [](const auto& s) -> Vec3 {
            using T = std::decay_t<decltype(s)>;
            if constexpr (std::is_same_v<T, LineGeometry>)
                return s.start;
            else if constexpr (std::is_same_v<T, ArcGeometry>)
                return arcPoint(s, s.startAngle);
            else if constexpr (std::is_same_v<T, HelixGeometry>)
                return helixPoint(s, s.startAngle);
            else if constexpr (std::is_same_v<T, DiscreteGeometry>)
                return s.samples.empty() ? Vec3{} : s.samples.front().tcpPosition;
            else
                return s.controlPoints.empty() ? Vec3{} : s.controlPoints.front();
        },
        g);
}

Vec3 variantEnd(const SegmentGeometry& g) {
    return std::visit(
        [](const auto& s) -> Vec3 {
            using T = std::decay_t<decltype(s)>;
            if constexpr (std::is_same_v<T, LineGeometry>)
                return s.end;
            else if constexpr (std::is_same_v<T, ArcGeometry>)
                return arcPoint(s, s.startAngle + s.sweepAngle);
            else if constexpr (std::is_same_v<T, HelixGeometry>)
                return helixPoint(s, s.startAngle + s.sweepAngle);
            else if constexpr (std::is_same_v<T, DiscreteGeometry>)
                return s.samples.empty() ? Vec3{} : s.samples.back().tcpPosition;
            else
                return s.controlPoints.empty() ? Vec3{} : s.controlPoints.back();
        },
        g);
}

} // namespace

void arcBasis(const Vec3& normal, Vec3& u, Vec3& v) {
    const Vec3 n = normal.normalized();
    Vec3 helper = std::abs(n.x) < 0.9 ? Vec3{1, 0, 0} : Vec3{0, 1, 0};
    u = (helper - n * helper.dot(n)).normalized();
    v = n.cross(u).normalized();
}

Vec3 arcPoint(const ArcGeometry& a, double angle) {
    Vec3 u, v;
    arcBasis(a.normal, u, v);
    return a.center + (u * std::cos(angle) + v * std::sin(angle)) * a.radius;
}

Vec3 helixPoint(const HelixGeometry& h, double angle) {
    Vec3 u, v;
    arcBasis(h.axis, u, v);
    const Vec3 radial = (u * std::cos(angle) + v * std::sin(angle)) * h.radius;
    const Vec3 height = h.axis.normalized() * (h.pitch * angle / kTwoPi);
    return h.center + radial + height;
}

Vec3 segmentStart(const SegmentGeometry& g) { return variantStart(g); }
Vec3 segmentEnd(const SegmentGeometry& g) { return variantEnd(g); }

double segmentLength(const SegmentGeometry& g) {
    return std::visit(
        [](const auto& s) -> double {
            using T = std::decay_t<decltype(s)>;
            if constexpr (std::is_same_v<T, LineGeometry>)
                return distance(s.start, s.end);
            else if constexpr (std::is_same_v<T, ArcGeometry>)
                return std::abs(s.radius * s.sweepAngle);
            else if constexpr (std::is_same_v<T, HelixGeometry>) {
                const double arc = s.radius * s.sweepAngle;
                const double dz = s.pitch * s.sweepAngle / kTwoPi;
                return std::hypot(arc, dz);
            } else if constexpr (std::is_same_v<T, DiscreteGeometry>) {
                double len = 0.0;
                for (std::size_t i = 1; i < s.samples.size(); ++i)
                    len += distance(s.samples[i - 1].tcpPosition, s.samples[i].tcpPosition);
                return len;
            } else {
                // BSpline：用控制多边形长度做上界估计。
                double len = 0.0;
                for (std::size_t i = 1; i < s.controlPoints.size(); ++i)
                    len += distance(s.controlPoints[i - 1], s.controlPoints[i]);
                return len;
            }
        },
        g);
}

bool segmentIsFinite(const SegmentGeometry& g) {
    bool ok = true;
    std::visit(
        [&ok](const auto& s) {
            using T = std::decay_t<decltype(s)>;
            if constexpr (std::is_same_v<T, LineGeometry>) {
                ok = s.start.isFinite() && s.end.isFinite();
            } else if constexpr (std::is_same_v<T, ArcGeometry>) {
                ok = s.center.isFinite() && s.normal.isFinite() &&
                     std::isfinite(s.radius) && std::isfinite(s.startAngle) &&
                     std::isfinite(s.sweepAngle);
            } else if constexpr (std::is_same_v<T, HelixGeometry>) {
                ok = s.center.isFinite() && s.axis.isFinite() &&
                     std::isfinite(s.radius) && std::isfinite(s.pitch) &&
                     std::isfinite(s.startAngle) && std::isfinite(s.sweepAngle);
            } else if constexpr (std::is_same_v<T, DiscreteGeometry>) {
                for (const auto& p : s.samples)
                    if (!p.isFinite()) { ok = false; break; }
            } else {
                for (const auto& p : s.controlPoints)
                    if (!p.isFinite()) { ok = false; break; }
                for (double k : s.knots)
                    if (!std::isfinite(k)) { ok = false; break; }
            }
        },
        g);
    return ok;
}

// ---------------------------------------------------------------------------
// ToolpathBuilder
// ---------------------------------------------------------------------------
ToolpathBuilder::ToolpathBuilder(OperationId operationId, ToolId toolId, std::string toolpathId)
{
    m_path.operationId = std::move(operationId);
    m_path.toolId = std::move(toolId);
    m_path.id = !toolpathId.empty() ? std::move(toolpathId) : ("TP" + std::to_string(0));
}

std::uint64_t ToolpathBuilder::addLine(const Vec3& start, const Vec3& end, MotionType motion,
                                       double feedRate, bool cutting)
{
    if (distance(start, end) < kEps)
        return 0;
    ToolpathSegment seg;
    seg.id = m_nextId++;
    seg.geometry = LineGeometry{start, end};
    seg.motionType = motion;
    seg.feedRate = feedRate;
    seg.isCutting = cutting;
    m_path.segments.push_back(std::move(seg));
    return m_nextId - 1;
}

std::uint64_t ToolpathBuilder::addArc(const Vec3& center, const Vec3& normal, double radius,
                                      double startAngle, double sweepAngle, MotionType motion,
                                      double feedRate, bool cutting)
{
    if (radius <= kEps || std::abs(sweepAngle) < 1e-12)
        return 0;
    ToolpathSegment seg;
    seg.id = m_nextId++;
    ArcGeometry a;
    a.center = center;
    a.normal = normal.normalized();
    a.radius = radius;
    a.startAngle = startAngle;
    a.sweepAngle = sweepAngle;
    seg.geometry = a;
    seg.motionType = motion;
    seg.feedRate = feedRate;
    seg.isCutting = cutting;
    m_path.segments.push_back(std::move(seg));
    return m_nextId - 1;
}

std::uint64_t ToolpathBuilder::addHelix(const Vec3& center, const Vec3& axis, double radius,
                                        double pitch, double startAngle, double sweepAngle,
                                        MotionType motion, double feedRate, bool cutting)
{
    if (radius <= kEps || std::abs(sweepAngle) < 1e-12)
        return 0;
    ToolpathSegment seg;
    seg.id = m_nextId++;
    HelixGeometry h;
    h.center = center;
    h.axis = axis.normalized();
    h.radius = radius;
    h.pitch = pitch;
    h.startAngle = startAngle;
    h.sweepAngle = sweepAngle;
    seg.geometry = h;
    seg.motionType = motion;
    seg.feedRate = feedRate;
    seg.isCutting = cutting;
    m_path.segments.push_back(std::move(seg));
    return m_nextId - 1;
}

std::uint64_t ToolpathBuilder::addPolyline(const std::vector<Vec3>& points, MotionType motion,
                                           double feedRate, bool cutting,
                                           const Quat& orientation)
{
    if (points.size() < 2)
        return 0;
    std::uint64_t first = 0;
    Vec3 prev = points.front();
    for (std::size_t i = 1; i < points.size(); ++i) {
        const Vec3& cur = points[i];
        if (distance(prev, cur) < kEps)
            continue;
        const auto id = addLine(prev, cur, motion, feedRate, cutting);
        if (first == 0)
            first = id;
        prev = cur;
    }
    (void)orientation;   // 三轴：姿态由后处理/运动学决定；多轴离散路径用 addDiscrete。
    return first;
}

std::uint64_t ToolpathBuilder::addDiscrete(const std::vector<ToolPose>& poses, MotionType motion,
                                           double feedRate, bool cutting)
{
    if (poses.size() < 2)
        return 0;
    ToolpathSegment seg;
    seg.id = m_nextId++;
    seg.geometry = DiscreteGeometry{poses};
    seg.motionType = motion;
    seg.feedRate = feedRate;
    seg.isCutting = cutting;
    m_path.segments.push_back(std::move(seg));
    return m_nextId - 1;
}

std::uint64_t ToolpathBuilder::addBSpline(int degree, std::vector<double> knots,
                                          std::vector<double> weights,
                                          std::vector<Vec3> controlPoints, MotionType motion,
                                          double feedRate, bool cutting)
{
    if (degree < 1 || controlPoints.size() < static_cast<std::size_t>(degree + 1))
        return 0;
    ToolpathSegment seg;
    seg.id = m_nextId++;
    BSplineGeometry b;
    b.degree = degree;
    b.knots = std::move(knots);
    b.weights = std::move(weights);
    b.controlPoints = std::move(controlPoints);
    seg.geometry = std::move(b);
    seg.motionType = motion;
    seg.feedRate = feedRate;
    seg.isCutting = cutting;
    m_path.segments.push_back(std::move(seg));
    return m_nextId - 1;
}

int ToolpathBuilder::addCycle(const DrillCycle& cycle)
{
    m_path.drillCycles.push_back(cycle);
    return static_cast<int>(m_path.drillCycles.size()) - 1;
}

void ToolpathBuilder::addCycleSegment(int cycleIndex, const Vec3& start, const Vec3& end,
                                      MotionType motion, double feedRate)
{
    const auto id = addLine(start, end, motion, feedRate, true);
    if (id != 0)
        m_path.segments.back().cycleIndex = cycleIndex;
}

Toolpath ToolpathBuilder::finish(double rapidFeed)
{
    recomputeToolpathStats(m_path, rapidFeed);
    const auto validation = validateToolpath(m_path);
    m_path.isValid = validation.ok();
    m_path.validationMessages.clear();
    for (const auto& m : validation.messages) {
        m_path.validationMessages.push_back(std::string(errorCodeName(m.code)) + ": " + m.text);
    }
    return std::move(m_path);
}

// ---------------------------------------------------------------------------
// 校验与统计
// ---------------------------------------------------------------------------
ValidationResult validateToolpath(const Toolpath& path) {
    ValidationResult r;
    if (path.segments.empty()) {
        r.error(ErrorCode::PathEmpty, "刀路为空");
        return r;
    }
    std::size_t cuttingCount = 0;
    for (const auto& seg : path.segments) {
        if (!segmentIsFinite(seg.geometry)) {
            r.error(ErrorCode::PathInvalid,
                    "刀路段 " + std::to_string(seg.id) + " 含非法坐标");
            continue;
        }
        if (seg.isCutting || isCuttingMotion(seg.motionType)) {
            ++cuttingCount;
            if (seg.feedRate <= 0.0)
                r.error(ErrorCode::PathInvalid,
                        "切削段 " + std::to_string(seg.id) + " 进给率必须大于 0");
        }
    }
    if (cuttingCount == 0)
        r.warning("刀路中没有切削段");
    return r;
}

void recomputeToolpathStats(Toolpath& path, double rapidFeed) {
    if (rapidFeed <= 0.0)
        rapidFeed = 10000.0;
    double length = 0.0;
    double time = 0.0;
    for (const auto& seg : path.segments) {
        const double len = segmentLength(seg.geometry);
        length += len;
        const double feed = seg.feedRate > 0.0 ? seg.feedRate : rapidFeed;
        time += len / feed;
    }
    path.totalLength = length;
    path.estimatedTime = time;
}

// ---------------------------------------------------------------------------
// BSpline 求值
// ---------------------------------------------------------------------------
Vec3 evaluateBSpline(const BSplineGeometry& s, double u) {
    const int p = s.degree;
    const auto n = static_cast<int>(s.controlPoints.size());
    if (n == 0)
        return {};
    if (p <= 0 || n < p + 1)
        return s.controlPoints.front();
    if (s.knots.size() != static_cast<std::size_t>(n + p + 1)) {
        // 缺省参数化：均匀 clamped 节点。
        BSplineGeometry tmp = s;
        tmp.knots.clear();
        for (int i = 0; i < n + p + 1; ++i) {
            if (i <= p) tmp.knots.push_back(0.0);
            else if (i >= n) tmp.knots.push_back(1.0);
            else tmp.knots.push_back(static_cast<double>(i - p) / (n - p));
        }
        return evaluateBSpline(tmp, u);
    }
    const auto& kn = s.knots;
    u = std::clamp(u, kn[p], kn[n]);
    int span = p;
    for (int i = p; i < n; ++i) {
        if (u >= kn[i] && u <= kn[i + 1]) {
            span = i;
            break;
        }
        if (u > kn[i])
            span = i;
    }
    if (u >= kn[n])
        span = n - 1;

    std::vector<std::array<double, 4>> d(p + 1);   // 齐次坐标 (x,y,z,w)
    for (int j = 0; j <= p; ++j) {
        const int idx = std::clamp(span - p + j, 0, n - 1);
        const double w = (static_cast<std::size_t>(idx) < s.weights.size() && s.weights[idx] != 0.0)
                             ? s.weights[idx]
                             : 1.0;
        const Vec3& cp = s.controlPoints[idx];
        d[j] = {cp.x * w, cp.y * w, cp.z * w, w};
    }
    for (int r = 1; r <= p; ++r) {
        for (int j = p; j >= r; --j) {
            const int i = span - p + j;
            const double denom = kn[i + p - r + 1] - kn[i];
            const double alpha = denom > 1e-15 ? (u - kn[i]) / denom : 0.0;
            for (int c = 0; c < 4; ++c)
                d[j][c] = (1.0 - alpha) * d[j - 1][c] + alpha * d[j][c];
        }
    }
    const double w = d[p][3];
    if (std::abs(w) < 1e-15)
        return s.controlPoints[static_cast<std::size_t>(span)];
    return {d[p][0] / w, d[p][1] / w, d[p][2] / w};
}

} // namespace camx::cam
