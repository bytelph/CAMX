#include "Cam/Toolpath/path_utils.h"

#include <algorithm>
#include <cmath>

namespace camx::cam {

namespace {
constexpr double kEps = 1e-7;

ToolpathSegment makeLine(std::uint64_t id, const Vec3& a, const Vec3& b, MotionType motion,
                         double feed) {
    ToolpathSegment s;
    s.id = id;
    s.geometry = LineGeometry{a, b};
    s.motionType = motion;
    s.feedRate = feed;
    s.isCutting = false;
    return s;
}

std::uint64_t nextSegmentId(const Toolpath& path) {
    std::uint64_t id = 0;
    for (const auto& s : path.segments)
        id = std::max(id, s.id);
    return id + 1;
}
} // namespace

bool toolpathFirstPoint(const Toolpath& path, Vec3& out) {
    if (path.segments.empty())
        return false;
    out = segmentStart(path.segments.front().geometry);
    return true;
}

bool toolpathLastPoint(const Toolpath& path, Vec3& out) {
    if (path.segments.empty())
        return false;
    out = segmentEnd(path.segments.back().geometry);
    return true;
}

void linkToolpath(Toolpath& path, const LinkOptions& options) {
    if (path.segments.size() < 2)
        return;

    std::uint64_t id = nextSegmentId(path);
    std::vector<ToolpathSegment> out;
    out.reserve(path.segments.size() * 2);
    out.push_back(path.segments.front());

    Vec3 prevEnd = segmentEnd(path.segments.front().geometry);
    for (std::size_t i = 1; i < path.segments.size(); ++i) {
        const auto& seg = path.segments[i];
        const Vec3 start = segmentStart(seg.geometry);
        if (distance(prevEnd, start) > kEps) {
            if (!options.retractBetweenPasses) {
                out.push_back(makeLine(id++, prevEnd, start, MotionType::Linking,
                                       options.rapidFeed));
            } else {
                const double safeZ = std::max({options.safeZ, prevEnd.z + 0.001,
                                               start.z + 0.001});
                const Vec3 up{prevEnd.x, prevEnd.y, safeZ};
                const Vec3 across{start.x, start.y, safeZ};
                if (distance(prevEnd, up) > kEps)
                    out.push_back(makeLine(id++, prevEnd, up, MotionType::Retract,
                                           options.rapidFeed));
                if (distance(up, across) > kEps)
                    out.push_back(makeLine(id++, up, across, MotionType::Linking,
                                           options.rapidFeed));
                if (distance(across, start) > kEps) {
                    const MotionType m = isCuttingMotion(seg.motionType) ? MotionType::Approach
                                                                         : MotionType::Rapid;
                    out.push_back(makeLine(id++, across, start, m, options.rapidFeed));
                }
            }
        }
        out.push_back(seg);
        prevEnd = segmentEnd(seg.geometry);
    }
    path.segments = std::move(out);
}

void smoothToolpath(Toolpath& path, double collinearTolerance) {
    std::vector<ToolpathSegment> out;
    out.reserve(path.segments.size());
    std::uint64_t id = nextSegmentId(path);

    for (auto seg : path.segments) {
        // 零长度段直接丢弃
        if (segmentLength(seg.geometry) < 1e-9)
            continue;

        // 合并共线直线（同运动类型、同进给、方向一致）
        if (!out.empty() && out.back().geometry.index() == 0 &&
            seg.geometry.index() == 0 &&
            out.back().motionType == seg.motionType &&
            std::abs(out.back().feedRate - seg.feedRate) < 1e-9) {
            auto& prev = std::get<LineGeometry>(out.back().geometry);
            const auto& cur = std::get<LineGeometry>(seg.geometry);
            const Vec3 d1 = prev.end - prev.start;
            const Vec3 d2 = cur.end - cur.start;
            const double crossLen = d1.cross(d2).length();
            const double scale = std::max(1.0, d1.length() * d2.length());
            const bool sameDirection = d1.dot(d2) > 0.0;
            if (sameDirection && crossLen / scale < collinearTolerance &&
                distance(prev.end, cur.start) < 1e-6) {
                prev.end = cur.end;
                continue;
            }
        }

        if (seg.id >= id)
            id = seg.id + 1;
        out.push_back(std::move(seg));
    }
    path.segments = std::move(out);
    recomputeToolpathStats(path);
}

void planFeedrates(Toolpath& path, const FeedPlanOptions& options) {
    for (auto& seg : path.segments) {
        if (seg.motionType == MotionType::Rapid) {
            seg.feedRate = options.rapidFeed;
            seg.isCutting = false;
            continue;
        }
        double feed = seg.feedRate;
        if (feed <= 0.0)
            feed = options.maxCuttingFeed > 0.0 ? options.maxCuttingFeed : 300.0;
        if (options.maxCuttingFeed > 0.0)
            feed = std::min(feed, options.maxCuttingFeed);
        feed = std::max(feed, options.minCuttingFeed);
        seg.feedRate = feed;
    }
    recomputeToolpathStats(path, options.rapidFeed);
}

} // namespace camx::cam
