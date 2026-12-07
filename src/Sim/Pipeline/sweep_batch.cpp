#include "Sim/Pipeline/sweep_batch.h"

#include "Sim/NC/tool_pose_interpolator.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace camx::sim {

namespace {

double angleBetween(const Vec3& a, const Vec3& b) {
    const Vec3 na = a.normalized();
    const Vec3 nb = b.normalized();
    return std::acos(std::clamp(na.dot(nb), -1.0, 1.0));
}

} // namespace

bool SweepBatch::canMerge(const SweepBatchSegment& a, const SweepBatchSegment& b,
                          double joinEps, double angleEps) {
    if ((a.end.tipPosition - b.start.tipPosition).length() > joinEps) return false;

    if (angleBetween(a.end.toolAxis, b.start.toolAxis) > angleEps) return false;

    const Vec3 da = a.end.tipPosition - a.start.tipPosition;
    const Vec3 db = b.end.tipPosition - b.start.tipPosition;
    if (da.length() > joinEps && db.length() > joinEps) {
        if (angleBetween(da, db) > angleEps) return false;
    }
    return true;
}

SweepBatchResult SweepBatch::process(MotionSegmentProcessor& proc, TriDexelModel& model,
                                     const ToolProfile& profile, const ToolMesh& tool,
                                     const std::vector<SweepBatchSegment>& segments,
                                     std::uint64_t firstSegmentId,
                                     ChunkManager* chunks) {
    SweepBatchResult out;
    if (segments.empty()) {
        out.reason = "empty segment list";
        return out;
    }
    for (std::size_t i = 1; i < segments.size(); ++i) {
        if (!canMerge(segments[i - 1], segments[i])) {
            out.reason = "segments are not joinable/collinear";
            return out;
        }
    }

    std::vector<ToolPose> poses;
    for (std::size_t i = 0; i < segments.size(); ++i) {
        const ToolPoseSet set = ToolPoseInterpolator::interpolate(
            segments[i].start, segments[i].end, proc.options().interpolation);
        if (i == 0) {
            poses.insert(poses.end(), set.poses.begin(), set.poses.end());
        } else if (set.poses.size() > 1) {
            // 跳过与上一段末位姿重复的接缝首点。
            poses.insert(poses.end(), set.poses.begin() + 1, set.poses.end());
        }
    }

    out.result = proc.processPoses(model, profile, tool, poses, firstSegmentId, chunks);
    out.merged = true;
    return out;
}

} // namespace camx::sim
