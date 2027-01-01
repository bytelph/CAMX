#include "Sim/ZMap/zmap_sweep.h"

#include "Sim/Chunk/chunk_manager.h"
#include "Sim/Common/task_pool.h"
#include "Sim/ZMap/zmap_tool_envelope.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <mutex>
#include <vector>

namespace camx::sim {

namespace {

struct Point2 {
    double x = 0.0;
    double y = 0.0;
};

double evalSegment(const Point2& q, const Point2& p0, const Point2& p1, double z0,
                   double z1, const ZMapToolEnvelope& env, double maxR) {
    const double dx = p1.x - p0.x;
    const double dy = p1.y - p0.y;
    const double len2 = dx * dx + dy * dy;
    auto evalAt = [&](double t) -> double {
        const double px = p0.x + dx * t;
        const double py = p0.y + dy * t;
        const double r = std::hypot(q.x - px, q.y - py);
        if (r > maxR) return std::numeric_limits<double>::infinity();
        const double low = env.lowerZ(r);
        if (!std::isfinite(low)) return std::numeric_limits<double>::infinity();
        return z0 + (z1 - z0) * t + low;
    };
    if (len2 <= 1e-24) {
        return std::min(evalAt(0.0), evalAt(1.0));
    }
    const double tStar =
        std::clamp(((q.x - p0.x) * dx + (q.y - p0.y) * dy) / len2, 0.0, 1.0);
    if (std::fabs(z1 - z0) <= 1e-12) {
        return evalAt(tStar); // 平动/斜平面恒定 Z：最近点径向距离最小
    }
    double best = std::min(evalAt(tStar), std::min(evalAt(0.0), evalAt(1.0)));
    // 有 Z 变化时，线性项 + 下表面函数可能在内部取得更小值；加密候选。
    constexpr int kSamples = 8;
    for (int k = 1; k < kSamples; ++k) {
        best = std::min(best, evalAt(static_cast<double>(k) / kSamples));
    }
    return best;
}

} // namespace

bool ZMapSweepProcessor::isThreeAxisZ(const ToolPose& pose, double eps) {
    return pose.toolAxis.z >= 1.0 - eps;
}

ZMapSweepResult ZMapSweepProcessor::process(ZMapModel& model,
                                            const ToolProfile& profile,
                                            const ToolPose& start, const ToolPose& end,
                                            std::uint64_t segmentId,
                                            ChunkManager* chunks) const {
    (void)segmentId;
    ZMapSweepResult result;
    result.beforeVersion = model.version;
    result.afterVersion = model.version;
    if (!model.valid()) {
        result.status = ZMapSweepStatus::Rejected;
        result.message = "Z-MAP 模型未初始化";
        return result;
    }
    if (!isThreeAxisZ(start) || !isThreeAxisZ(end)) {
        result.status = ZMapSweepStatus::Rejected;
        result.message = "Z-MAP 仅支持三轴（刀轴恒 +Z）；四轴/3+2/五轴请使用 Tri-Dexel";
        return result;
    }
    // The same tool is normally used for thousands of lines. A per-thread
    // cache also handles callers which edit a profile at the same address.
    thread_local ToolProfile cached;
    thread_local ZMapToolEnvelope env;
    const auto equal = [](const ProfileSegment& a, const ProfileSegment& b) {
        return a.type == b.type && a.r0 == b.r0 && a.r1 == b.r1 && a.z0 == b.z0 &&
               a.z1 == b.z1 && a.centerR == b.centerR && a.centerZ == b.centerZ &&
               a.radius == b.radius && a.startAngle == b.startAngle && a.endAngle == b.endAngle;
    };
    if (!std::equal(profile.segments.begin(), profile.segments.end(),
                    cached.segments.begin(), cached.segments.end(), equal)) {
        env = ZMapToolEnvelope(profile);
        cached = profile;
    }
    const auto& envelope = env;
    if (!env.valid()) {
        result.status = ZMapSweepStatus::Rejected;
        result.message = "刀具母线无效";
        return result;
    }
    const double R = env.maxRadius();
    const Aabb modelBounds = model.bounds();
    const double xMin = modelBounds.min.x;
    const double xMax = modelBounds.max.x;
    const double yMin = modelBounds.min.y;
    const double yMax = modelBounds.max.y;

    const Point2 p0{start.tipPosition.x, start.tipPosition.y};
    const Point2 p1{end.tipPosition.x, end.tipPosition.y};
    const double z0 = start.tipPosition.z;
    const double z1 = end.tipPosition.z;

    // 刀尖整体高于毛坯原始顶面：不可能切到任何材料（刀具下表面最低为 minLowerZ）。
    if (std::min(z0, z1) + env.minLowerZ() >= model.stockTop - 1e-9) {
        result.status = ZMapSweepStatus::NoInteraction;
        return result;
    }

    const double sweepMinX = std::min(p0.x, p1.x) - R;
    const double sweepMaxX = std::max(p0.x, p1.x) + R;
    const double sweepMinY = std::min(p0.y, p1.y) - R;
    const double sweepMaxY = std::max(p0.y, p1.y) + R;
    if (sweepMaxX < xMin || sweepMinX > xMax || sweepMaxY < yMin || sweepMinY > yMax) {
        result.status = ZMapSweepStatus::NoInteraction;
        return result;
    }

    const int u0 = std::clamp(
        static_cast<int>(std::floor((sweepMinX - model.xMin) / model.dx)), 0,
        model.nx - 1);
    const int u1 = std::clamp(
        static_cast<int>(std::ceil((sweepMaxX - model.xMin) / model.dx)), 0,
        model.nx - 1);
    const int v0 = std::clamp(
        static_cast<int>(std::floor((sweepMinY - model.yMin) / model.dy)), 0,
        model.ny - 1);
    const int v1 = std::clamp(
        static_cast<int>(std::ceil((sweepMaxY - model.yMin) / model.dy)), 0,
        model.ny - 1);

    struct ChangeBox {
        bool any = false;
        double minX = 0.0, maxX = 0.0, minY = 0.0, maxY = 0.0;
        std::size_t cells = 0;
    };
    ChangeBox total;
    auto mergeBox = [&](const ChangeBox& b) {
        if (!b.any) return;
        if (!total.any) {
            total = b;
        } else {
            total.minX = std::min(total.minX, b.minX);
            total.maxX = std::max(total.maxX, b.maxX);
            total.minY = std::min(total.minY, b.minY);
            total.maxY = std::max(total.maxY, b.maxY);
            total.cells += b.cells;
        }
    };

    const int rows = v1 - v0 + 1;
    const std::size_t roiCells =
        static_cast<std::size_t>(u1 - u0 + 1) * static_cast<std::size_t>(rows);
    if (pool_ != nullptr && roiCells > 4096 && rows > 1) {
        std::mutex mu;
        pool_->parallelFor(v0, v1 + 1, [&](int rowBegin, int rowEnd) {
            ChangeBox local;
            // 复用行处理逻辑（不能直接调用上面的 lambda 因为合并需要锁）。
            for (int v = rowBegin; v < rowEnd; ++v) {
                const double y = model.yMin + static_cast<double>(v) * model.dy;
                for (int u = u0; u <= u1; ++u) {
                    const double x = model.xMin + static_cast<double>(u) * model.dx;
                    const double toolZ =
                        evalSegment({x, y}, p0, p1, z0, z1, envelope, R + 1e-9);
                    if (!std::isfinite(toolZ)) continue;
                    const std::size_t idx = model.cellIndex(u, v);
                    const double oldZ = model.height[idx];
                    const double newZ = std::max(toolZ, model.zBase);
                    if (newZ < oldZ - 1e-9) {
                        model.height[idx] = newZ;
                        if (!local.any) {
                            local.any = true;
                            local.minX = local.maxX = x;
                            local.minY = local.maxY = y;
                        } else {
                            local.minX = std::min(local.minX, x);
                            local.maxX = std::max(local.maxX, x);
                            local.minY = std::min(local.minY, y);
                            local.maxY = std::max(local.maxY, y);
                        }
                        ++local.cells;
                    }
                }
            }
            if (!local.any) return;
            local.minX -= model.dx;
            local.maxX += model.dx;
            local.minY -= model.dy;
            local.maxY += model.dy;
            std::lock_guard<std::mutex> lock(mu);
            mergeBox(local);
        });
    } else {
        ChangeBox local;
        for (int v = v0; v <= v1; ++v) {
            const double y = model.yMin + static_cast<double>(v) * model.dy;
            for (int u = u0; u <= u1; ++u) {
                const double x = model.xMin + static_cast<double>(u) * model.dx;
                const double toolZ =
                    evalSegment({x, y}, p0, p1, z0, z1, envelope, R + 1e-9);
                if (!std::isfinite(toolZ)) continue;
                const std::size_t idx = model.cellIndex(u, v);
                const double oldZ = model.height[idx];
                const double newZ = std::max(toolZ, model.zBase);
                if (newZ < oldZ - 1e-9) {
                    model.height[idx] = newZ;
                    if (!local.any) {
                        local.any = true;
                        local.minX = local.maxX = x;
                        local.minY = local.maxY = y;
                    } else {
                        local.minX = std::min(local.minX, x);
                        local.maxX = std::max(local.maxX, x);
                        local.minY = std::min(local.minY, y);
                        local.maxY = std::max(local.maxY, y);
                    }
                    ++local.cells;
                }
            }
        }
        if (local.any) {
            local.minX -= model.dx;
            local.maxX += model.dx;
            local.minY -= model.dy;
            local.maxY += model.dy;
        }
        mergeBox(local);
    }

    model.version = result.beforeVersion + 1;
    result.afterVersion = model.version;
    result.status = ZMapSweepStatus::Applied;
    result.changedCells = total.cells;
    if (total.any) {
        result.changedRegion.min = Vec3{total.minX, total.minY, model.zBase};
        result.changedRegion.max = Vec3{total.maxX, total.maxY, model.stockTop};
        if (chunks != nullptr)
            chunks->markDirtyZMap(result.changedRegion, model.version);
    }
    return result;
}

ZMapSweepResult ZMapSweepProcessor::processPoses(ZMapModel& model,
                                                 const ToolProfile& profile,
                                                 const std::vector<ToolPose>& poses,
                                                 std::uint64_t segmentId,
                                                 ChunkManager* chunks) const {
    if (poses.empty()) {
        ZMapSweepResult r;
        r.status = ZMapSweepStatus::NoInteraction;
        r.beforeVersion = r.afterVersion = model.version;
        return r;
    }
    ZMapSweepResult last;
    last.status = ZMapSweepStatus::NoInteraction;
    last.beforeVersion = last.afterVersion = model.version;
    for (std::size_t i = 0; i + 1 < poses.size(); ++i) {
        last = process(model, profile, poses[i], poses[i + 1], segmentId + i, chunks);
        if (last.status == ZMapSweepStatus::Rejected ||
            last.status == ZMapSweepStatus::Error) {
            return last;
        }
    }
    if (poses.size() == 1) {
        last = process(model, profile, poses[0], poses[0], segmentId, chunks);
    }
    return last;
}

} // namespace camx::sim
