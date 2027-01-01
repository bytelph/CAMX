#include "Sim/Chunk/chunk_manager.h"

#include "Sim/ZMap/zmap_surface.h"

#include <algorithm>
#include <cmath>

namespace camx::sim {

namespace {

Aabb chunkWorldAabb(ChunkCoord c, const Vec3& origin, double chunkSize) {
    Aabb b;
    b.min = {origin.x + static_cast<double>(c.x) * chunkSize,
             origin.y + static_cast<double>(c.y) * chunkSize,
             origin.z + static_cast<double>(c.z) * chunkSize};
    b.max = {b.min.x + chunkSize, b.min.y + chunkSize, b.min.z + chunkSize};
    return b;
}

} // namespace

void ChunkManager::markDirty(const TriDexelModel& model,
                             const std::vector<ChangedDexelRay>& changed,
                             std::uint64_t version) {
    // 深度范围只对 changedBounds 缺失的射线才需要;惰性计算,避免每段都全网格扫描。
    double depthLo[3] = {0.0, 0.0, 0.0};
    double depthHi[3] = {0.0, 0.0, 0.0};
    bool haveExtent[3] = {false, false, false};

    for (const ChangedDexelRay& r : changed) {
        const DexelGrid& g = model.grid(r.axis);
        if (g.uCount < 1 || g.vCount < 1) continue;
        const int ai = static_cast<int>(r.axis);
        if (r.changedBounds.empty() && !haveExtent[ai]) {
            axisDepthExtent(g, depthLo[ai], depthHi[ai]);
            haveExtent[ai] = true;
        }
        Aabb affected = changedRayWorldAabb(r, g, depthLo[ai], depthHi[ai]);
        if (affected.empty()) continue;
        // 移除材料的范围不包含相邻单元依赖的共享交点。略超一格以覆盖
        // 恰落在半开分块边界上的采样点，避免连续播放混用相邻帧。
        if (cfg_.invalidateAdjacentCells && !r.changedBounds.empty()) {
            const double pad = 1.01 * std::max(g.du, g.dv);
            affected.min = affected.min - Vec3{pad, pad, pad};
            affected.max += Vec3{pad, pad, pad};
        }
        const ChunkCoordRange range = aabbToChunkRange(affected, cfg_.origin, cfg_.chunkSize);
        for (int x = range.min.x; x <= range.max.x; ++x)
            for (int y = range.min.y; y <= range.max.y; ++y)
                for (int z = range.min.z; z <= range.max.z; ++z)
                    tracker_.mark({x, y, z}, version);
    }
}

void ChunkManager::markDirtyRegion(const Aabb& roi, std::uint64_t version) {
    tracker_.markAabb(roi, cfg_.origin, cfg_.chunkSize, version);
}

void ChunkManager::markDirtyZMap(const Aabb& xyRegion, std::uint64_t version) {
    if (xyRegion.empty() || !(cfg_.chunkSize > 0.0)) return;
    const int x0 = static_cast<int>(
        std::floor((xyRegion.min.x - cfg_.origin.x) / cfg_.chunkSize));
    const int x1 = static_cast<int>(
        std::floor((xyRegion.max.x - cfg_.origin.x) / cfg_.chunkSize));
    const int y0 = static_cast<int>(
        std::floor((xyRegion.min.y - cfg_.origin.y) / cfg_.chunkSize));
    const int y1 = static_cast<int>(
        std::floor((xyRegion.max.y - cfg_.origin.y) / cfg_.chunkSize));
    for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x) tracker_.mark({x, y, 0}, version);
}

void ChunkManager::markDirtyCoords(const std::vector<ChunkCoord>& coords,
                                   std::uint64_t version) {
    for (const ChunkCoord& c : coords) tracker_.mark(c, version);
}

std::vector<ChunkRebuildRequest> ChunkManager::consumeDirtyChunks() {
    // 1) 把 pending 标记合并进 chunk 状态。
    for (const ChunkRebuildRequest& req : tracker_.consume()) {
        Chunk& c = chunks_[req.coord];
        c.coord = req.coord;
        c.localBounds = chunkWorldAabb(req.coord, cfg_.origin, cfg_.chunkSize);
        c.requestedVersion = std::max(c.requestedVersion, req.requestedVersion);
        if (c.state == ChunkState::Clean || c.state == ChunkState::Failed) {
            c.state = ChunkState::Dirty;
        } else if (c.state == ChunkState::ReadyToUpload || c.state == ChunkState::Uploading) {
            // 已发布/上传中再次变化:退回 Dirty,重新排队(§10.7)。
            c.state = ChunkState::Dirty;
        }
        // Building 期间再次 Dirty:保持 Building,发布时按版本比较丢弃过期结果。
    }

    // 2) 收集可重建 chunk(Dirty/Failed → Building)。
    std::vector<ChunkRebuildRequest> out;
    for (auto& kv : chunks_) {
        Chunk& c = kv.second;
        if (c.state == ChunkState::Dirty || c.state == ChunkState::Failed) {
            c.state = ChunkState::Building;
            out.push_back({c.coord, c.requestedVersion});
        }
    }
    return out;
}

ChunkSnapshot ChunkManager::createSnapshot(const TriDexelModel& model, ChunkCoord coord) const {
    return createChunkSnapshot(model, coord, cfg_.origin, cfg_.chunkSize, cfg_.haloCells);
}

ChunkSnapshot ChunkManager::createSnapshot(const ZMapModel& model, ChunkCoord coord) const {
    return createZMapChunkSnapshot(model, coord, cfg_.origin, cfg_.chunkSize,
                                   cfg_.haloCells);
}

ChunkMesh ChunkManager::rebuild(const ChunkSnapshot& snap, BoundaryCellCache* cache) const {
    if (snap.kind == ChunkSnapshotKind::ZMap) return buildZMapChunkMesh(snap);
    return builder_.build(snap, cache);
}

PublishResult ChunkManager::publish(ChunkCoord coord, const ChunkMesh& mesh,
                                    std::uint64_t sourceVersion) {
    auto it = chunks_.find(coord);
    if (it == chunks_.end()) return PublishResult::Failed;
    Chunk& c = it->second;
    if (c.state != ChunkState::Building) return PublishResult::Failed;

    // 版本校验(§13.2 步骤 6-7):sourceVersion < requestedVersion 表示已有更新的变化,
    // 丢弃并重排;sourceVersion >= requestedVersion 时网格基于当前真值,接受并把
    // requestedVersion 提升到 sourceVersion(设计 §11 评审决定)。
    if (sourceVersion < c.requestedVersion) {
        c.state = ChunkState::Dirty;
        return PublishResult::Stale;
    }
    if (sourceVersion > c.requestedVersion) {
        c.requestedVersion = sourceVersion;
    }

    // 空网格合法(该 chunk 内无材料表面);仍接受并交换。
    c.backCpuMesh = mesh;
    std::swap(c.frontCpuMesh, c.backCpuMesh);
    c.state = ChunkState::ReadyToUpload;
    return PublishResult::Accepted;
}

void ChunkManager::markFailed(ChunkCoord coord) {
    auto it = chunks_.find(coord);
    if (it == chunks_.end()) return;
    Chunk& c = it->second;
    if (c.state == ChunkState::Building) c.state = ChunkState::Failed;
    // 其它状态不追溯;失败后下次 consumeDirtyChunks 会把 Failed 当作 Dirty 重试。
}

void ChunkManager::markUploaded(ChunkCoord coord, std::uint64_t uploadedVersion) {
    auto it = chunks_.find(coord);
    if (it == chunks_.end()) return;
    Chunk& c = it->second;
    c.uploadedVersion = uploadedVersion;
    if (c.uploadedVersion == c.requestedVersion) {
        c.state = ChunkState::Clean;
    } else {
        c.state = ChunkState::Dirty;
    }
}

const Chunk* ChunkManager::find(ChunkCoord coord) const {
    auto it = chunks_.find(coord);
    return it == chunks_.end() ? nullptr : &it->second;
}

ChunkState ChunkManager::state(ChunkCoord coord) const {
    auto it = chunks_.find(coord);
    return it == chunks_.end() ? ChunkState::Clean : it->second.state;
}

std::size_t ChunkManager::chunkCount() const { return chunks_.size(); }

std::size_t ChunkManager::dirtyCount() const {
    std::size_t n = 0;
    for (const auto& kv : chunks_) {
        if (kv.second.state != ChunkState::Clean) ++n;
    }
    return n;
}

void ChunkManager::rebuildAll(const TriDexelModel& model) {
    const Aabb aabb = triDexelModelAabb(model);
    markDirtyRegion(aabb, model.version);

    while (true) {
        std::vector<ChunkRebuildRequest> reqs = consumeDirtyChunks();
        if (reqs.empty()) break;
        for (const ChunkRebuildRequest& req : reqs) {
            const ChunkSnapshot snap = createSnapshot(model, req.coord);
            const ChunkMesh mesh = rebuild(snap);
            publish(req.coord, mesh, snap.sourceVersion);
            markUploaded(req.coord, snap.sourceVersion); // 同步路径直接视为已上传
        }
    }
}

ChunkMeasureStats ChunkManager::measureStats(const TriDexelModel& model) const {
    ChunkMeasureStats s;
    const Aabb aabb = triDexelModelAabb(model);
    if (aabb.min.x > aabb.max.x) {
        return s;
    }
    const ChunkCoordRange range = aabbToChunkRange(aabb, cfg_.origin, cfg_.chunkSize);
    bool first = true;
    for (int x = range.min.x; x <= range.max.x; ++x) {
        for (int y = range.min.y; y <= range.max.y; ++y) {
            for (int z = range.min.z; z <= range.max.z; ++z) {
                ++s.chunkCount;
                const ChunkSnapshot snap = createSnapshot(model, {x, y, z});
                const ChunkMesh mesh = rebuild(snap);
                const std::size_t tris = mesh.indices.size() / 3;
                s.totalTriangles += tris;
                s.totalVertices += mesh.vertices.size();
                if (mesh.empty()) continue;
                ++s.nonEmptyChunks;
                if (first) {
                    s.minTriangles = tris;
                    s.maxTriangles = tris;
                    first = false;
                } else {
                    s.minTriangles = std::min(s.minTriangles, tris);
                    s.maxTriangles = std::max(s.maxTriangles, tris);
                }
            }
        }
    }
    return s;
}

} // namespace camx::sim
