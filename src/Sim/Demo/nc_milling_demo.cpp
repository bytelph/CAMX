#include "Sim/Demo/nc_milling_demo.h"

#include "Nc/nc_dialect.h"
#include "Sim/Chunk/async_chunk_builder.h"
#include "Sim/Chunk/segment_rebuild_pipeline.h"
#include "Sim/Chunk/chunk_manager.h"
#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Chunk/chunk_snapshot.h"
#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Common/task_pool.h"
#include "Sim/Export/export_mesh_capture.h"
#include "Sim/NC/nc_program.h"
#include "Sim/NC/tool_pose_interpolator.h"
#include "Sim/Pipeline/motion_segment_processor.h"
#include "Sim/Render/chunk_edge_stitch.h"
#include "Sim/Render/flat_stock_trim.h"
#include "Sim/Render/stock_display_mesh.h"
#include "Sim/Stock/mesh_stock.h"
#include "Sim/Render/local_stock_trim.h"
#include "Sim/Stock/stl_reader.h"
#include "Sim/Sweep/sweep_roi.h"
#include "Sim/Sweep/planar_tool_sweep.h"
#include "Sim/Surface/unified_boundary_surface.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"
#include "Sim/ZMap/zmap_model.h"
#include "Sim/ZMap/zmap_surface.h"
#include "Sim/ZMap/zmap_sweep.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <map>
#include <mutex>
#include <set>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

namespace camx::sim {

namespace {

using Clock = std::chrono::steady_clock;

double secondsSince(Clock::time_point t0) {
    return std::chrono::duration<double>(Clock::now() - t0).count();
}

TriMesh mergeVisible(const std::map<ChunkCoord, ChunkMesh>& visible) {
    TriMesh out;
    std::size_t verts = 0, tris = 0;
    for (const auto& kv : visible) {
        if (kv.second.empty() || kv.second.indices.size() % 3 != 0) continue;
        verts += kv.second.vertices.size();
        tris += kv.second.indices.size() / 3;
    }
    out.vertices.reserve(verts);
    out.triangles.reserve(tris);
    for (const auto& kv : visible) {
        const ChunkMesh& cm = kv.second;
        if (cm.empty() || cm.indices.size() % 3 != 0) continue;
        const std::uint32_t base = static_cast<std::uint32_t>(out.vertices.size());
        for (const MeshVertex& v : cm.vertices)
            out.vertices.push_back(Vec3{v.px, v.py, v.pz});
        out.sources.insert(out.sources.end(), cm.sources.begin(), cm.sources.end());
        for (std::size_t k = 0; k + 2 < cm.indices.size(); k += 3) {
            out.triangles.push_back(
                {base + cm.indices[k], base + cm.indices[k + 1], base + cm.indices[k + 2]});
        }
    }
    return out;
}

// 平底刀等高直线的连续包络是两端圆盘与中间矩形的凸包。
// 求固定横坐标 u 处的深度范围，取两端圆和两条公切线段的交点。
DexelInterval capsuleSpan(double u, double u0, double d0, double u1, double d1,
                           double radius, double length) {
    double lo = std::max(d0, d1) + radius, hi = std::min(d0, d1) - radius;
    auto include = [&](double d) {
        lo = std::min(lo, d);
        hi = std::max(hi, d);
    };
    auto disk = [&](double center, double depth) {
        const double delta = u - center;
        const double rr = radius * radius - delta * delta;
        if (rr < 0.0) return;
        const double half = std::sqrt(rr);
        include(depth - half);
        include(depth + half);
    };
    disk(u0, d0);
    disk(u1, d1);
    if (u1 != u0 && length > 0) {
        for (double offset : {-radius, radius}) {
            const double t = (u - u0 + offset * (d1 - d0) / length) / (u1 - u0);
            if (t >= 0 && t <= 1)
                include(d0 + t * (d1 - d0) + offset * (u1 - u0) / length);
        }
    }
    return {lo, hi};
}

MotionSegmentResult cutToolSweep(TriDexelModel& model, MotionSegmentProcessor& proc,
                                ChunkManager& chunks, TaskPool& pool, const Vec3& a, const Vec3& b,
                                const NcToolSpec& tool, const Aabb& stock, std::uint64_t id,
                                const PlanarToolSweep* planar = nullptr) {
    const double r = 0.5 * tool.diameter;
    const Vec3 delta = b - a;
    const double length = std::hypot(delta.x, delta.y);
    const Aabb box = planar ? planar->bounds() : Aabb{
        {std::min(a.x, b.x) - r, std::min(a.y, b.y) - r, std::min(a.z, b.z)},
        {std::max(a.x, b.x) + r, std::max(a.y, b.y) + r, std::max(a.z, b.z) + tool.length}};
    if (!box.intersects(stock)) {
        MotionSegmentResult empty;
        empty.status = MotionSegmentStatus::NoInteraction;
        empty.beforeVersion = empty.afterVersion = model.version;
        return empty;
    }
    std::array<SweepDepthResult, 3> results;
    std::array<double, 3> times{};
    for (int i = 0; i < 3; ++i) {
        const auto begin = Clock::now();
        auto& out = results[i];
        const auto axis = static_cast<DexelAxis>(i);
        const auto roi = computeSweepRoi(axis, model.grid(axis), box, proc.options().roiMargin);
        out.axis = axis;
        out.u0 = roi.u0;
        out.v0 = roi.v0;
        out.width = roi.width;
        out.height = roi.height;
        out.uMin = roi.uMin;
        out.vMin = roi.vMin;
        out.du = roi.du;
        out.dv = roi.dv;
        out.depthMin = roi.depthMin;
        out.depthMax = roi.depthMax;
        out.triDexelBaseVersion = model.version;
        out.motionSegmentId = id;
        out.singleIntervalVerified = !planar;
        out.rays.resize(static_cast<std::size_t>(roi.width) * roi.height);
        // 圆柱刃部各高度的水平截面相同。每个方向只求一次，球头和圆角部分逐层求交。
        const double shoulder = box.min.z + tool.cornerRadius;
        std::vector<DexelIntervals> cylinder;
        if (planar && axis != DexelAxis::Z && roi.height > 1 &&
            roi.vMin + (roi.v0 + roi.height - 1) * roi.dv >= shoulder) {
            cylinder.resize(roi.width);
            for (int x = 0; x < roi.width; ++x)
                planar->intersect(axis, roi.uMin + (roi.u0 + x) * roi.du, shoulder, cylinder[x]);
        }
        std::vector<DexelInterval> spans;
        if (!planar && axis != DexelAxis::Z && (a.z == b.z || length <= 1e-10)) {
            const auto pr = axisProjection(axis);
            const auto p = projectWorld(a, pr), q = projectWorld(b, pr);
            spans.reserve(roi.width);
            for (int x = 0; x < roi.width; ++x)
                spans.push_back(
                    capsuleSpan(roi.uMin + (roi.u0 + x) * roi.du, p.x, p.z, q.x, q.z, r, length));
        }
        auto rows = [&](int first, int last) {
            for (int y = first; y < last; ++y) {
                const double v = roi.vMin + (roi.v0 + y) * roi.dv;
                const auto row = static_cast<std::size_t>(y) * roi.width;
                if (!cylinder.empty() && v >= shoulder && v <= box.max.z) {
                    std::copy(cylinder.begin(), cylinder.end(), out.rays.begin() + row);
                } else if (planar) {
                    for (int x = 0; x < roi.width; ++x) {
                        const double u = roi.uMin + (roi.u0 + x) * roi.du;
                        planar->intersect(axis, u, v, out.rays[row + x]);
                    }
                } else if (axis == DexelAxis::Z && a.z != b.z && length > 1e-10) {
                    // Times when the moving disk contains this XY sample.
                    for (int x = 0; x < roi.width; ++x) {
                        const double u = roi.uMin + (roi.u0 + x) * roi.du;
                        const double dx = u - a.x, dy = v - a.y;
                        const double perp = (dx * delta.y - dy * delta.x) / length;
                        if (std::abs(perp) > r) continue;
                        const double along = (dx * delta.x + dy * delta.y) / length;
                        const double half = std::sqrt(std::max(0., r * r - perp * perp));
                        const double first = std::max(0., (along - half) / length);
                        const double last = std::min(1., (along + half) / length);
                        if (first > last) continue;
                        const double z0 = a.z + first * delta.z, z1 = a.z + last * delta.z;
                        out.rays[row + x].push_back(
                            {std::min(z0, z1), std::max(z0, z1) + tool.length});
                    }
                } else if (axis != DexelAxis::Z && a.z != b.z && length > 1e-10) {
                    // At height v only a subsegment of the flute sweep is active.
                    const double t0 = (v - a.z - tool.length) / delta.z, t1 = (v - a.z) / delta.z;
                    const double first = std::max(0., std::min(t0, t1)),
                                 last = std::min(1., std::max(t0, t1));
                    if (first > last) continue;
                    const auto pr = axisProjection(axis);
                    const auto p = projectWorld(a + delta * first, pr),
                               q = projectWorld(a + delta * last, pr);
                    for (int x = 0; x < roi.width; ++x) {
                        const auto span = capsuleSpan(roi.uMin + (roi.u0 + x) * roi.du, p.x, p.z,
                                                      q.x, q.z, r, length * (last - first));
                        if (span.end - span.begin > GeometryTolerance{}.minIntervalLength)
                            out.rays[row + x].push_back(span);
                    }
                } else if (axis == DexelAxis::Z) {
                    const auto span = capsuleSpan(v, a.y, a.x, b.y, b.x, r, length);
                    for (int x = 0; x < roi.width; ++x) {
                        const double u = roi.uMin + (roi.u0 + x) * roi.du;
                        if (u >= span.begin && u <= span.end)
                            out.rays[row + x].push_back({box.min.z, box.max.z});
                    }
                } else if (v >= box.min.z && v <= box.max.z) {
                    for (int x = 0; x < roi.width; ++x)
                        if (spans[x].end - spans[x].begin > GeometryTolerance{}.minIntervalLength)
                            out.rays[row + x].push_back(spans[x]);
                }
            }
        };
        if (out.rays.size() >= 4096) pool.parallelFor(0, roi.height, rows);
        else rows(0, roi.height);
        times[i] = secondsSince(begin) * 1000;
    }
    auto result = proc.applySweepResults(model, results, id, &chunks);
    result.stats.poseCount = 2;
    for (int i = 0; i < 3; ++i) {
        result.stats.continuous[i] = true;
        result.stats.samplingMs[i] = times[i];
    }
    return result;
}

// 同刀同层短线。保留每一条胶囊截线，不用首尾连线代替曲线。
// X/Y 同列的截线序列对所有高度相同，材料也相同时只做一次有序差运算。
// Z 方向的切除高度恒定，重复覆盖只需登记一次。
std::size_t cutFlatBatch(TriDexelModel& model, MotionSegmentProcessor& proc,
                         ChunkManager& chunks, const NcMove* moves, std::size_t available,
                         const NcToolSpec& tool, const Aabb& stock, std::uint64_t id,
                         MotionSegmentResult& result) {
    constexpr std::size_t kMaxLines = 64;
    const double r = tool.diameter * 0.5;
    const double z = moves->start.z;
    const GeometryTolerance tol;
    std::array<double, kMaxLines> lengths{};
    Aabb box;
    double travel = 0;
    std::size_t count = 0;
    for (; count < std::min(available, kMaxLines); ++count) {
        const auto& m = moves[count];
        const auto& a = m.start;
        const auto& b = m.end;
        if (m.tool != moves->tool || m.kind != NcMoveKind::Linear || m.spindleStopped || a.z != z ||
            b.z != z || (b - a).lengthSq() <= 1e-18) break;
        lengths[count] = (b - a).length();
        travel += lengths[count];
        if (lengths[count] > r || travel > 4 * r) break;
        const Aabb seg{{std::min(a.x, b.x) - r, std::min(a.y, b.y) - r, z},
                       {std::max(a.x, b.x) + r, std::max(a.y, b.y) + r, z + tool.length}};
        if (!seg.intersects(stock)) break;
        if (!count) box = seg;
        for (int k = 0; k < 2; ++k) {
            box.min[k] = std::min(box.min[k], seg.min[k]);
            box.max[k] = std::max(box.max[k], seg.max[k]);
        }
    }
    if (count < 2) return 0;

    std::array<SweepDepthResult, 3> results;
    std::array<double, 3> times{};
    for (int i = 0; i < 3; ++i) {
        const auto start = Clock::now();
        const auto axis = static_cast<DexelAxis>(i);
        const auto& grid = model.grid(axis);
        const auto roi = computeSweepRoi(axis, grid, box, proc.options().roiMargin);
        // 极细网格避免单个批次分配过大的临时缓冲，回到原有并行采样。
        if (static_cast<std::size_t>(roi.width) * roi.height > 262144) return 0;
        auto& out = results[i];
        out.axis = axis;
        out.u0 = roi.u0;
        out.v0 = roi.v0;
        out.width = roi.width;
        out.height = roi.height;
        out.uMin = roi.uMin;
        out.vMin = roi.vMin;
        out.du = roi.du;
        out.dv = roi.dv;
        out.depthMin = roi.depthMin;
        out.depthMax = roi.depthMax;
        out.triDexelBaseVersion = model.version;
        out.motionSegmentId = id;
        out.rays.resize(static_cast<std::size_t>(roi.width) * roi.height);
        const bool vertical = axis == DexelAxis::Z;
        const int n = vertical ? roi.height : roi.width;
        const auto pr = axisProjection(axis);
        for (int col = 0; col < n; ++col) {
            const double u = vertical ? roi.vMin + (roi.v0 + col) * roi.dv
                                      : roi.uMin + (roi.u0 + col) * roi.du;
            DexelIntervals spans;
            for (std::size_t j = 0; j < count; ++j) {
                const auto& a = moves[j].start;
                const auto& b = moves[j].end;
                const auto p = projectWorld(a, pr), q = projectWorld(b, pr);
                auto span = vertical
                    ? capsuleSpan(u, a.y, a.x, b.y, b.x, r, lengths[j])
                    : capsuleSpan(u, p.x, p.z, q.x, q.z, r, lengths[j]);
                if (vertical) {
                    if (span.begin > span.end) continue;
                    // 用与逐段路径相同的采样坐标和闭区间判定，保留相切点。
                    for (int x = 0; x < roi.width; ++x) {
                        const double xw = roi.uMin + (roi.u0 + x) * roi.du;
                        if (xw >= span.begin && xw <= span.end) {
                            auto& ray = out.rays[col * roi.width + x];
                            if (ray.empty()) ray.push_back({box.min.z, box.max.z});
                        }
                    }
                } else if (span.end - span.begin > tol.minIntervalLength) {
                    spans.push_back(span);
                }
            }
            if (spans.empty()) continue;
            const DexelIntervals* cached = nullptr;
            DexelIntervals removed;
            for (int y = 0; y < roi.height; ++y) {
                const double v = roi.vMin + (roi.v0 + y) * roi.dv;
                if (v < box.min.z || v > box.max.z) continue;
                const auto& before = grid.ray(roi.u0 + col, roi.v0 + y);
                if (!cached || !intervalsEqual(*cached, before, 0)) {
                    cached = &before;
                    auto after = before;
                    for (const auto& span : spans) {
                        auto next = subtractIntervals(after, {span}, tol);
                        if (!intervalsEqual(after, next, tol.intervalMergeEpsilon))
                            after = std::move(next);
                    }
                    removed = subtractIntervals(before, after, tol);
                    // 容差附近若批量提交不能精确复现逐段结果，尚未修改模型，可按单段重试。
                    if (!intervalsEqual(subtractIntervals(before, removed, tol), after, 0) ||
                        (!intervalsEqual(before, after, 0) &&
                         intervalsEqual(before, after, tol.intervalMergeEpsilon))) return 0;
                }
                out.rays[y * roi.width + col] = removed;
            }
        }
        times[i] = secondsSince(start) * 1000;
    }
    result = proc.applySweepResults(model, results, id, &chunks);
    if (result.status != MotionSegmentStatus::Applied) return 0;
    model.version += count - 1;
    result.afterVersion = model.version;
    result.stats.poseCount = 2 * count;
    for (int i = 0; i < 3; ++i) {
        result.stats.continuous[i] = true;
        result.stats.samplingMs[i] = times[i];
    }
    return count;
}

// 只用于动画。仅当整个外表面都在累计切削范围外、覆盖完整矩形且四角
// 都存在时，才把同一分块内的规则采样网格还原为两个三角形。
void compactPreviewFaces(ChunkMesh& mesh, const Aabb& stock, const Aabb& cut) {
    const Aabb box = stock.intersection(mesh.bounds);
    if (box.empty() || mesh.indices.size() <= 6 || cut.empty()) return;
    struct Face {
        int axis;
        float plane;
        int sign;
        double area = 0;
        unsigned corners = 0;
        unsigned count = 0;
        std::array<std::uint32_t, 4> ids{};
    };
    std::vector<Face> faces;
    for (int k = 0; k < 3; ++k) {
        if (box.min[k] == stock.min[k] && cut.min[k] > stock.min[k])
            faces.push_back({k, float(stock.min[k]), -1});
        if (box.max[k] == stock.max[k] && cut.max[k] < stock.max[k])
            faces.push_back({k, float(stock.max[k]), 1});
    }
    if (faces.empty()) return;
    auto point = [&](std::uint32_t id) {
        const auto& v = mesh.vertices[id];
        return Vec3{v.px, v.py, v.pz};
    };
    std::vector<int> tags(mesh.indices.size() / 3, -1);
    for (std::size_t i = 0; i < tags.size(); ++i) {
        const auto* tri = mesh.indices.data() + 3 * i;
        const Vec3 a = point(tri[0]), b = point(tri[1]), c = point(tri[2]);
        for (int j = 0; j < static_cast<int>(faces.size()); ++j) {
            auto& f = faces[j];
            const int k = f.axis, u = (k + 1) % 3, v = (k + 2) % 3;
            if (a[k] != f.plane || b[k] != f.plane || c[k] != f.plane) continue;
            f.area += 0.5 * f.sign * (b - a).cross(c - a)[k];
            ++f.count;
            tags[i] = j;
            for (int t = 0; t < 3; ++t) {
                const auto p = point(tri[t]);
                if ((p[u] != float(box.min[u]) && p[u] != float(box.max[u])) ||
                    (p[v] != float(box.min[v]) && p[v] != float(box.max[v]))) continue;
                const int corner = (p[u] == float(box.max[u])) + 2 * (p[v] == float(box.max[v]));
                f.corners |= 1u << corner;
                f.ids[corner] = tri[t];
            }
            break;
        }
    }
    bool changed = false;
    for (auto& f : faces) {
        const int u = (f.axis + 1) % 3, v = (f.axis + 2) % 3;
        const double area = (double(float(box.max[u])) - float(box.min[u])) *
                            (double(float(box.max[v])) - float(box.min[v]));
        if (f.count <= 2 || area <= 0 || std::abs(f.area - area) > area * 1e-9) f.corners = 0;
        changed |= f.corners == 15;
    }
    if (!changed) return;
    std::size_t write = 0;
    for (std::size_t i = 0; i < tags.size(); ++i) {
        if (tags[i] >= 0 && faces[tags[i]].corners == 15) continue;
        for (int t = 0; t < 3; ++t) mesh.indices[write++] = mesh.indices[3 * i + t];
    }
    mesh.indices.resize(write);
    for (auto& f : faces) {
        if (f.corners != 15) continue;
        if (f.sign < 0) std::swap(f.ids[1], f.ids[2]);
        for (int n : {0, 1, 3, 0, 3, 2}) mesh.indices.push_back(f.ids[n]);
    }
    std::vector<std::uint32_t> remap(mesh.vertices.size(), UINT32_MAX);
    std::vector<MeshVertex> verts;
    for (auto& id : mesh.indices) {
        auto& next = remap[id];
        if (next == UINT32_MAX) {
            next = static_cast<std::uint32_t>(verts.size());
            verts.push_back(mesh.vertices[id]);
        }
        id = next;
    }
    mesh.vertices.swap(verts);
}

// 仅大型 Tri-Dexel 动画保留最近分块。槽冲突只降低命中率，不跨块读取。
class PreviewCells {
    struct Slot {
        ChunkCoord coord;
        BoundaryCellCache cache;
    };
    std::vector<Slot> slots;
    std::mutex mutex;
public:
    explicit PreviewCells(bool enabled) : slots(enabled ? 1024 : 0) {}

    ChunkMesh build(const ChunkManager& chunks, const ChunkSnapshot& snap) {
        if (slots.empty()) return chunks.rebuild(snap);
        auto& slot = slots[ChunkCoordHash{}(snap.coord) % slots.size()];
        BoundaryCellCache cache;
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (slot.coord == snap.coord) std::swap(cache, slot.cache);
        }
        auto mesh = chunks.rebuild(snap, &cache);
        const auto bytes = cache.positions.capacity() * sizeof(Vec3) +
                           cache.cells.capacity() * sizeof(BoundaryCellCache::Cell) +
                           cache.ends.capacity() * sizeof(std::size_t) +
                           cache.intervals.capacity() * sizeof(DexelInterval);
        if (!cache.cells.empty() && bytes <= 256 * 1024) {
            std::lock_guard<std::mutex> lock(mutex);
            slot.coord = snap.coord;
            std::swap(cache, slot.cache);
        }
        return mesh;
    }
};

template <typename Model>
void rebuildDirtyParallel(const Model& model, ChunkManager& chunks,
                          std::map<ChunkCoord, ChunkMesh>& visible, TaskPool& pool,
                          std::set<ChunkCoord>& rebuilt, const Aabb* stock = nullptr,
                          const Aabb* cut = nullptr, PreviewCells* cells = nullptr) {
    const auto requests = chunks.consumeDirtyChunks();
    if (requests.empty()) return;
    const auto snapshot = chunks.snapshotBatch(model);
    // 同一帧内模型只读。并行复制局部快照和重建，分批限制峰值内存，
    // 仅在主线程发布，避免每帧创建和销毁一组工作线程。
    // 大量分块时，平面与复杂边界耗时差异大，按完成顺序领取下一块。
    // 只暂存输出，快照数量不超过工作线程数。细网格仍限制在 16 块。
    bool dynamic = false;
    if constexpr (std::is_same_v<Model, TriDexelModel>) {
        dynamic = requests.size() > 32 && model.zGrid.du >= 0.5 &&
                  model.zGrid.dv >= 0.5 && model.xGrid.dv >= 0.5;
    }
    const std::size_t batch = dynamic ? 128 : 16;
    for (std::size_t first = 0; first < requests.size(); first += batch) {
        const auto count = std::min(batch, requests.size() - first);
        std::vector<ChunkBuildOutput> outputs(count);
        auto build = [&](std::size_t i) {
            auto& out = outputs[i];
            out.coord = requests[first + i].coord;
            const auto snap = snapshot(out.coord);
            out.sourceVersion = snap.sourceVersion;
            out.mesh = cells ? cells->build(chunks, snap) : chunks.rebuild(snap);
        };
        std::atomic<std::size_t> next{0};
        pool.parallelFor(0, static_cast<int>(count), [&](int lo, int hi) {
            if (!dynamic) {
                for (int i = lo; i < hi; ++i) build(i);
                return;
            }
            for (;;) {
                const auto i = next.fetch_add(1, std::memory_order_relaxed);
                if (i >= count) break;
                build(i);
            }
        });
        for (auto& out : outputs) {
            if (chunks.publish(out.coord, out.mesh, out.sourceVersion) != PublishResult::Accepted)
                continue;
            if (stock && cut) compactPreviewFaces(out.mesh, *stock, *cut);
            visible[out.coord] = std::move(out.mesh);
            rebuilt.insert(out.coord);
            chunks.markUploaded(out.coord, out.sourceVersion);
        }
    }
}

void status(const NcMillingCallbacks& cb, const std::string& text) {
    if (cb.onStatus) cb.onStatus(text);
}

// D/L/R 参数 → 回转刀具母线：R=0 平底刀；R=D/2 球头刀；中间为圆柱下端圆角刀。
ToolProfile makeNcToolProfile(const NcToolSpec& spec) {
    const double radius = spec.diameter * 0.5;
    const double r = std::clamp(spec.cornerRadius, 0.0, radius);
    if (r <= 1e-9) return makeFlatEndProfile(spec.diameter, spec.length);
    if (r >= radius - 1e-9) return makeBallEndProfile(spec.diameter, spec.length);
    return makeCornerRadiusProfile(spec.diameter, r, spec.length);
}

bool validToolSpec(const NcToolSpec& spec) {
    return spec.diameter > 0.0 && spec.length > 0.0 &&
           spec.cornerRadius >= 0.0 &&
           spec.cornerRadius <= spec.diameter * 0.5 + 1e-9;
}

NcToolSpec toolSpecFor(const NcMillingJob& job, int toolId) {
    const auto it = job.tools.find(toolId);
    if (it != job.tools.end()) return it->second;
    NcToolSpec spec;
    spec.diameter = job.toolDiameter;
    spec.length = job.toolLength;
    spec.cornerRadius = job.toolCornerRadius;
    return spec;
}

struct NcToolRuntime {
    NcToolSpec spec;
    ToolProfile profile;
    ToolMesh toolMesh;
};

// 按 NC 实际用到的 T 号构建刀具表（每个刀号只建一次）。
std::map<int, NcToolRuntime> buildToolRuntimes(const NcMillingJob& job,
                                               const NcProgram& program,
                                               std::size_t totalBlocks,
                                               double dexelStep, double toolChord = 0) {
    std::set<int> used;
    for (std::size_t i = 0; i < totalBlocks && i < program.moves.size(); ++i)
        used.insert(program.moves[i].tool);
    if (used.empty()) used.insert(1);
    std::map<int, NcToolRuntime> out;
    for (int id : used) {
        NcToolRuntime rt;
        rt.spec = toolSpecFor(job, id);
        rt.profile = makeNcToolProfile(rt.spec);
        rt.toolMesh = revolveProfileWithTolerance(
            rt.profile, toolChord > 0 ? toolChord : std::clamp(dexelStep * 0.02, 0.005, 0.05));
        out.emplace(id, std::move(rt));
    }
    return out;
}

double minUsedToolDiameter(const std::map<int, NcToolRuntime>& tools) {
    double minD = 1e300;
    for (const auto& kv : tools) minD = std::min(minD, kv.second.spec.diameter);
    return std::isfinite(minD) ? minD : 33.0;
}

} // namespace

NcMillingSummary runNcMillingJob(const NcMillingJob& jobIn,
                                 const NcMillingCallbacks& input) {
    NcMillingJob job = jobIn;
    NcMillingSummary summary;
    auto callbacks = input;
    if (input.onContacts && input.onPreviewPages && jobIn.collision.enabled) {
        callbacks.onPreviewPages = [&](const auto& progress, const auto& batch) {
            input.onContacts(summary.collisions, summary.effectiveDexelStep);
            return input.onPreviewPages(progress, batch);
        };
    }
    try {
        if (job.ncPath.empty() || job.blankStlPath.empty()) {
            summary.message = "NC 或毛坯 STL 路径为空";
            return summary;
        }
        if (!(job.dexelStep > 0.0) || !(job.chunkSize > 0.0) || !(job.toolDiameter > 0.0) ||
            !(job.toolLength > 0.0)) {
            summary.message = "仿真参数非法（步长/Chunk/刀具尺寸必须为正）";
            return summary;
        }
        if (!validToolSpec(NcToolSpec{job.toolDiameter, job.toolLength,
                                      job.toolCornerRadius})) {
            summary.message = "刀具参数非法（需满足 D>0、L>0、0 ≤ R ≤ D/2）";
            return summary;
        }
        for (const auto& kv : job.tools) {
            if (!validToolSpec(kv.second)) {
                summary.message = "T" + std::to_string(kv.first) +
                                  " 刀具参数非法（需满足 D>0、L>0、0 ≤ R ≤ D/2）";
                return summary;
            }
        }

        // ---- 1. 解析 NC(多方言解析模块自动识别:标准 G 代码 / 海德汉等)----
        status(callbacks, "解析 NC 程序…");
        const camx::nc::Program ncProgram =
            camx::nc::DialectRegistry::instance().parseFile(job.ncPath);
        NcProgram program;
        if (!ncProgram.ok) {
            program.ok = false;
            program.error = ncProgram.error;
        } else {
            program = ncProgramFromNc(ncProgram, job.maxNcLines);
        }
        if (!program.ok) {
            summary.message = program.error;
            return summary;
        }
        if (program.hasRotaryMotion) {
            summary.message = "NC 包含非零旋转轴（A/B/C），本三轴材料去除路径不支持；"
                              "多轴/五轴程序请使用机床仿真";
            return summary;
        }
        if (job.collision.enabled && (ncProgram.unsupported || program.unsupportedArcBlocks ||
            std::any_of(ncProgram.blocks.begin(), ncProgram.blocks.end(),
                        [](const auto& block) { return block.machineCoords; }))) {
            summary.collisions.incomplete = true;
            summary.collisions.warning = "部分指令或机床坐标段未检查";
        }
        std::size_t totalBlocks = program.moves.size();
        if (job.maxBlocks > 0) totalBlocks = std::min(totalBlocks, job.maxBlocks);
        if (totalBlocks == 0) {
            summary.message = "NC 中没有可仿真的运动段";
            return summary;
        }
        summary.totalBlocks = totalBlocks;

        // ---- 2. 读取 STL 并装料（三轴 Z-MAP 高度场）----
        status(callbacks, "读取毛坯 STL…");
        const StlReadResult stl = readStlFile(job.blankStlPath);
        if (!stl.ok) {
            summary.message = stl.error;
            return summary;
        }
        if (callbacks.onStockMesh) callbacks.onStockMesh(stl.mesh);
        if (job.collision.enabled && job.dataModel == SimulationModelKind::ZMap) {
            // A height field would delete material above the flute in a lateral
            // undercut. Select the volumetric model before the first motion.
            const double top = stl.mesh.boundingBox().max.z;
            const bool deep = std::any_of(program.moves.begin(), program.moves.begin()+totalBlocks,
                [&](const NcMove& m) {
                    return m.kind != NcMoveKind::Rapid && !m.spindleStopped &&
                        std::min(m.start.z,m.end.z)+toolSpecFor(job,m.tool).length < top-1e-8;
                });
            if (deep || !isAxisAlignedBox(stl.mesh)) {
                job.dataModel = SimulationModelKind::TriDexel;
                status(callbacks, "碰撞检查使用 Tri-Dexel 保留多层材料");
            }
        }
        const bool automatic = job.dataModel == SimulationModelKind::TriDexel &&
                               job.cutTolerance != 0;
        if (automatic) {
            summary.precision = planTriDexel(job, program, totalBlocks, stl.mesh.boundingBox(),
                                             !isAxisAlignedBox(stl.mesh));
            const auto& plan = summary.precision;
            if (callbacks.onPrecision) callbacks.onPrecision(plan);
            if (!plan.error.empty()) {
                summary.message = plan.error;
                return summary;
            }
            job.dexelStep = plan.gridStep;
            job.arcSagittaTolerance = plan.arcSagitta;
        } else if (job.adaptGridToSmallTool) {
            double minD = 1e300;
            for (std::size_t i = 0; i < totalBlocks && i < program.moves.size(); ++i)
                minD = std::min(minD, toolSpecFor(job, program.moves[i].tool).diameter);
            if (std::isfinite(minD) && minD > 0.0) {
                const double cand = std::clamp(minD / 10.0, 0.05, job.dexelStep);
                if (cand < job.dexelStep - 1e-12) {
                    const Aabb b = stl.mesh.boundingBox();
                    const double nx = (b.max.x - b.min.x) / cand + 1.0;
                    const double ny = (b.max.y - b.min.y) / cand + 1.0;
                    if (nx > 0.0 && ny > 0.0 && nx * ny <= job.maxAdaptiveGridNodes)
                        job.dexelStep = cand;
                }
            }
        }
        summary.effectiveDexelStep = job.dexelStep;
        if (!job.finalOnlyBatch && callbacks.onPath)
            callbacks.onPath(program.moves, job.dexelStep, isAxisAlignedBox(stl.mesh), job.dataModel);

        if (job.dataModel == SimulationModelKind::TriDexel) {
            // ---- Tri-Dexel 三轴分支（用户在下拉框选择 Tri-Dexel）----
            status(callbacks, "生成 Tri-Dexel 毛坯…");
            const Clock::time_point tStockTri = Clock::now();
            MeshStockResult stockResult = makeStockFromMesh(stl.mesh, job.dexelStep, automatic);
            summary.stockBuildSeconds = secondsSince(tStockTri);
            if (!stockResult.ok) {
                summary.message = stockResult.error;
                return summary;
            }
            TriDexelModel model = std::move(stockResult.model);
            CollisionDetector detector(job.collision, summary.collisions, model);
            const Aabb stockAabb = triDexelModelAabb(model);
            if (stockAabb.empty()) {
                summary.message = "毛坯包围盒为空";
                return summary;
            }
            summary.exportChunkOrigin = stockAabb.min;
            summary.exportChunkSize = job.chunkSize;
            summary.exportLayoutBounds = stockAabb;
            summary.exportTwoPointFiveAxis = false;
            if (!job.finalOnlyBatch && callbacks.onTriStock)
                callbacks.onTriStock(model, stockAabb);
            LocalStockTrim trim;
            FlatSweepHistory finishing;
            bool repeatedProfile = false;
            const bool preserveStock = !isAxisAlignedBox(stl.mesh);
            bool original = preserveStock;
            StockChunks visible;
            auto useDexelChunks = [&] {
                original = false;
                visible =
                    buildStockChunkMeshes(stl.mesh, stockAabb.min, job.chunkSize);
            };
            if (original)
                visible = originalStockChunks(stl.mesh, stockAabb.min, job.chunkSize, 0);
            else
                useDexelChunks();
            summary.initialChunks = visible.size();
            status(callbacks, "生成毛坯显示网格…");
            ChunkPageBuilder pageBuilder;
            pageBuilder.reset(stockAabb);
            if (callbacks.onPreviewPages) {
                const NcMillingProgress p{0, totalBlocks, 0};
                if (!callbacks.onPreviewPages(p, pageBuilder.build(visible, true))) {
                    summary.cancelled = true;
                    return summary;
                }
            } else if (callbacks.onPreview) {
                const auto initial =
                    std::make_shared<const TriMesh>(mergeVisible(visible));
                if (!callbacks.onPreview({0, totalBlocks, 0}, initial)) {
                    summary.cancelled = true;
                    return summary;
                }
            }
            if (callbacks.cancelled && callbacks.cancelled()) {
                summary.cancelled = true;
                return summary;
            }
            // 首帧毛坯直显后开启显示侧修棱（只作用于显示页，不改 Tri-Dexel 真值）。
            pageBuilder.setChunkSize(job.chunkSize);
            SurfaceReconstructionConfig surface;
            surface.stockReference = pageBuilder.setStockReferenceMesh(stl.mesh);
            const bool shaped = bool(surface.stockReference);
            if (shaped) surface.extraction = SurfaceExtractionMode::SmoothBoundaryLoop;
            ChunkManager chunks(ChunkManagerConfig{stockAabb.min, job.chunkSize, 1, shaped},
                                GeometryTolerance{}, surface);

            std::map<int, NcToolRuntime> tools =
                buildToolRuntimes(job, program, totalBlocks, job.dexelStep, summary.precision.toolChord);
            int activeTool = program.moves.empty() ? tools.begin()->first
                                                   : program.moves.front().tool;
            const NcToolRuntime& firstToolRt = tools.at(activeTool);
            summary.toolMesh = firstToolRt.toolMesh.mesh;
            if (callbacks.onToolNumber) callbacks.onToolNumber(activeTool);
            if (callbacks.onToolMesh) callbacks.onToolMesh(firstToolRt.toolMesh.mesh);

            const Vec3 toolAxis{0.0, 0.0, 1.0};
            if (callbacks.onToolPose && !program.moves.empty())
                callbacks.onToolPose(
                    makeToolPose(program.moves.front().start, toolAxis));

            const double minToolDiameter = minUsedToolDiameter(tools);
            const InterpolationConfig adaptiveInterp = adaptiveInterpolationForTool(
                minToolDiameter * 0.5, std::max(0.02, job.dexelStep * 0.1),
                std::min(8.0, minToolDiameter * 0.25), 0.05);
            MotionSegmentOptions options;
            options.interpolation = adaptiveInterp;
            options.useGpu = true;
            options.preferAnalyticCorrection = true;
            options.sweepGeometry = SweepGeometry::Discrete;
            options.roiFastPath = true;

            const unsigned hc = std::max(1u, std::thread::hardware_concurrency());
            TaskPool pool(hc > 1 ? hc - 1 : 1, 64);
            std::set<ChunkCoord> rebuilt;
            MotionSegmentProcessor proc(GeometryTolerance{}, options, &pool);
            summary.gpuAvailable = proc.gpuAvailable();
            if (!summary.gpuAvailable)
                status(callbacks, "GPU 采样不可用，使用 CPU 精确回退（会非常慢）");

            ArcFlattenOptions flatten;
            flatten.sagittaTolerance = job.arcSagittaTolerance > 0.0
                                           ? job.arcSagittaTolerance
                                           : std::max(0.05, job.dexelStep * 0.5);
            flatten.maxAngleRad = 3.14159265358979323846 / 180.0 *
                                  std::clamp(job.arcMaxAngleDeg, 0.1, 90.0);
            const double stockTop = stockAabb.max.z;
            std::vector<FlatPass> passes;
            bool canTrim = shaped;
            auto addPass = [&](const NcMove& m, double radius) {
                // NC 小数舍入可能使同一直线的进退刀段相差几万分之一毫米。
                if (!passes.empty()) {
                    auto& prev = passes.back();
                    const Vec3 d = (prev.end - prev.start).normalized();
                    if (prev.end == m.start && prev.radius == radius &&
                        d.dot(m.end - m.start) > 0 &&
                        d.cross(m.end - prev.start).length() <= 0.0002) {
                        prev.end = m.end;
                        return;
                    }
                }
                passes.push_back({m.start, m.end, radius});
            };

            auto exactSurface = [&](std::map<ChunkCoord, ChunkMesh>& result) {
                if (!preserveStock || summary.rejectedMoves) return false;
                if (canTrim &&
                    trimFlatStock(stl.mesh, passes, stockAabb.min, job.chunkSize,
                                  model.version + 1, result)) return true;
                if (repeatedProfile && finishing.build(stl.mesh, stockAabb.min, job.chunkSize,
                                                        model.version + 1, result)) return true;
                return trim.build(stl.mesh, stockAabb, job.dexelStep, job.chunkSize,
                                  model.version + 1, result, &pool);
            };
            auto emitPreview = [&](const NcMillingProgress& p, bool fit) -> bool {
                if (callbacks.onPreviewPages)
                    return callbacks.onPreviewPages(p, pageBuilder.build(visible, fit));
                if (!callbacks.onPreview) return true;
                const auto mesh = std::make_shared<const TriMesh>(mergeVisible(visible));
                return callbacks.onPreview(p, mesh);
            };

            std::size_t processed = 0;
            std::uint64_t segmentId = 0;
            double simSeconds = 0.0;
            double rebuildSeconds = 0.0;
            auto returnCancelled = [&]() -> NcMillingSummary {
                summary.cancelled = true;
                summary.processedBlocks = processed;
                summary.simulationSeconds = simSeconds;
                summary.rebuildSeconds = rebuildSeconds;
                return summary;
            };

            Aabb cut{{1, 1, 1}, {0, 0, 0}};
            const bool preview = callbacks.onPreviewPages || callbacks.onPreview;
            auto applyResult = [&](const MotionSegmentResult& r) {
                if (job.collision.enabled && !r.changedRays.empty()) detector.invalidate(r.changedRegion);
                if (!r.changedRays.empty() && !r.changedRegion.empty()) {
                    if (cut.empty()) cut = r.changedRegion;
                    for (int k = 0; k < 3; ++k) {
                        cut.min[k] = std::min(cut.min[k], r.changedRegion.min[k]);
                        cut.max[k] = std::max(cut.max[k], r.changedRegion.max[k]);
                    }
                }
                ++summary.processCalls;
                summary.poseSamples += r.stats.poseCount;
                for (int a = 0; a < 3; ++a) {
                    if (r.stats.gpuPath[a]) ++summary.gpuAxisCalls;
                    if (r.stats.fallback[a]) ++summary.fallbackAxisCalls;
                    summary.samplingSeconds[a] += r.stats.samplingMs[a] / 1000.0;
                }
                summary.interpSeconds += r.stats.interpolateMs / 1000.0;
                summary.validateSeconds += r.stats.validateMs / 1000.0;
                summary.booleanSeconds += r.stats.booleanMs / 1000.0;
                summary.chunkMarkSeconds += r.stats.chunkMarkMs / 1000.0;
                if (r.status == MotionSegmentStatus::Applied ||
                    r.status == MotionSegmentStatus::NoInteraction) {
                    ++summary.appliedMoves;
                } else {
                    ++summary.rejectedMoves;
                if (job.collision.enabled) summary.collisions.incomplete = true;
                    if (summary.message.empty()) summary.message = r.message;
                }
            };

            // 只允许一帧在途。工作线程读局部快照，仿真线程独占材料、脏标记和发布。
            const bool animate = preview && !job.finalOnlyBatch;
            PreviewCells cells(animate && job.chunkSize <= 32 * model.zGrid.du &&
                               std::size_t(model.zGrid.uCount) * model.zGrid.vCount >= 500000);
            SegmentRebuildPipeline pipeline(pool, [&](const ChunkSnapshot& snap) {
                return cells.build(chunks, snap);
            }, 16);
            std::size_t pendingEnd = 0;
            Aabb pendingCut;
            auto finishFrame = [&]() {
                if (!pendingEnd) return true;
                const auto start = Clock::now();
                pipeline.waitAll();
                for (const auto& rc : pipeline.collect(chunks, visible)) {
                    compactPreviewFaces(visible.at(rc.coord), stockAabb, pendingCut);
                    rebuilt.insert(rc.coord);
                }
                rebuildSeconds += secondsSince(start);
                const auto end = pendingEnd;
                pendingEnd = 0;
                return emitPreview({end, totalBlocks, int(100.0 * end / totalBlocks)}, false);
            };
            // 大毛坯一次可能跨越数百块，延长合并窗口，限制重复重建。
            double batchMs = 40.0;
            std::size_t i = 0;
            while (i < totalBlocks) {
                if (callbacks.cancelled && callbacks.cancelled())
                    return returnCancelled();
                const Clock::time_point frameStart = Clock::now();
                const std::size_t frameFirst = i;
                std::size_t deferUntil = 0;
                while (i < totalBlocks) {
                    if (animate && i > frameFirst) {
                        if (program.moves[i].tool != activeTool) break;
                        const double elapsed = secondsSince(frameStart) * 1000.;
                        if (elapsed >= batchMs && !deferUntil) {
                            // Prefer the end of a contour to a partial helical turn.
                            // Keep cancellation and progress live at every NC block.
                            if (!repeatedProfile) break;
                            // Bound the look-ahead. When a finishing turn is nearby, publish
                            // its complete footprint rather than meshing an unfinished helix.
                            deferUntil = i;
                            for (auto j = i; j < std::min(totalBlocks, i + 64); ++j) {
                                const auto& prev = program.moves[j - 1];
                                const auto& next = program.moves[j];
                                if (next.tool != activeTool || next.kind == NcMoveKind::Rapid ||
                                    (prev.start.z == prev.end.z && next.start.z != next.end.z)) {
                                    deferUntil = j;
                                    break;
                                }
                            }
                        }
                        if (deferUntil && i >= deferUntil) break;
                    }
                    if (callbacks.cancelled && callbacks.cancelled())
                        return returnCancelled();
                    const NcMove& move = program.moves[i];
                    const auto toolIt = tools.find(move.tool);
                    const NcToolRuntime& rt =
                        toolIt != tools.end() ? toolIt->second : firstToolRt;
                    if (move.tool != activeTool) {
                        if (!finishFrame()) return returnCancelled();
                        activeTool = move.tool;
                        if (callbacks.onToolNumber) callbacks.onToolNumber(activeTool);
                        if (callbacks.onToolMesh)
                            callbacks.onToolMesh(rt.toolMesh.mesh);
                    }
                    SegmentPrecision segment;
                    if (automatic) {
                        segment = planSegment(summary.precision, move,
                                              rt.spec.diameter, rt.spec.cornerRadius);
                        if (segment.poseStep > 0) proc.setLinearStep(segment.poseStep);
                    }
                    const ToolPose startPose = makeToolPose(move.start, toolAxis);
                    const ToolPose endPose = makeToolPose(move.end, toolAxis);
                    std::size_t advance = 1;
                    const auto recordChange = [&](const MotionSegmentResult& r, double first,
                                                  double end, std::size_t count) {
                        if (animate && callbacks.onTriChange && !r.changedRays.empty())
                            callbacks.onTriChange(model,r.changedRays,r.changedRegion,
                                                  first,end,&move,count,rt.spec);
                    };
                    detector.checkMove(move, rt.spec.diameter, rt.spec.length, rt.spec.cornerRadius,
                                       static_cast<int>(i + 1));
                    const bool rapidAboveStock =
                        move.kind == NcMoveKind::Rapid &&
                        std::min(move.start.z, move.end.z) > stockTop + 1e-9;
                    if ((job.collision.enabled && (move.spindleStopped || move.kind == NcMoveKind::Rapid)) ||
                        rapidAboveStock ||
                        (!job.includeRapids && move.kind == NcMoveKind::Rapid)) {
                        ++summary.skippedRapids;
                    } else if (automatic && (move.kind == NcMoveKind::Arc || !segment.analyticFlat) &&
                               PlanarToolSweep::supports(move, rt.spec.cornerRadius, rt.spec.length)) {
                        const auto t0 = Clock::now();
                        const PlanarToolSweep sweep(move, rt.spec.diameter * .5,
                                                     rt.spec.cornerRadius, rt.spec.length);
                        const auto result = cutToolSweep(model, proc, chunks, pool, move.start,
                                                         move.end, rt.spec, stockAabb, ++segmentId, &sweep);
                        if (move.kind == NcMoveKind::Arc) ++summary.analyticArcs;
                        else ++summary.analyticRoundedLines;
                        if (!result.changedRays.empty()) {
                            canTrim = false;
                            finishing.disable();
                            if (preserveStock) {
                                // 非箱形毛坯的原面裁剪仍需折线历史，材料区间由解析扫掠直接产生。
                                auto options = flatten;
                                options.sagittaTolerance = segment.arcSagitta;
                                const auto points = flattenArc(move, options);
                                for (std::size_t j = 1; j < points.size(); ++j)
                                    trim.add(makeToolPose(points[j-1], toolAxis),
                                             makeToolPose(points[j], toolAxis),
                                             rt.spec.diameter, rt.spec.cornerRadius, rt.spec.length);
                            }
                        }
                        simSeconds += secondsSince(t0);
                        recordChange(result,i,i+1,1);
                        applyResult(result);
                    } else if (move.kind == NcMoveKind::Arc) {
                        const bool flat = rt.spec.cornerRadius <= 1e-9;
                        auto chord = flatten;
                        if (automatic) chord.sagittaTolerance = segment.arcSagitta;
                        else if (flat) chord.sagittaTolerance = std::min(chord.sagittaTolerance, .002);
                        const bool full = move.start == move.end;
                        const double orbit = std::hypot(move.start.x - move.arcCenter.x,
                                                        move.start.y - move.arcCenter.y);
                        const bool disk =
                            flat && full && orbit > 0 && orbit <= rt.spec.diameter * .5;
                        Vec3 center{move.arcCenter.x, move.arcCenter.y, move.start.z};
                        auto spec = rt.spec;
                        if (disk) spec.diameter += 2 * orbit;
                        const auto points =
                            disk ? std::vector<Vec3>{center, center} : flattenArc(move, chord);
                        std::vector<NcMove> lines;
                        if (flat && !disk && move.start.z == move.end.z) {
                            lines.reserve(points.size() - 1);
                            for (std::size_t k = 1; k < points.size(); ++k) {
                                auto& line = lines.emplace_back();
                                line.kind = NcMoveKind::Linear;
                                line.start = points[k - 1];
                                line.end = points[k];
                                line.tool = move.tool;
                            }
                        }
                        for (std::size_t k = 0; k + 1 < points.size();) {
                            if (callbacks.cancelled && callbacks.cancelled())
                                return returnCancelled();
                            const Clock::time_point t0 = Clock::now();
                            MotionSegmentResult r;
                            auto n = lines.empty() ? 0
                                                   : cutFlatBatch(model, proc, chunks, &lines[k],
                                                                  lines.size() - k, spec, stockAabb,
                                                                  segmentId + 1, r);
                            if (!n) {
                                n = 1;
                                r = flat
                                        ? cutToolSweep(model, proc, chunks, pool, points[k],
                                                      points[k + 1], spec, stockAabb, segmentId + 1)
                                        : proc.process(model, rt.profile, rt.toolMesh,
                                                       makeToolPose(points[k], toolAxis),
                                                       makeToolPose(points[k + 1], toolAxis),
                                                       segmentId + 1, &chunks);
                            }
                            segmentId += n;
                            summary.appliedMoves += n - 1;
                            summary.processCalls += n - 1;
                            summary.arcChords += n;
                            if (!r.changedRays.empty()) canTrim = false;
                            if (preserveStock) {
                                if (flat)
                                    repeatedProfile |=
                                        disk || move.helical || summary.arcChords > 96;
                                else if (!r.changedRays.empty())
                                    finishing.disable();
                                for (std::size_t j = k; j < k + n; ++j) {
                                    if (flat)
                                        finishing.add(points[j], points[j + 1], spec.diameter * .5,
                                                      spec.length, stockAabb);
                                    if (!r.changedRays.empty())
                                        trim.add(makeToolPose(points[j], toolAxis),
                                                 makeToolPose(points[j + 1], toolAxis),
                                                 spec.diameter, spec.cornerRadius, spec.length);
                                }
                            }
                            k += n;
                            simSeconds += secondsSince(t0);
                            recordChange(r,i+double(k-n)/(points.size()-1),
                                         i+double(k)/(points.size()-1),1);
                            applyResult(r);
                        }
                    } else {
                        const Clock::time_point t0 = Clock::now();
                        const bool planarLine = move.kind == NcMoveKind::Linear &&
                            rt.spec.cornerRadius <= 1e-9 && move.start.z == move.end.z &&
                            (move.end - move.start).lengthSq() > 1e-18;
                        MotionSegmentResult r;
                        // Above this height the non-cutting parts cannot touch stock.
                        // Fixture tests in a batch are independent of material removal.
                        const auto count = planarLine &&
                            (!job.collision.enabled || move.start.z + rt.spec.length >= stockTop)
                            ? cutFlatBatch(model, proc, chunks, &move, totalBlocks - i,
                                           rt.spec, stockAabb, segmentId + 1, r)
                            : 0;
                        if (count) {
                            if (job.collision.enabled)
                                for (std::size_t j = 1; j < count; ++j)
                                    detector.checkMove(program.moves[i+j], rt.spec.diameter, rt.spec.length,
                                                       rt.spec.cornerRadius, static_cast<int>(i+j+1));
                            advance = count;
                            summary.appliedMoves += count - 1;
                            summary.processCalls += count - 1;
                        } else {
                            r = planarLine || (rt.spec.cornerRadius <= 1e-9 && move.start.z != move.end.z)
                                ? cutToolSweep(model, proc, chunks, pool, move.start, move.end,
                                              rt.spec, stockAabb, segmentId + 1)
                                : proc.process(model, rt.profile, rt.toolMesh, startPose, endPose,
                                               segmentId + 1, &chunks);
                        }
                        if (preserveStock && rt.spec.cornerRadius <= 1e-9 &&
                            (move.kind == NcMoveKind::Linear || !r.changedRays.empty())) {
                            for (std::size_t j=0;j<advance;++j) {
                                const auto& m = program.moves[i+j];
                                finishing.add(m.start,m.end,rt.spec.diameter*.5,rt.spec.length,stockAabb);
                            }
                        } else if (!r.changedRays.empty()) finishing.disable();
                        if (preserveStock && !r.changedRays.empty()) {
                            for (std::size_t j = 0; j < advance; ++j) {
                                const auto& m = program.moves[i+j];
                                trim.add(makeToolPose(m.start, toolAxis), makeToolPose(m.end, toolAxis),
                                         rt.spec.diameter, rt.spec.cornerRadius, rt.spec.length);
                            }
                        }
                        if (canTrim && !r.changedRays.empty()) {
                            if (!planarLine || move.start.z + rt.spec.length < stockTop)
                                canTrim = false;
                            else {
                                for (std::size_t j = 0; j < advance; ++j)
                                    addPass(program.moves[i+j], rt.spec.diameter * 0.5);
                                // 限制重复遍历的成本，大规模刀路使用增量 Dexel 分块。
                                if (passes.size() * stl.mesh.triangles.size() > 1000000)
                                    canTrim = false;
                            }
                        }
                        segmentId += advance;
                        simSeconds += secondsSince(t0);
                        recordChange(r,i,i+advance,advance);
                        applyResult(r);
                    }
                    i += advance;
                    processed = i;
                    summary.processedBlocks = processed;
                    if (callbacks.onProgress)
                        callbacks.onProgress({i, totalBlocks, int(100.0 * i / totalBlocks)});
                    if (!animate && callbacks.onToolPose)
                        callbacks.onToolPose(makeToolPose(program.moves[i - 1].end, toolAxis));
                }
                // 先发布上一帧，再更新刀位。此时本帧的变化仍只存在于 tracker。
                if (!finishFrame()) return returnCancelled();
                if (animate && callbacks.onToolPose)
                    callbacks.onToolPose(makeToolPose(program.moves[i - 1].end, toolAxis));
                if (animate && i < totalBlocks) {
                    const auto start = Clock::now();
                    // 通槽完成即可发布原面裁剪结果。保留通用分块和脏标记，
                    // 后续进入盲槽或换刀时仍能从累计的真实材料状态恢复。
                    std::map<ChunkCoord, ChunkMesh> local;
                    // A partial layer may need the dexel preview. Keep recording the
                    // strokes so the completed contour can still be trimmed at export.
                    if ((original || repeatedProfile) && exactSurface(local)) {
                        if (repeatedProfile)
                            batchMs=std::clamp(2000.*secondsSince(start),60.,220.);
                        rebuildSeconds += secondsSince(start);
                        visible.swap(local);
                        const bool keep = emitPreview({i, totalBlocks, int(100.0 * i / totalBlocks)}, false);
                        visible.swap(local);
                        if (!keep) return returnCancelled();
                    } else if (chunks.pendingDirtyCount() > 128) {
                        if (original) useDexelChunks();
                        // 大批量时串行生成快照会让工作线程饥饿。分批并行复制并及时发布，
                        // 避免在途结果保留上千份完整网格。
                        batchMs = 200.0;
                        rebuildDirtyParallel(model, chunks, visible, pool, rebuilt,
                                             &stockAabb, &cut, &cells);
                        rebuildSeconds += secondsSince(start);
                        if (!emitPreview({i, totalBlocks, int(100.0 * i / totalBlocks)}, false))
                            return returnCancelled();
                    } else {
                        if (original) useDexelChunks();
                        batchMs = repeatedProfile ? 200.0 : 40.0;
                        pendingEnd = i;
                        pendingCut = cut;
                        pipeline.submitDirty(model, chunks);
                        rebuildSeconds += secondsSince(start);
                    }
                }
            }
            if (callbacks.cancelled && callbacks.cancelled())
                return returnCancelled();

            status(callbacks, "重建最终网格…");
            const Clock::time_point tFinal = Clock::now();
            const bool trimmed = exactSurface(visible);
            if (!trimmed && original) useDexelChunks();
            if (!trimmed)
                rebuildDirtyParallel(model, chunks, visible, pool, rebuilt,
                                     preview ? &stockAabb : nullptr, &cut);
            rebuildSeconds += secondsSince(tFinal);
            if (!emitPreview({processed, totalBlocks, 100}, false)) return returnCancelled();

            // 动画保留原始毛坯块。只在生成可导出网格时统一细分共享边，避免
            // 每帧把邻接的未切削矩形变成扇形细长三角片。
            if (!trimmed && (job.retainFinalMesh || job.buildDisplayChunks)) {
                const auto start = Clock::now();
                if (preview) {
                    // 压缩只会减少索引数，缝合前恢复有变化的原始块。
                    for (const auto& key : rebuilt) {
                        const auto& raw = chunks.find(key)->frontCpuMesh;
                        if (visible.at(key).indices.size() != raw.indices.size()) visible.at(key) = raw;
                    }
                }
                stitchStockChunkBoundaries(visible, {rebuilt.begin(), rebuilt.end()},
                                           stockAabb.min, job.chunkSize);
                rebuildSeconds += secondsSince(start);
            }
            summary.simulationSeconds = simSeconds;
            summary.rebuildSeconds = rebuildSeconds;
            summary.finalChunks = visible.size();
            summary.processedBlocks = processed;
            if (job.retainFinalMesh) summary.finalMesh = mergeVisible(visible);
            if (job.buildExportMesh) summary.exportMesh = trimmed ? mergeVisible(visible)
                                                                  : reconstructTriDexelExportMesh(model);
            if (job.retainStock) summary.triDexelStock = std::move(model);
            if (job.buildDisplayChunks) summary.displayChunks = std::move(visible);
            summary.ok = true;
            return summary;
        }

        // With a separate box preview, the GUI interpolates between these checkpoints.
        // Avoid remeshing every 8 ms. Keep the original cadence for other consumers.
        const double frameBudgetMs = !job.finalOnlyBatch && callbacks.onPath &&
                                    isAxisAlignedBox(stl.mesh) ? 64.0 : 8.0;
        status(callbacks, "生成 Z-MAP 毛坯…");
        const Clock::time_point tStock = Clock::now();
        ZMapStockResult stockResult = makeZMapStockFromMesh(stl.mesh, job.dexelStep);
        summary.stockBuildSeconds = secondsSince(tStock);
        if (!stockResult.ok) {
            summary.message = stockResult.error;
            return summary;
        }
        ZMapModel model = std::move(stockResult.model);
        CollisionDetector detector(job.collision, summary.collisions, model);
        const Aabb stockAabb = model.bounds();
        if (stockAabb.empty()) {
            summary.message = "毛坯包围盒为空";
            return summary;
        }
        summary.exportChunkOrigin = stockAabb.min;
        summary.exportChunkSize = job.chunkSize;
        summary.exportLayoutBounds = stockAabb;
        summary.exportTwoPointFiveAxis = true;
        ChunkManager chunks(ChunkManagerConfig{stockAabb.min, job.chunkSize, 1},
                            GeometryTolerance{});
        // 未切削区域直接用毛坯 STL 直显（2.5D XY tile 键）。
        std::map<ChunkCoord, ChunkMesh> visible =
            buildStockTileMeshes(stl.mesh, stockAabb, job.chunkSize);
        summary.initialChunks = visible.size();
        status(callbacks, "生成毛坯显示网格…");
        ChunkPageBuilder pageBuilder;
        pageBuilder.reset(stockAabb);
        if (callbacks.onPreviewPages) {
            const NcMillingProgress p{0, totalBlocks, 0};
            if (!callbacks.onPreviewPages(p, pageBuilder.build(visible, true))) {
                summary.cancelled = true;
                return summary;
            }
        } else if (callbacks.onPreview) {
            const auto initial = std::make_shared<const TriMesh>(mergeVisible(visible));
            if (!callbacks.onPreview({0, totalBlocks, 0}, initial)) {
                summary.cancelled = true;
                return summary;
            }
        }
        if (callbacks.cancelled && callbacks.cancelled()) {
            summary.cancelled = true;
            return summary;
        }

        // ---- 3. 刀具与 Z-MAP 扫掠处理器（支持 T1/T2 多刀换刀）----
        std::map<int, NcToolRuntime> tools =
            buildToolRuntimes(job, program, totalBlocks, job.dexelStep);
        int activeTool = program.moves.empty() ? tools.begin()->first
                                               : program.moves.front().tool;
        const NcToolRuntime& firstToolRt = tools.at(activeTool);
        summary.toolMesh = firstToolRt.toolMesh.mesh;
        if (callbacks.onToolNumber) callbacks.onToolNumber(activeTool);
        if (callbacks.onToolMesh) callbacks.onToolMesh(firstToolRt.toolMesh.mesh);

        const Vec3 toolAxis{0.0, 0.0, 1.0};
        if (callbacks.onToolPose && !program.moves.empty())
            callbacks.onToolPose(makeToolPose(program.moves.front().start, toolAxis));

        const unsigned hc = std::max(1u, std::thread::hardware_concurrency());
        TaskPool pool(hc > 1 ? hc - 1 : 1, 64);
        std::set<ChunkCoord> rebuilt;
        ZMapSweepProcessor proc(&pool);
        summary.gpuAvailable = false; // 三轴 Z-MAP 由 CPU 高度场解析扫掠

        ArcFlattenOptions flatten;
        flatten.sagittaTolerance = job.arcSagittaTolerance > 0.0
                                       ? job.arcSagittaTolerance
                                       : std::max(0.05, job.dexelStep * 0.5);
        flatten.maxAngleRad = 3.14159265358979323846 / 180.0 *
                              std::clamp(job.arcMaxAngleDeg, 0.1, 90.0);

        const double stockTop = stockAabb.max.z;
        // 帧末统一重建一次 dirty tile 并回调一次预览（一帧可跨大量 NC 运动块）。

        auto emitPreview = [&](const NcMillingProgress& p, bool fit) -> bool {
            if (callbacks.onPreviewPages) {
                return callbacks.onPreviewPages(p, pageBuilder.build(visible, fit));
            }
            if (!callbacks.onPreview) return true;
            const auto mesh = std::make_shared<const TriMesh>(mergeVisible(visible));
            return callbacks.onPreview(p, mesh);
        };

        std::size_t processed = 0;
        std::uint64_t segmentId = 0;
        std::size_t applied = 0;
        std::size_t chords = 0;
        double simSeconds = 0.0;
        double rebuildSeconds = 0.0;

        auto applySegment = [&](const ToolProfile& profile, const ToolPose& startPose,
                                const ToolPose& endPose) {
            const Clock::time_point t0 = Clock::now();
            const ZMapSweepResult r = proc.process(model, profile, startPose, endPose,
                                                   ++segmentId);
            const double dt = secondsSince(t0);
            simSeconds += dt;
            summary.booleanSeconds += dt;
            ++summary.processCalls;
            summary.poseSamples += 1;
            if (r.status == ZMapSweepStatus::Applied) {
                ++applied;
                if (r.changedCells > 0) {
                    const Clock::time_point tMark = Clock::now();
                    detector.invalidate(r.changedRegion);
                    chunks.markDirtyZMap(r.changedRegion, model.version);
                    summary.chunkMarkSeconds += secondsSince(tMark);
                }
            } else if (r.status == ZMapSweepStatus::NoInteraction) {
                ++applied;
            } else {
                ++summary.rejectedMoves;
                if (job.collision.enabled) summary.collisions.incomplete = true;
                if (summary.message.empty())
                    summary.message = r.message.empty() ? "Z-MAP 扫掠失败" : r.message;
            }
        };

        auto returnCancelled = [&]() -> NcMillingSummary {
            summary.cancelled = true;
            summary.processedBlocks = processed;
            summary.appliedMoves = applied;
            summary.arcChords = chords;
            summary.simulationSeconds = simSeconds;
            summary.rebuildSeconds = rebuildSeconds;
            return summary;
        };

        // 只看结果：过程中不重建/刷新网格，仅在全部运动完成后重建并刷新一次。
        std::size_t i = 0;
        while (i < totalBlocks) {
            if (callbacks.cancelled && callbacks.cancelled())
                return returnCancelled();
            const Clock::time_point frameStart = Clock::now();
            const std::size_t frameFirst = i;
            // 本帧 8 ms 预算内尽量多处理 NC 运动块：只改写 Z-MAP 高度并标记 dirty。
            while (i < totalBlocks) {
                if (i > frameFirst) {
                    const double elapsedMs =
                        std::chrono::duration<double, std::milli>(Clock::now() - frameStart)
                            .count();
                    if (elapsedMs >= frameBudgetMs) break;
                }
                if (callbacks.cancelled && callbacks.cancelled())
                    return returnCancelled();
                const NcMove& move = program.moves[i];
                const auto toolIt = tools.find(move.tool);
                const NcToolRuntime& rt =
                    toolIt != tools.end() ? toolIt->second : firstToolRt;
                if (move.tool != activeTool) {
                    activeTool = move.tool;
                    if (callbacks.onToolNumber) callbacks.onToolNumber(activeTool);
                    if (callbacks.onToolMesh) callbacks.onToolMesh(rt.toolMesh.mesh);
                }
                const ToolPose startPose = makeToolPose(move.start, toolAxis);
                const ToolPose endPose = makeToolPose(move.end, toolAxis);
                detector.checkMove(move, rt.spec.diameter, rt.spec.length, rt.spec.cornerRadius,
                                   static_cast<int>(i + 1));
                const bool rapidAboveStock =
                    move.kind == NcMoveKind::Rapid &&
                    std::min(move.start.z, move.end.z) > stockTop + 1e-9;
                if ((job.collision.enabled && (move.spindleStopped || move.kind == NcMoveKind::Rapid)) ||
                        rapidAboveStock ||
                    (!job.includeRapids && move.kind == NcMoveKind::Rapid)) {
                    ++summary.skippedRapids;
                } else if (move.kind == NcMoveKind::Arc) {
                    const std::vector<Vec3> points = flattenArc(move, flatten);
                    for (std::size_t k = 0; k + 1 < points.size(); ++k) {
                        if (callbacks.cancelled && callbacks.cancelled())
                            return returnCancelled();
                        applySegment(rt.profile, makeToolPose(points[k], toolAxis),
                                     makeToolPose(points[k + 1], toolAxis));
                        ++chords;
                    }
                } else {
                    applySegment(rt.profile, startPose, endPose);
                }
                ++i;
                processed = i;
                summary.processedBlocks = processed;
                const int percent =
                    static_cast<int>(100.0 * static_cast<double>(processed) /
                                     static_cast<double>(totalBlocks));
                if (callbacks.onProgress)
                    callbacks.onProgress({processed, totalBlocks, percent});
                if (callbacks.onToolPose) callbacks.onToolPose(endPose);
            }

            // 帧末：动画模式最多重建一次 dirty tile、最多刷新一次视图；
            // 只看结果模式跳过所有中间重建/刷新，收尾时统一提交最终网格。
            const bool frameUpdate =
                !job.finalOnlyBatch && i < totalBlocks && i > frameFirst;
            if (frameUpdate) {
                const Clock::time_point tRebuild = Clock::now();
                rebuildDirtyParallel(model, chunks, visible, pool, rebuilt);
                stitchStockChunkBoundaries(visible, {rebuilt.begin(), rebuilt.end()}, stockAabb.min, job.chunkSize);
                rebuilt.clear();
                rebuildSeconds += secondsSince(tRebuild);
                const int percent =
                    static_cast<int>(100.0 * static_cast<double>(processed) /
                                     static_cast<double>(totalBlocks));
                if (!emitPreview({processed, totalBlocks, percent}, false))
                    return returnCancelled();
            }
        }

        if (callbacks.cancelled && callbacks.cancelled())
            return returnCancelled();

        // ---- 4. 最终重建与预览（收尾帧）----
        status(callbacks, "重建最终网格…");
        const Clock::time_point tFinal = Clock::now();
        rebuildDirtyParallel(model, chunks, visible, pool, rebuilt);
        stitchStockChunkBoundaries(visible, {rebuilt.begin(), rebuilt.end()}, stockAabb.min, job.chunkSize);
        rebuilt.clear();
        rebuildSeconds += secondsSince(tFinal);

        emitPreview({processed, totalBlocks, 100}, false);
        if (job.retainFinalMesh) summary.finalMesh = mergeVisible(visible);
        if (job.buildExportMesh) summary.exportMesh = reconstructZMapExportMesh(model);
        if (job.retainStock) summary.stock = std::move(model);

        summary.simulationSeconds = simSeconds;
        summary.rebuildSeconds = rebuildSeconds;
        summary.finalChunks = visible.size();
        summary.processedBlocks = processed;
        summary.appliedMoves = applied;
        summary.arcChords = chords;
        if (job.buildDisplayChunks) summary.displayChunks = std::move(visible);
        summary.ok = true;
        return summary;
    } catch (const std::exception& e) {
        summary.ok = false;
        summary.message = std::string("仿真异常：") + e.what();
        return summary;
    } catch (...) {
        summary.ok = false;
        summary.message = "仿真异常：未知错误";
        return summary;
    }
}

} // namespace camx::sim
