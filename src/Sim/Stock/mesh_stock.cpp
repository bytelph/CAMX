#include "Sim/Stock/mesh_stock.h"

#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Common/dexel_axis.h"
#include "Sim/Sweep/dexel_projection.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <set>
#include <thread>
#include <vector>

namespace camx::sim {

namespace {

constexpr int kBinsPerAxis = 64;
constexpr int kMaxFillThreads = 8;

bool rayTriangle(const Vec3& o, const Vec3& d, const Vec3& a, const Vec3& b,
                 const Vec3& c, double& t) {
    const Vec3 e1 = b - a;
    const Vec3 e2 = c - a;
    const Vec3 p = d.cross(e2);
    const double det = e1.dot(p);
    if (std::fabs(det) < 1e-12) return false;
    const double inv = 1.0 / det;
    const Vec3 s = o - a;
    const double u = inv * s.dot(p);
    if (u < -1e-9 || u > 1.0 + 1e-9) return false;
    const Vec3 q = s.cross(e1);
    const double v = inv * d.dot(q);
    if (v < -1e-9 || u + v > 1.0 + 1e-9) return false;
    t = inv * e2.dot(q);
    return true;
}

// 计算某一世界轴的采样节点：区间数取 round(span/step)，再将实际步长微调为
// span/区间数，使轴的 min/max 两端都精确落在 lattice 平面上。这样毛坯的顶/底/
// 侧面不会落在网格半格中，切削边界与水平面交线可由 X/Y/Z 三个方向同时精确
// 采样，避免 1mm 网格上的阶梯状锯齿；步长变化最大约 1/(区间数)（大毛坯远小于
// 1%）。
struct StockAxisNodes {
    int count = 1;   // 节点数
    double origin = 0.0;
    double step = 1.0;
};

StockAxisNodes axisNodes(double lo, double hi, double step, bool strictSpacing) {
    const double span = std::max(0.0, hi - lo);
    if (!(span > 1e-12)) return {1, lo, step};
    const double raw = span / step;
    const int intervals =
        std::max(1, static_cast<int>(std::max(1.0, strictSpacing ? std::ceil(raw) : std::round(raw))));
    return {intervals + 1, lo, span / static_cast<double>(intervals)};
}

void fillBoxGrid(DexelGrid& grid, const StockAxisNodes& u, const StockAxisNodes& v,
                 double dMin, double dMax) {
    grid.configure(u.count, v.count, u.origin, v.origin, u.step, v.step);
    grid.fillSolid({dMin, dMax});
}

// 每个方向一张二维粗分箱，加速射线-三角形候选筛选。
struct BinGrid {
    int nu = 1;
    int nv = 1;
    double uMin = 0.0, vMin = 0.0;
    double uSpan = 0.0, vSpan = 0.0;
    std::vector<std::vector<std::uint32_t>> bins;

    int indexU(double u) const {
        if (uSpan <= 0.0) return 0;
        const int i = static_cast<int>(std::floor((u - uMin) / uSpan * nu));
        return std::clamp(i, 0, nu - 1);
    }
    int indexV(double v) const {
        if (vSpan <= 0.0) return 0;
        const int i = static_cast<int>(std::floor((v - vMin) / vSpan * nv));
        return std::clamp(i, 0, nv - 1);
    }
    std::vector<std::uint32_t>& at(int u, int v) {
        return bins[static_cast<std::size_t>(v) * nu + u];
    }
    const std::vector<std::uint32_t>& at(int u, int v) const {
        return bins[static_cast<std::size_t>(v) * nu + u];
    }
};

BinGrid buildBins(const TriMesh& mesh, const AxisProjection& pr, const Aabb& bounds) {
    BinGrid bin;
    bin.nu = bin.nv = kBinsPerAxis;
    bin.uMin = worldComp(bounds.min, pr.uAxis);
    bin.vMin = worldComp(bounds.min, pr.vAxis);
    bin.uSpan = worldComp(bounds.max, pr.uAxis) - bin.uMin;
    bin.vSpan = worldComp(bounds.max, pr.vAxis) - bin.vMin;
    bin.bins.resize(static_cast<std::size_t>(bin.nu) * bin.nv);

    for (std::size_t ti = 0; ti < mesh.triangles.size(); ++ti) {
        const auto& tri = mesh.triangles[ti];
        const Vec3& a = mesh.vertices[tri[0]];
        const Vec3& b = mesh.vertices[tri[1]];
        const Vec3& c = mesh.vertices[tri[2]];
        const double uLo = std::min({worldComp(a, pr.uAxis), worldComp(b, pr.uAxis),
                                     worldComp(c, pr.uAxis)});
        const double uHi = std::max({worldComp(a, pr.uAxis), worldComp(b, pr.uAxis),
                                     worldComp(c, pr.uAxis)});
        const double vLo = std::min({worldComp(a, pr.vAxis), worldComp(b, pr.vAxis),
                                     worldComp(c, pr.vAxis)});
        const double vHi = std::max({worldComp(a, pr.vAxis), worldComp(b, pr.vAxis),
                                     worldComp(c, pr.vAxis)});
        const int u0 = bin.indexU(uLo);
        const int u1 = bin.indexU(uHi);
        const int v0 = bin.indexV(vLo);
        const int v1 = bin.indexV(vHi);
        for (int v = v0; v <= v1; ++v)
            for (int u = u0; u <= u1; ++u)
                bin.at(u, v).push_back(static_cast<std::uint32_t>(ti));
    }
    return bin;
}

void fillVoxelGrid(DexelGrid& grid, DexelAxis axis, const TriMesh& mesh,
                   const Aabb& bounds, double step, const StockAxisNodes& uNodes,
                   const StockAxisNodes& vNodes, std::atomic<std::size_t>& unbalanced) {
    const AxisProjection pr = axisProjection(axis);
    const double depthMin = worldComp(bounds.min, pr.depthAxis);
    const double depthMax = worldComp(bounds.max, pr.depthAxis);
    grid.configure(uNodes.count, vNodes.count, uNodes.origin, vNodes.origin,
                   uNodes.step, vNodes.step);
    // 并行逐射线写入:先统一物化,避免同一 tile 被多个线程并发物化。
    grid.materializeAll();

    const BinGrid bins = buildBins(mesh, pr, bounds);
    const double dedupeEps = std::max(1e-9, step * 1e-6);
    const double pairEps = 1e-12;

    Vec3 dir{0.0, 0.0, 0.0};
    dir[pr.depthAxis] = 1.0;

    auto fillRows = [&](int vBegin, int vEnd) {
        std::vector<double> hits;
        hits.reserve(32);
        for (int j = vBegin; j < vEnd; ++j) {
            const double v = grid.vMin + static_cast<double>(j) * grid.dv;
            for (int i = 0; i < grid.uCount; ++i) {
                const double u = grid.uMin + static_cast<double>(i) * grid.du;
                Vec3 origin{0.0, 0.0, 0.0};
                origin[pr.uAxis] = u;
                origin[pr.vAxis] = v;

                hits.clear();
                const auto& candidates = bins.at(bins.indexU(u), bins.indexV(v));
                for (std::uint32_t ti : candidates) {
                    const auto& tri = mesh.triangles[ti];
                    double t = 0.0;
                    if (rayTriangle(origin, dir, mesh.vertices[tri[0]],
                                    mesh.vertices[tri[1]], mesh.vertices[tri[2]], t)) {
                        if (t >= depthMin - dedupeEps && t <= depthMax + dedupeEps)
                            hits.push_back(t);
                    }
                }
                if (hits.empty()) continue;
                std::sort(hits.begin(), hits.end());
                hits.erase(std::unique(hits.begin(), hits.end(),
                                       [dedupeEps](double a, double b) {
                                           return std::fabs(a - b) <= dedupeEps;
                                       }),
                           hits.end());
                if (hits.size() % 2 != 0) {
                    unbalanced.fetch_add(1, std::memory_order_relaxed);
                    continue;
                }
                DexelIntervals intervals;
                intervals.reserve(hits.size() / 2);
                for (std::size_t k = 0; k + 1 < hits.size(); k += 2) {
                    if (hits[k + 1] - hits[k] > pairEps)
                        intervals.push_back({hits[k], hits[k + 1]});
                }
                grid.mutableRay(i, j) = std::move(intervals);
            }
        }
    };

    const unsigned hc = std::thread::hardware_concurrency();
    const int threads = static_cast<int>(
        std::min<unsigned>(static_cast<unsigned>(kMaxFillThreads),
                           std::max<unsigned>(1u, hc == 0 ? 4u : hc)));
    if (grid.vCount < 2 || threads <= 1) {
        fillRows(0, grid.vCount);
    } else {
        std::vector<std::thread> workers;
        workers.reserve(static_cast<std::size_t>(threads));
        for (int t = 0; t < threads; ++t) {
            const int begin = grid.vCount * t / threads;
            const int end = grid.vCount * (t + 1) / threads;
            if (begin >= end) continue;
            workers.emplace_back([&fillRows, begin, end] { fillRows(begin, end); });
        }
        for (std::thread& w : workers) w.join();
    }
    // 网格毛坯的内部 tile 往往射线全等,收敛回 Solid 降低内存。
    grid.compressUniformTiles();
}

} // namespace

bool isAxisAlignedBox(const TriMesh& mesh, double eps) {
    if (mesh.vertices.empty() || mesh.triangles.empty()) return false;
    const Aabb b = mesh.boundingBox();
    const Vec3 e = b.extent();
    if (e.x <= eps || e.y <= eps || e.z <= eps) return false;

    auto near = [eps](double v, double target) { return std::fabs(v - target) <= eps; };
    for (const auto& tri : mesh.triangles) {
        const Vec3& a = mesh.vertices[tri[0]];
        const Vec3& bb = mesh.vertices[tri[1]];
        const Vec3& c = mesh.vertices[tri[2]];
        const bool onPlane =
            (near(a.x, b.min.x) && near(bb.x, b.min.x) && near(c.x, b.min.x)) ||
            (near(a.x, b.max.x) && near(bb.x, b.max.x) && near(c.x, b.max.x)) ||
            (near(a.y, b.min.y) && near(bb.y, b.min.y) && near(c.y, b.min.y)) ||
            (near(a.y, b.max.y) && near(bb.y, b.max.y) && near(c.y, b.max.y)) ||
            (near(a.z, b.min.z) && near(bb.z, b.min.z) && near(c.z, b.min.z)) ||
            (near(a.z, b.max.z) && near(bb.z, b.max.z) && near(c.z, b.max.z));
        if (!onPlane) return false;
    }
    return true;
}

MeshStockResult makeStockFromMesh(const TriMesh& mesh, double step, bool strictSpacing) {
    MeshStockResult result;
    if (mesh.vertices.empty() || mesh.triangles.empty()) {
        result.error = "STL 网格为空";
        return result;
    }
    if (!(step > 0.0) || !std::isfinite(step)) {
        result.error = "Dexel 步长必须为正数";
        return result;
    }

    const Aabb bounds = mesh.boundingBox();
    result.axisAlignedBox = isAxisAlignedBox(mesh);

    const StockAxisNodes nx = axisNodes(bounds.min.x, bounds.max.x, step, strictSpacing);
    const StockAxisNodes ny = axisNodes(bounds.min.y, bounds.max.y, step, strictSpacing);
    const StockAxisNodes nz = axisNodes(bounds.min.z, bounds.max.z, step, strictSpacing);
    if (result.axisAlignedBox) {
        fillBoxGrid(result.model.xGrid, ny, nz, bounds.min.x, bounds.max.x);
        fillBoxGrid(result.model.yGrid, nx, nz, bounds.min.y, bounds.max.y);
        fillBoxGrid(result.model.zGrid, nx, ny, bounds.min.z, bounds.max.z);
    } else {
        std::atomic<std::size_t> unbalanced{0};
        fillVoxelGrid(result.model.xGrid, DexelAxis::X, mesh, bounds, step, ny, nz,
                      unbalanced);
        fillVoxelGrid(result.model.yGrid, DexelAxis::Y, mesh, bounds, step, nx, nz,
                      unbalanced);
        fillVoxelGrid(result.model.zGrid, DexelAxis::Z, mesh, bounds, step, nx, ny,
                      unbalanced);
        if (unbalanced.load() > 0) {
            result.error = "STL 网格可能不封闭（" + std::to_string(unbalanced.load()) +
                           " 条射线交点数为奇数，已跳过）";
        }
    }

    std::size_t materialAxes = 0;
    for (DexelAxis axis : kAllAxes)
        if (result.model.grid(axis).hasMaterial()) ++materialAxes;
    if (materialAxes == 0) {
        result.error = "STL 未形成封闭实体（三个方向均无材料区间）";
        return result;
    }

    result.model.version = 0;
    result.ok = true;
    return result;
}

std::vector<ChunkCoord> collectStockSurfaceChunks(const TriDexelModel& model,
                                                  const Vec3& chunkOrigin,
                                                  double chunkSize) {
    std::set<ChunkCoord> coords;
    for (DexelAxis axis : kAllAxes) {
        const DexelGrid& grid = model.grid(axis);
        if (grid.uCount < 1 || grid.vCount < 1) continue;
        const AxisProjection pr = axisProjection(axis);
        for (int j = 0; j < grid.vCount; ++j) {
            const double v = grid.vMin + static_cast<double>(j) * grid.dv;
            for (int i = 0; i < grid.uCount; ++i) {
                const DexelIntervals& ray = grid.ray(i, j);
                if (ray.empty()) continue;
                const double u = grid.uMin + static_cast<double>(i) * grid.du;
                for (const DexelInterval& iv : ray) {
                    for (double depth : {iv.begin, iv.end}) {
                        Vec3 p{0.0, 0.0, 0.0};
                        p[pr.uAxis] = u;
                        p[pr.vAxis] = v;
                        p[pr.depthAxis] = depth;
                        coords.insert(worldToChunk(p, chunkOrigin, chunkSize));
                    }
                }
            }
        }
    }
    return std::vector<ChunkCoord>(coords.begin(), coords.end());
}

} // namespace camx::sim
