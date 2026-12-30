#include "Sim/Surface/dexel_surface_reconstructor.h"

#include "Sim/Common/dexel_axis.h"
#include "Sim/Surface/prism_overlap_resolver.h"
#include "Sim/Surface/unified_boundary_surface.h"
#include "Sim/Sweep/dexel_projection.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

namespace camx::sim {
namespace {

Vec3 axisDir(DexelAxis a) {
    switch (a) {
        case DexelAxis::X: return {1.0, 0.0, 0.0};
        case DexelAxis::Y: return {0.0, 1.0, 0.0};
        case DexelAxis::Z: return {0.0, 0.0, 1.0};
    }
    return {0.0, 0.0, 1.0};
}

Vec3 unproject(double u, double v, double depth, const AxisProjection& pr) {
    Vec3 p{0.0, 0.0, 0.0};
    p[pr.uAxis] = u;
    p[pr.vAxis] = v;
    p[pr.depthAxis] = depth;
    return p;
}

// 一个待焊接的 cap 面片(三个世界坐标顶点;法向在焊接后按绕向重算)。
using RawTri = PrismTriangle;

// 单个单元格四角区间按「顶(end)」或「底(begin)」端点深度聚类,生成 cap 面片。
//
// 单元格角序(与 p[0..3] 对齐):
//   0=(i,j)  1=(i+1,j)  2=(i,j+1)  3=(i+1,j+1)
// 对 useEnd 取区间 end、否则取 begin,得端点深度;按深度升序扫描、gap > matchEps 断簇。
// 仅当某簇四角均出现端点、且四角深度与同一平面相容(边差 / 双线性扭曲 ≤ matchEps)
// 时生成一个四棱柱 cap(缺角 / 台阶 / 多区间歧义由其余两向互补)。
//
// 外法向定向:desired = dir * sign(sign=+1 顶 / -1 底),即「离开材料」方向;按几何法向
// 与 desired 的点积符号翻转绕向,保证所有 cap 面片外法向一致,不依赖各向 u/v 的左右手
// 约定(Y 向 u=X,v=Z 有 u×v = -depth,故必须显式翻转)。
void emitCellCap(const DexelIntervals* corner[4], double u0, double v0, double du, double dv,
                 const AxisProjection& pr, const Vec3& dir, double sign, bool useEnd,
                 double matchEps, std::vector<RawTri>& out, std::size_t& ambiguous) {
    struct EP {
        double depth;
        int c;
    };
    std::vector<EP> eps;
    for (int c = 0; c < 4; ++c) {
        for (const DexelInterval& iv : *corner[c]) {
            eps.push_back({useEnd ? iv.end : iv.begin, c});
        }
    }
    if (eps.size() < 4) return;
    std::sort(eps.begin(), eps.end(), [](const EP& x, const EP& y) { return x.depth < y.depth; });

    const Vec3 desired = dir * sign;
    std::size_t s = 0;
    while (s < eps.size()) {
        std::size_t e = s;
        while (e + 1 < eps.size() && eps[e + 1].depth - eps[e].depth <= matchEps) ++e;

        // 收集该簇各角代表深度;同一角出现多个端点(极薄特征 / 歧义)记 ambiguous 并取首个。
        double depth[4] = {0.0, 0.0, 0.0, 0.0};
        bool has[4] = {false, false, false, false};
        for (std::size_t k = s; k <= e; ++k) {
            if (!has[eps[k].c]) {
                depth[eps[k].c] = eps[k].depth;
                has[eps[k].c] = true;
            } else {
                ++ambiguous;
            }
        }

        // 四角端点必须与同一个平面/连续曲面相容才生成 cap:
        //   - 四条 cell 边的深度差 ≤ matchEps(单元内相邻射线的真实坡度);
        //   - 双线性扭曲 d0+d3−d1−d2 ≈ 0(平面四角的相容条件)。
        // 真实台阶(如 1.0 mm 网格上的 2 mm 槽壁)会违反边差或扭曲条件,不出斜 quad;
        // 而 45° 对角平面(span 可达 2×cell,但每条边差只有 1×cell)仍能正常成面。
        bool planar = false;
        if (has[0] && has[1] && has[2] && has[3]) {
            planar = true;
            const double edgeDiff[4] = {depth[0] - depth[1], depth[2] - depth[3],
                                        depth[0] - depth[2], depth[1] - depth[3]};
            for (double d : edgeDiff) {
                if (std::fabs(d) > matchEps) planar = false;
            }
            if (std::fabs((depth[0] + depth[3]) - (depth[1] + depth[2])) > matchEps)
                planar = false;
        }

        if (planar) {
            const Vec3 p[4] = {
                unproject(u0, v0, depth[0], pr),
                unproject(u0 + du, v0, depth[1], pr),
                unproject(u0, v0 + dv, depth[2], pr),
                unproject(u0 + du, v0 + dv, depth[3], pr),
            };
            auto emit = [&](Vec3 a, Vec3 b, Vec3 c) {
                const double crossLen = (b - a).cross(c - a).length();
                if (crossLen <= 1e-24) return; // 退化(共线)
                if ((b - a).cross(c - a).dot(desired) < 0.0) std::swap(b, c);
                out.push_back({a, b, c});
            };
            emit(p[0], p[1], p[3]);
            emit(p[0], p[3], p[2]);
        }
        s = e + 1;
    }
}

struct AxisPatch {
    std::vector<RawTri> tris;
    std::size_t ambiguous = 0;
};

// 单方向:生成全部 cap 面片,并按法线可靠性筛选(|dot(n, dir)| >= cosThreshold)。
// 面片法向与采样方向近似垂直(坡度大 / 竖直边缘)时丢弃,由其余两向互补(§9.5)。
// clipBounds 非空时只保留质心在盒内的面片,避免 Chunk 重建生成/解析整块毛坯的面。
AxisPatch buildAxisPatch(const DexelGrid& grid, DexelAxis axis, double cosThreshold,
                         double matchEps, const Aabb* clipBounds) {
    AxisPatch patch;
    const AxisProjection pr = axisProjection(axis);
    const Vec3 dir = axisDir(axis);
    for (int j = 0; j + 1 < grid.vCount; ++j) {
        for (int i = 0; i + 1 < grid.uCount; ++i) {
            const DexelIntervals* corner[4] = {&grid.ray(i, j), &grid.ray(i + 1, j),
                                               &grid.ray(i, j + 1),
                                               &grid.ray(i + 1, j + 1)};
            const double u0 = grid.uMin + static_cast<double>(i) * grid.du;
            const double v0 = grid.vMin + static_cast<double>(j) * grid.dv;
            emitCellCap(corner, u0, v0, grid.du, grid.dv, pr, dir, +1.0, /*useEnd*/ true,
                        matchEps, patch.tris, patch.ambiguous);
            emitCellCap(corner, u0, v0, grid.du, grid.dv, pr, dir, -1.0, /*useEnd*/ false,
                        matchEps, patch.tris, patch.ambiguous);
        }
    }

    std::vector<RawTri> kept;
    kept.reserve(patch.tris.size());
    for (const RawTri& t : patch.tris) {
        const Vec3 n = (t.b - t.a).cross(t.c - t.a);
        const double len = n.length();
        if (len <= 1e-24) continue;
        if (std::fabs(n.dot(dir) / len) < cosThreshold) continue;
        if (clipBounds != nullptr) {
            const Vec3 centroid = (t.a + t.b + t.c) / 3.0;
            if (!clipBounds->contains(centroid)) continue;
        }
        kept.push_back(t);
    }
    patch.tris.swap(kept);
    return patch;
}

// 三向补片焊接 + 去重 + 法线计算 + 包围盒(§9.6)。
// 焊接:按 weldEps 量化顶点坐标做空间哈希,合并跨方向重合顶点(如立方体棱角被三向同时
// 采样到,从而封闭为流形);去重:按排序索引判重,移除三向补片在方向交界处的完全重复面;
// 法线:按焊接后绕向重算(绕向在 emitCellCap 已定向为外法向)。
SurfaceMesh weldAndDedupe(const std::vector<RawTri>& tris, double weldEps, double degArea) {
    SurfaceMesh mesh;
    using Key = std::tuple<long long, long long, long long>;
    std::map<Key, std::uint32_t> lut;

    auto addVertex = [&](const Vec3& p) -> std::uint32_t {
        const Key k = {static_cast<long long>(std::llround(p.x / weldEps)),
                       static_cast<long long>(std::llround(p.y / weldEps)),
                       static_cast<long long>(std::llround(p.z / weldEps))};
        const auto it = lut.find(k);
        if (it != lut.end()) return it->second;
        const std::uint32_t idx = static_cast<std::uint32_t>(mesh.positions.size());
        mesh.positions.push_back(p);
        lut.emplace(k, idx);
        return idx;
    };

    std::set<std::array<std::uint32_t, 3>> seen;
    for (const RawTri& t : tris) {
        const std::uint32_t a = addVertex(t.a);
        const std::uint32_t b = addVertex(t.b);
        const std::uint32_t c = addVertex(t.c);
        if (a == b || b == c || a == c) continue; // 焊接后退化

        const double crossLen =
            (mesh.positions[b] - mesh.positions[a]).cross(mesh.positions[c] - mesh.positions[a]).length();
        if (crossLen <= degArea * 2.0) continue; // 面积 ≤ degArea 退化

        std::array<std::uint32_t, 3> canon = {a, b, c};
        std::sort(canon.begin(), canon.end());
        if (!seen.insert(canon).second) continue; // 完全重复面

        mesh.triangles.push_back({a, b, c});
        mesh.faceNormals.push_back(
            (mesh.positions[b] - mesh.positions[a]).cross(mesh.positions[c] - mesh.positions[a]).normalized());
    }
    mesh.updateBounds();
    return mesh;
}

} // namespace

DexelSurfaceReconstructor::DexelSurfaceReconstructor(const GeometryTolerance& tol,
                                                     const SurfaceReconstructionConfig& cfg)
    : tol_(tol), cfg_(cfg) {}

ReconstructionResult DexelSurfaceReconstructor::reconstructAxis(const DexelGrid& grid,
                                                               DexelAxis axis) const {
    ReconstructionResult r;
    if (grid.empty() || grid.uCount < 2 || grid.vCount < 2) {
        r.warnings.push_back(std::string("网格过小,跳过重建:axis=") + axisName(axis));
        return r;
    }
    const double matchEps =
        std::max(cfg_.intervalMatchEpsilon, cfg_.matchSlopeTolerance * std::max(grid.du, grid.dv));
    const AxisPatch patch =
        buildAxisPatch(grid, axis, tol_.faceReliabilityCosThreshold, matchEps, nullptr);
    r.mesh = weldAndDedupe(patch.tris, tol_.vertexWeldEpsilon, tol_.degenerateTriangleArea);
    if (patch.ambiguous > 0) {
        r.warnings.push_back(std::string(axisName(axis)) + " 向 " +
                             std::to_string(patch.ambiguous) + " 处簇内同一射线含多个区间端点(复杂拓扑,取首端点)");
    }
    return r;
}

ReconstructionResult DexelSurfaceReconstructor::reconstruct(const TriDexelModel& model) const {
    return reconstruct(model, nullptr);
}

ReconstructionResult DexelSurfaceReconstructor::reconstruct(const TriDexelModel& model,
                                                            const Aabb* clipBounds,
                                                            const Aabb* stockBounds,
                                                            BoundaryCellCache* cache) const {
    if (cfg_.extraction != SurfaceExtractionMode::PillarCaps) {
        ReconstructionResult unified;
        UnifiedBoundaryReconstructor builder(tol_);
        const bool recoverFeatures = cfg_.extraction == SurfaceExtractionMode::UnifiedBoundaryLoop;
        if (builder.build(model, clipBounds, unified, nullptr, stockBounds, recoverFeatures,
                          cfg_.extraction == SurfaceExtractionMode::MachineBoundaryLoop, cache,
                          cfg_.stockReference.get()))
            return unified;

        // 统一 lattice 无法从三向网格派生:保留原因并回退到四棱柱 cap 基线。
        ReconstructionResult fallback = reconstructPillarCaps(model, clipBounds);
        fallback.warnings.insert(fallback.warnings.begin(), unified.warnings.begin(),
                                 unified.warnings.end());
        return fallback;
    }
    return reconstructPillarCaps(model, clipBounds);
}

ReconstructionResult DexelSurfaceReconstructor::reconstructPillarCaps(
    const TriDexelModel& model, const Aabb* clipBounds) const {
    std::vector<RawTri> all;
    std::size_t totalAmbiguous = 0;
    int contributingAxes = 0;
    for (DexelAxis axis : kAllAxes) {
        const DexelGrid& grid = model.grid(axis);
        if (grid.uCount < 2 || grid.vCount < 2) continue;
        const double matchEps = std::max(cfg_.intervalMatchEpsilon,
                                         cfg_.matchSlopeTolerance * std::max(grid.du, grid.dv));
        const AxisPatch patch =
            buildAxisPatch(grid, axis, tol_.faceReliabilityCosThreshold, matchEps,
                           clipBounds);
        if (!patch.tris.empty()) ++contributingAxes;
        all.insert(all.end(), patch.tris.begin(), patch.tris.end());
        totalAmbiguous += patch.ambiguous;
    }

    ReconstructionResult r;
    // 单方向补片的 cap 面片位于各自网格单元内,互不重叠;只有跨方向合并后才可能
    // 出现共面部分重叠。单轴时直接焊接,避免对每个 Chunk 做 O(n²) 重叠解析。
    std::vector<RawTri> faces = std::move(all);
    if (contributingAxes > 1) {
        const OverlapResolveResult resolved =
            resolvePrismOverlaps(faces, tol_.vertexWeldEpsilon, tol_.degenerateTriangleArea);
        faces = resolved.faces;
        r.warnings.insert(r.warnings.end(), resolved.warnings.begin(),
                          resolved.warnings.end());
    }
    r.mesh = weldAndDedupe(faces, tol_.vertexWeldEpsilon, tol_.degenerateTriangleArea);
    if (totalAmbiguous > 0) {
        r.warnings.push_back("共 " + std::to_string(totalAmbiguous) +
                             " 处簇内同一射线含多个区间端点(复杂拓扑,取首端点)");
    }
    return r;
}

} // namespace camx::sim
