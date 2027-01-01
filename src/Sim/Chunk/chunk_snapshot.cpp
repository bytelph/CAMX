#include "Sim/Chunk/chunk_snapshot.h"

#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Common/dexel_axis.h"
#include "Sim/Sweep/dexel_projection.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace camx::sim {

namespace {

// chunk 世界 AABB:[origin + coord*size, origin + (coord+1)*size)。
Aabb chunkWorldAabb(ChunkCoord c, const Vec3& origin, double chunkSize) {
    Aabb b;
    b.min = {origin.x + static_cast<double>(c.x) * chunkSize,
             origin.y + static_cast<double>(c.y) * chunkSize,
             origin.z + static_cast<double>(c.z) * chunkSize};
    b.max = {b.min.x + chunkSize, b.min.y + chunkSize, b.min.z + chunkSize};
    return b;
}

} // namespace

ChunkSnapshot createChunkSnapshot(const TriDexelModel& model, ChunkCoord coord,
                                  const Vec3& origin, double chunkSize, int haloCells,
                                  const Aabb* sourceBounds) {
    ChunkSnapshot snap;
    snap.coord = coord;
    snap.chunkWorldBounds = chunkWorldAabb(coord, origin, chunkSize);
    snap.sourceVersion = model.version;
    snap.sourceModelBounds = sourceBounds ? *sourceBounds : triDexelModelAabb(model);

    const Aabb cb = snap.chunkWorldBounds;
    Aabb region;
    bool regionInit = false;

    for (int a = 0; a < 3; ++a) {
        const DexelAxis axis = static_cast<DexelAxis>(a);
        const DexelGrid& g = model.grid(axis);
        const AxisProjection pr = axisProjection(axis);

        if (g.uCount < 1 || g.vCount < 1 || g.du <= 0.0 || g.dv <= 0.0) {
            snap.ranges[a] = {0, 0, 0, 0};
            continue;
        }

        // chunk 世界 AABB → 该方向射线索引范围(采样中心约定)。
        const double uLo = worldComp(cb.min, pr.uAxis);
        const double uHi = worldComp(cb.max, pr.uAxis);
        const double vLo = worldComp(cb.min, pr.vAxis);
        const double vHi = worldComp(cb.max, pr.vAxis);

        int uBegin = static_cast<int>(std::floor((uLo - g.uMin) / g.du));
        // +1:覆盖最右侧与 chunk 边界重叠的单元格——该单元格的重建需要其右角射线
        // (采样中心恰在 chunk 上界时尤其必要,否则丢失边界单元格,导致边界裂缝)。
        int uEnd = static_cast<int>(std::ceil((uHi - g.uMin) / g.du)) + 1;
        int vBegin = static_cast<int>(std::floor((vLo - g.vMin) / g.dv));
        int vEnd = static_cast<int>(std::ceil((vHi - g.vMin) / g.dv)) + 1;

        // 外扩 Halo 并裁剪到 [0, count)。
        uBegin -= haloCells;
        uEnd += haloCells;
        vBegin -= haloCells;
        vEnd += haloCells;
        uBegin = std::max(0, uBegin);
        uEnd = std::min(g.uCount, uEnd);
        vBegin = std::max(0, vBegin);
        vEnd = std::min(g.vCount, vEnd);

        if (uEnd <= uBegin || vEnd <= vBegin) {
            snap.ranges[a] = {0, 0, 0, 0};
            continue;
        }

        // 子网格保留全局 uMin/vMin,保证世界坐标与全局索引一致(§10.6)。
        // tile 感知拷贝:整块覆盖的 Solid/Empty 源 tile 只复制状态,不物化逐射线数据,
        // 异步构建队列里的快照保持紧凑。
        snap.model.grid(axis) = g.copySubGrid(uBegin, vBegin, uEnd, vEnd);
        snap.ranges[a] = {uBegin, vBegin, uEnd - uBegin, vEnd - vBegin};

        // 采样区域世界 AABB(诊断)。
        double dMin, dMax;
        axisDepthExtent(snap.model.grid(axis), dMin, dMax);
        if (dMin > dMax) continue;
        const double suLo = g.uMin + static_cast<double>(uBegin) * g.du;
        const double suHi = g.uMin + static_cast<double>(uEnd - 1) * g.du;
        const double svLo = g.vMin + static_cast<double>(vBegin) * g.dv;
        const double svHi = g.vMin + static_cast<double>(vEnd - 1) * g.dv;
        Vec3 lo{0.0, 0.0, 0.0};
        Vec3 hi{0.0, 0.0, 0.0};
        lo[pr.uAxis] = suLo;
        hi[pr.uAxis] = suHi;
        lo[pr.vAxis] = svLo;
        hi[pr.vAxis] = svHi;
        lo[pr.depthAxis] = dMin;
        hi[pr.depthAxis] = dMax;
        const Aabb rb{lo, hi};
        if (!regionInit) {
            region = rb;
            regionInit = true;
        } else {
            region.min.x = std::min(region.min.x, rb.min.x);
            region.min.y = std::min(region.min.y, rb.min.y);
            region.min.z = std::min(region.min.z, rb.min.z);
            region.max.x = std::max(region.max.x, rb.max.x);
            region.max.y = std::max(region.max.y, rb.max.y);
            region.max.z = std::max(region.max.z, rb.max.z);
        }
    }

    snap.regionWorldBounds = regionInit ? region : cb;
    return snap;
}

ChunkSnapshot createZMapChunkSnapshot(const ZMapModel& model, ChunkCoord coord,
                                      const Vec3& origin, double chunkSize,
                                      int haloCells) {
    ChunkSnapshot snap;
    snap.kind = ChunkSnapshotKind::ZMap;
    snap.coord = coord;
    snap.sourceVersion = model.version;
    const Aabb modelBounds = model.bounds();
    snap.sourceModelBounds = modelBounds;
    if (!model.valid()) return snap;

    const double x0 = origin.x + static_cast<double>(coord.x) * chunkSize;
    const double y0 = origin.y + static_cast<double>(coord.y) * chunkSize;
    snap.chunkWorldBounds = Aabb{{x0, y0, model.zBase},
                                 {x0 + chunkSize, y0 + chunkSize, model.stockTop}};

    // 覆盖 chunk XY 范围 + 边界单元 + halo 的节点范围。
    const double mx0 = model.xMin;
    const double my0 = model.yMin;
    const double mx1 = model.xMin + static_cast<double>(model.nx - 1) * model.dx;
    const double my1 = model.yMin + static_cast<double>(model.ny - 1) * model.dy;
    const int u0 = static_cast<int>(std::floor((x0 - mx0) / model.dx)) - 1 - haloCells;
    const int u1 = static_cast<int>(std::ceil((x0 + chunkSize - mx0) / model.dx)) + 1 +
                   haloCells;
    const int v0 = static_cast<int>(std::floor((y0 - my0) / model.dy)) - 1 - haloCells;
    const int v1 = static_cast<int>(std::ceil((y0 + chunkSize - my0) / model.dy)) + 1 +
                   haloCells;
    const int cu0 = std::clamp(u0, 0, model.nx);
    const int cu1 = std::clamp(u1 + 1, 0, model.nx);
    const int cv0 = std::clamp(v0, 0, model.ny);
    const int cv1 = std::clamp(v1 + 1, 0, model.ny);
    if (cu1 > cu0 && cv1 > cv0) {
        snap.zmap = model.copySubGrid(cu0, cv0, cu1, cv1);
        snap.ranges[0] = {cu0, cv0, cu1 - cu0, cv1 - cv0};
    }
    (void)mx1;
    (void)my1;
    snap.regionWorldBounds = snap.chunkWorldBounds;
    return snap;
}

} // namespace camx::sim
