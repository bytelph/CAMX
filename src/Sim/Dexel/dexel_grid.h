#pragma once

// 单方向 Dexel 网格与 Tri-Dexel 三方向模型(技术方案 §3.2)。
//
// 射线按 tile 分块存储(阶段 2 内存优化):
//   - Empty:该 tile 无材料,不分配逐射线数据;
//   - Solid:该 tile 所有射线都是同一材料区间(整料毛坯的绝大多数区域);
//   - Mixed:被切削过的 tile,逐射线存 DexelIntervals(单射线内联,见 dexel_interval.h)。
// 只读访问 ray(u,v) 不会物化 tile;写入必须用 mutableRay(u,v),首次写入时才把 tile
// 从 Solid/Empty 物化成 Mixed。内存从 O(体积/δ³) 降为 O(已加工表面/δ² + tile 元数据)。

#include "Sim/Common/dexel_axis.h"
#include "Sim/Dexel/dexel_interval.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace camx::sim {

// 单个采样方向的 Dexel 网格:二维规则网格,每条射线沿该方向记录零或多个材料区间。
//   u / v:二维网格索引;du / dv:采样间距;uMin / vMin:首个采样中心坐标。
// 射线按行主序存储:索引 = v * uCount + u。
// 采样位置采用网格中心约定(技术方案 §3.3):
//   Z-Dexel 射线 (i,j) 的 (x,y) = (uMin + i*du, vMin + j*dv),深度沿 +Z。
struct DexelGrid {
    static constexpr int kTileSize = 16;

    enum class TileState : std::uint8_t { Empty, Solid, Mixed };

    struct Tile {
        TileState state = TileState::Empty;
        DexelIntervals solid;               // Solid 状态下的公共区间
        std::vector<DexelIntervals> rays;   // Mixed 状态下的逐射线区间
    };

    int uCount = 0;
    int vCount = 0;
    double uMin = 0.0;
    double vMin = 0.0;
    double du = 0.0;
    double dv = 0.0;
    int tilesU = 0;
    int tilesV = 0;
    std::vector<Tile> tiles;

    std::size_t rayIndex(int u, int v) const {
        return static_cast<std::size_t>(v) * static_cast<std::size_t>(uCount) +
               static_cast<std::size_t>(u);
    }
    bool inRange(int u, int v) const {
        return u >= 0 && u < uCount && v >= 0 && v < vCount;
    }

    // 只读访问:不物化 tile。Solid 返回公共区间;Empty 返回共享空区间。
    const DexelIntervals& ray(int u, int v) const {
        const Tile& t = tiles[tileIndex(u, v)];
        if (t.state == TileState::Solid) return t.solid;
        if (t.state == TileState::Empty) return emptyRay();
        return t.rays[localIndex(u, v)];
    }

    // 写访问:首次写 Solid/Empty tile 时物化为 Mixed(分配 tile 内逐射线数组)。
    DexelIntervals& mutableRay(int u, int v) {
        Tile& t = tiles[tileIndex(u, v)];
        materialize(t);
        return t.rays[localIndex(u, v)];
    }

    // 配置网格尺寸与采样参数,并清空所有 tile。
    void configure(int uCount_, int vCount_, double uMin_, double vMin_, double du_,
                   double dv_) {
        uCount = uCount_;
        vCount = vCount_;
        uMin = uMin_;
        vMin = vMin_;
        du = du_;
        dv = dv_;
        tilesU = uCount > 0 ? (uCount + kTileSize - 1) / kTileSize : 0;
        tilesV = vCount > 0 ? (vCount + kTileSize - 1) / kTileSize : 0;
        tiles.assign(static_cast<std::size_t>(tilesU) * static_cast<std::size_t>(tilesV),
                     Tile{});
    }

    // 全部射线填成同一材料区间(整料毛坯);空/非法区间则清空。
    void fillSolid(const DexelInterval& interval) {
        const bool useSolid = isValidInterval(interval);
        for (Tile& t : tiles) {
            std::vector<DexelIntervals>().swap(t.rays);
            t.solid = useSolid ? DexelIntervals{interval} : DexelIntervals{};
            t.state = useSolid ? TileState::Solid : TileState::Empty;
        }
    }

    void fillEmpty() {
        for (Tile& t : tiles) {
            std::vector<DexelIntervals>().swap(t.rays);
            t.solid = DexelIntervals{};
            t.state = TileState::Empty;
        }
    }

    // 把内部全等区间的 Mixed tile 收敛回 Solid(初始化/快照拷贝后调用)。
    void compressUniformTiles() {
        for (Tile& t : tiles) {
            if (t.state != TileState::Mixed || t.rays.empty()) continue;
            const DexelIntervals& first = t.rays.front();
            bool same = true;
            for (const DexelIntervals& r : t.rays) {
                if (!intervalsEqualExact(first, r)) {
                    same = false;
                    break;
                }
            }
            if (!same) continue;
            const DexelIntervals value = first; // 先拷贝,swap 后 first 会悬空
            std::vector<DexelIntervals>().swap(t.rays);
            if (value.empty()) {
                t.solid = DexelIntervals{};
                t.state = TileState::Empty;
            } else {
                t.solid = value;
                t.state = TileState::Solid;
            }
        }
    }

    // 把所有 tile 物化为 Mixed(并行逐射线写入前调用,避免并发物化同一 tile)。
    void materializeAll() {
        for (Tile& t : tiles) materialize(t);
    }

    // 拷贝一个子矩形为独立网格(Chunk 快照用)。整块覆盖 Solid/Empty 源 tile 时只复制
    // tile 状态,不物化逐射线数据;跨 tile/部分覆盖的 tile 才逐射线拷贝。
    DexelGrid copySubGrid(int u0, int v0, int uEnd, int vEnd) const {
        DexelGrid out;
        const int w = std::max(0, uEnd - u0);
        const int h = std::max(0, vEnd - v0);
        out.configure(w, h, uMin + static_cast<double>(u0) * du,
                      vMin + static_cast<double>(v0) * dv, du, dv);
        for (int tv = 0; tv < out.tilesV; ++tv) {
            for (int tu = 0; tu < out.tilesU; ++tu) {
                const int du0 = u0 + tu * kTileSize;
                const int dv0 = v0 + tv * kTileSize;
                const int du1 = std::min(du0 + kTileSize, uEnd);
                const int dv1 = std::min(dv0 + kTileSize, vEnd);
                if (du0 >= du1 || dv0 >= dv1) continue;

                const int sTu0 = du0 / kTileSize;
                const int sTu1 = (du1 - 1) / kTileSize;
                const int sTv0 = dv0 / kTileSize;
                const int sTv1 = (dv1 - 1) / kTileSize;
                Tile& dt = out.tiles[static_cast<std::size_t>(tv) *
                                         static_cast<std::size_t>(out.tilesU) +
                                     static_cast<std::size_t>(tu)];
                if (sTu0 == sTu1 && sTv0 == sTv1) {
                    const Tile& st = tiles[static_cast<std::size_t>(sTv0) *
                                               static_cast<std::size_t>(tilesU) +
                                           static_cast<std::size_t>(sTu0)];
                    if (st.state != TileState::Mixed) {
                        dt.state = st.state;
                        dt.solid = st.solid;
                        continue;
                    }
                }
                for (int lv = 0; lv < dv1 - dv0; ++lv) {
                    for (int lu = 0; lu < du1 - du0; ++lu) {
                        out.mutableRay(tu * kTileSize + lu, tv * kTileSize + lv) =
                            ray(du0 + lu, dv0 + lv);
                    }
                }
            }
        }
        out.compressUniformTiles();
        return out;
    }

    bool empty() const { return uCount <= 0 || vCount <= 0 || tiles.empty(); }

    std::size_t rayCount() const {
        return static_cast<std::size_t>(uCount) * static_cast<std::size_t>(vCount);
    }

    // 只读遍历所有不同的射线数据(每个 Solid tile 只回调一次公共区间)。
    template <class Fn>
    void forEachRay(Fn&& fn) const {
        for (const Tile& t : tiles) {
            if (t.state == TileState::Solid) {
                fn(t.solid);
            } else if (t.state == TileState::Mixed) {
                for (const DexelIntervals& r : t.rays) fn(r);
            }
        }
    }

    bool hasMaterial() const {
        for (const Tile& t : tiles) {
            if (t.state == TileState::Solid && !t.solid.empty()) return true;
            if (t.state == TileState::Mixed) {
                for (const DexelIntervals& r : t.rays)
                    if (!r.empty()) return true;
            }
        }
        return false;
    }

    // 当前存储占用字节数(诊断/基准用)。
    std::size_t memoryBytes() const {
        std::size_t bytes = sizeof(DexelGrid) + tiles.size() * sizeof(Tile);
        for (const Tile& t : tiles) {
            bytes += t.solid.heapBytes();
            bytes += t.rays.size() * sizeof(DexelIntervals);
            for (const DexelIntervals& r : t.rays) bytes += r.heapBytes();
        }
        return bytes;
    }

    // 是否为同一采样配置(uCount/vCount 必须一致;spacing 以容差比较)。
    // 用于布尔运算前校验扫掠网格与工件网格对齐。
    bool sameSampling(const DexelGrid& o, double eps) const {
        return uCount == o.uCount && vCount == o.vCount && du == o.du &&
               dv == o.dv && std::fabs(uMin - o.uMin) <= eps &&
               std::fabs(vMin - o.vMin) <= eps;
    }

private:
    static const DexelIntervals& emptyRay() {
        static const DexelIntervals kEmpty{};
        return kEmpty;
    }

    static bool intervalsEqualExact(const DexelIntervals& a, const DexelIntervals& b) {
        if (a.size() != b.size()) return false;
        for (std::size_t i = 0; i < a.size(); ++i)
            if (a[i].begin != b[i].begin || a[i].end != b[i].end) return false;
        return true;
    }

    std::size_t tileIndex(int u, int v) const {
        const int tu = u / kTileSize;
        const int tv = v / kTileSize;
        return static_cast<std::size_t>(tv) * static_cast<std::size_t>(tilesU) +
               static_cast<std::size_t>(tu);
    }
    static std::size_t localIndex(int u, int v) {
        return static_cast<std::size_t>(v % kTileSize) * kTileSize +
               static_cast<std::size_t>(u % kTileSize);
    }

    static void materialize(Tile& t) {
        if (t.state == TileState::Mixed) return;
        const bool solid = t.state == TileState::Solid;
        const DexelIntervals fill = solid ? t.solid : DexelIntervals{};
        t.rays.assign(static_cast<std::size_t>(kTileSize) * kTileSize,
                      DexelIntervals{});
        if (solid) {
            for (DexelIntervals& r : t.rays) r = fill;
        }
        t.solid = DexelIntervals{};
        t.state = TileState::Mixed;
    }
};

// Tri-Dexel 模型:三个正交方向 Dexel 网格组成的工件材料真值(技术方案 §2.1)。
// version:每次成功提交布尔事务后递增,用于版本一致性 / 过期结果判定(§13.1)。
struct TriDexelModel {
    DexelGrid xGrid; // YZ 网格,深度 X
    DexelGrid yGrid; // XZ 网格,深度 Y
    DexelGrid zGrid; // XY 网格,深度 Z
    std::uint64_t version = 0;

    DexelGrid& grid(DexelAxis a) {
        switch (a) {
            case DexelAxis::X: return xGrid;
            case DexelAxis::Y: return yGrid;
            case DexelAxis::Z: return zGrid;
        }
        return zGrid; // 不可达
    }
    const DexelGrid& grid(DexelAxis a) const {
        switch (a) {
            case DexelAxis::X: return xGrid;
            case DexelAxis::Y: return yGrid;
            case DexelAxis::Z: return zGrid;
        }
        return zGrid; // 不可达
    }

    // 三向存储总字节数(诊断/基准用)。
    std::size_t memoryBytes() const {
        return sizeof(TriDexelModel) + xGrid.memoryBytes() + yGrid.memoryBytes() +
               zGrid.memoryBytes();
    }
};

} // namespace camx::sim
