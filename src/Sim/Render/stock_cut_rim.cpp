#include "Sim/Render/stock_cut_rim.h"

#include "Sim/Stock/mesh_stock.h"
#include "Sim/Stock/stock_surface_index.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

namespace camx::sim {

namespace {

Vec3 sub(const Vec3& u, const Vec3& v) { return {u.x - v.x, u.y - v.y, u.z - v.z}; }
Vec3 cross(const Vec3& u, const Vec3& v) {
    return {u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x};
}
double dot(const Vec3& u, const Vec3& v) { return u.x * v.x + u.y * v.y + u.z * v.z; }

bool nearBounds(const Vec3& p, const Aabb& b, double eps) {
    return std::fabs(p.x - b.min.x) <= eps || std::fabs(p.x - b.max.x) <= eps ||
           std::fabs(p.y - b.min.y) <= eps || std::fabs(p.y - b.max.y) <= eps ||
           std::fabs(p.z - b.min.z) <= eps || std::fabs(p.z - b.max.z) <= eps;
}

} // namespace

struct StockCutRimSmoother::Impl {
    StockSurfaceIndex index;
    bool enabled = false;

    explicit Impl(const TriMesh& stockMesh) {
        if (stockMesh.vertices.empty() || stockMesh.triangles.empty()) return;
        if (isAxisAlignedBox(stockMesh)) return; // 平面交线由 lattice 对齐保证，无需修顺
        index.build(stockMesh, StockSurfaceIndex::defaultTolerance(stockMesh));
        enabled = !index.empty();
    }
};

StockCutRimSmoother::StockCutRimSmoother(const TriMesh& stockMesh)
    : impl_(std::make_shared<Impl>(stockMesh)) {}

StockCutRimSmoother::~StockCutRimSmoother() = default;

std::size_t StockCutRimSmoother::smooth(TriMesh& mesh, const Aabb* frozenBounds) const {
    if (!impl_ || !impl_->enabled) return 0;
    const StockSurfaceIndex& index = impl_->index;
    if (mesh.vertices.empty() || mesh.triangles.size() < 4) return 0;

    // 1) 按位置焊接显示页内的重复顶点(Chunk 合并后相邻块边界顶点未共享索引)。
    const double weld = 1e-4;
    struct WKey {
        long long x, y, z;
        bool operator==(const WKey& o) const {
            return x == o.x && y == o.y && z == o.z;
        }
    };
    struct WKeyHash {
        std::size_t operator()(const WKey& k) const {
            std::uint64_t h = static_cast<std::uint64_t>(k.x) * 0x9e3779b97f4a7c15ull;
            h ^= static_cast<std::uint64_t>(k.y) * 0xbf58476d1ce4e5b9ull;
            h ^= static_cast<std::uint64_t>(k.z) * 0x94d049bb133111ebull;
            return static_cast<std::size_t>(h ^ (h >> 29));
        }
    };
    auto weldKey = [weld](const Vec3& p) {
        return WKey{static_cast<long long>(std::llround(p.x / weld)),
                    static_cast<long long>(std::llround(p.y / weld)),
                    static_cast<long long>(std::llround(p.z / weld))};
    };
    std::unordered_map<WKey, int, WKeyHash> weldMap;
    std::vector<Vec3> wpos;
    std::vector<int> meshToWeld(mesh.vertices.size(), -1);
    weldMap.reserve(mesh.vertices.size());
    wpos.reserve(mesh.vertices.size());
    for (std::size_t i = 0; i < mesh.vertices.size(); ++i) {
        const WKey k = weldKey(mesh.vertices[i]);
        auto it = weldMap.find(k);
        if (it == weldMap.end()) {
            const int id = static_cast<int>(wpos.size());
            wpos.push_back(mesh.vertices[i]);
            weldMap.emplace(k, id);
            meshToWeld[i] = id;
        } else {
            meshToWeld[i] = it->second;
        }
    }

    // 2) 按原始毛坯曲面分类三角形(与视口着色的 StockSurfaceIndex 判据一致)。
    struct TriInfo {
        std::uint32_t v0, v1, v2;
        bool cut;
        Vec3 normal;
    };
    std::vector<TriInfo> tris;
    tris.reserve(mesh.triangles.size());
    std::size_t cutCount = 0;
    for (const auto& t : mesh.triangles) {
        if (t[0] >= mesh.vertices.size() || t[1] >= mesh.vertices.size() ||
            t[2] >= mesh.vertices.size())
            continue;
        const Vec3& a = mesh.vertices[t[0]];
        const Vec3& b = mesh.vertices[t[1]];
        const Vec3& c = mesh.vertices[t[2]];
        const Vec3 n = cross(sub(b, a), sub(c, a));
        const double len = std::sqrt(dot(n, n));
        if (!(len > 1e-18)) continue;
        const Vec3 fn{n.x / len, n.y / len, n.z / len};
        const bool onStock = index.onSurface(a, fn) && index.onSurface(b, fn) &&
                             index.onSurface(c, fn);
        const bool cut = !onStock;
        if (cut) ++cutCount;
        tris.push_back({static_cast<std::uint32_t>(meshToWeld[t[0]]),
                        static_cast<std::uint32_t>(meshToWeld[t[1]]),
                        static_cast<std::uint32_t>(meshToWeld[t[2]]), cut, fn});
    }
    if (tris.size() < 4 || cutCount == 0 || cutCount == tris.size()) return 0;

    // 3) 收集毛坯面/切削面交界边，并建立沿交线的顶点邻接。
    struct EdgeRef {
        int t0 = -1;
        int t1 = -1;
        int count = 0;
    };
    std::unordered_map<std::uint64_t, EdgeRef> edgeTris;
    edgeTris.reserve(tris.size() * 2);
    auto edgeKey = [](int a, int b) -> std::uint64_t {
        if (a > b) std::swap(a, b);
        return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(a)) << 32) |
               static_cast<std::uint32_t>(b);
    };
    for (int ti = 0; ti < static_cast<int>(tris.size()); ++ti) {
        const TriInfo& tr = tris[static_cast<std::size_t>(ti)];
        const int v[3] = {static_cast<int>(tr.v0), static_cast<int>(tr.v1),
                          static_cast<int>(tr.v2)};
        for (int k = 0; k < 3; ++k) {
            const int a = v[k];
            const int b = v[(k + 1) % 3];
            if (a == b) continue;
            EdgeRef& er = edgeTris[edgeKey(a, b)];
            if (er.count == 0) er.t0 = ti;
            else if (er.count == 1) er.t1 = ti;
            else er.t1 = -1;
            ++er.count;
        }
    }

    std::vector<std::vector<int>> rimAdj(wpos.size());
    std::vector<char> rimActive(wpos.size(), 0);
    std::vector<double> rimEdgeLen;
    rimEdgeLen.reserve(edgeTris.size() / 4);
    for (const auto& kv : edgeTris) {
        const EdgeRef& er = kv.second;
        if (er.count != 2 || er.t1 < 0) continue;
        const TriInfo& t0 = tris[static_cast<std::size_t>(er.t0)];
        const TriInfo& t1 = tris[static_cast<std::size_t>(er.t1)];
        if (t0.cut == t1.cut) continue;
        const int a = static_cast<int>(kv.first >> 32);
        const int b = static_cast<int>(kv.first & 0xffffffffu);
        if (a == b) continue;
        auto addNeighbor = [&](int u, int v) {
            std::vector<int>& adj = rimAdj[static_cast<std::size_t>(u)];
            if (std::find(adj.begin(), adj.end(), v) == adj.end()) adj.push_back(v);
        };
        addNeighbor(a, b);
        addNeighbor(b, a);
        // 异形毛坯的平面(如叶盘毛坯平顶)与切削面的交线同样由 lattice 交点串联
        // 而成，需一并修顺；轴对齐方块毛坯已在 Impl 构造时整体禁用。
        rimActive[static_cast<std::size_t>(a)] = 1;
        rimActive[static_cast<std::size_t>(b)] = 1;
        rimEdgeLen.push_back((wpos[static_cast<std::size_t>(a)] -
                              wpos[static_cast<std::size_t>(b)])
                                 .length());
    }
    if (rimEdgeLen.empty()) return 0;

    std::sort(rimEdgeLen.begin(), rimEdgeLen.end());
    const double medianEdge = rimEdgeLen[rimEdgeLen.size() / 2];
    const double maxEdge = std::max(3.0 * medianEdge, 1.0);
    const double maxTotalMove = std::max(1.5, 2.0 * medianEdge);
    const double maxProjDist = std::max(4.0 * index.tolerance(), 0.25);
    const double freezeEps = 1e-3;
    const int iterations = 60;

    std::vector<Vec3> origPos = wpos;
    std::vector<char> moved(wpos.size(), 0);

    bool anyActive = false;
    for (std::size_t v = 0; v < wpos.size(); ++v) {
        if (!rimActive[v] || rimAdj[v].size() != 2u) continue;
        if (frozenBounds != nullptr && nearBounds(origPos[v], *frozenBounds, freezeEps))
            continue;
        const double lenA = (wpos[static_cast<std::size_t>(rimAdj[v][0])] - origPos[v]).length();
        const double lenB = (wpos[static_cast<std::size_t>(rimAdj[v][1])] - origPos[v]).length();
        if (lenA <= maxEdge && lenB <= maxEdge) {
            anyActive = true;
            break;
        }
    }
    if (!anyActive) return 0;

    // 4) 沿交线做 Taubin(λ/μ) 低通修顺：纯几何迭代(无每次最近点查询)，迭代结束后
    //    每个顶点只做一次到原始毛坯曲面的最近点投影，保持低通效果同时大幅降低开销。
    auto smoothStep = [&](double factor) {
        std::vector<std::pair<int, Vec3>> updates;
        updates.reserve(rimAdj.size() / 8 + 16);
        for (std::size_t v = 0; v < wpos.size(); ++v) {
            if (!rimActive[v]) continue;
            const std::vector<int>& adj = rimAdj[v];
            if (adj.size() != 2u) continue;
            const Vec3& p = wpos[v];
            if (frozenBounds != nullptr && nearBounds(origPos[v], *frozenBounds, freezeEps))
                continue;
            const Vec3& na = wpos[static_cast<std::size_t>(adj[0])];
            const Vec3& nb = wpos[static_cast<std::size_t>(adj[1])];
            const double lenA = (na - p).length();
            const double lenB = (nb - p).length();
            if (!(lenA <= maxEdge) || !(lenB <= maxEdge)) continue;
            const Vec3 avg = (na + nb) * 0.5;
            const Vec3 cand = p + (avg - p) * factor;
            if ((cand - origPos[v]).length() > maxTotalMove) continue;
            if ((cand - p).lengthSq() <= 1e-14) continue;
            updates.emplace_back(static_cast<int>(v), cand);
        }
        for (const auto& kv : updates)
            wpos[static_cast<std::size_t>(kv.first)] = kv.second;
    };
    for (int iter = 0; iter < iterations; ++iter) {
        smoothStep(0.5);
        smoothStep(-0.53);
    }

    // 迭代后一次性投影回原始毛坯曲面；投影失败或位移超限时恢复原交点。
    std::size_t activeCount = 0;
    for (std::size_t v = 0; v < wpos.size(); ++v) {
        if (!rimActive[v]) continue;
        const std::vector<int>& adj = rimAdj[v];
        if (adj.size() != 2u) continue;
        if (frozenBounds != nullptr && nearBounds(origPos[v], *frozenBounds, freezeEps))
            continue;
        ++activeCount;
        const Vec3 cand = wpos[v];
        Vec3 proj;
        if (!index.closestPoint(cand, proj, maxProjDist) ||
            (proj - origPos[v]).length() > maxTotalMove) {
            wpos[v] = origPos[v];
            continue;
        }
        if ((proj - origPos[v]).lengthSq() > 1e-14) {
            wpos[v] = proj;
            moved[v] = 1;
        }
    }
    (void)activeCount;

    // 5) 轻微修顺交线内侧一圈被 lattice 阶梯化的切削面顶点：这些顶点与已修顺的
    //    rim 相连，保留它们不动会让交界处在哑光着色下仍呈锯齿状面片。仅做切向
    //    Laplacian 低通并限制位移，避免改变切削面整体形状。
    {
        std::vector<char> isRim(wpos.size(), 0);
        for (std::size_t v = 0; v < wpos.size(); ++v)
            if (!rimAdj[v].empty()) isRim[v] = 1;
        std::vector<std::vector<int>> cutAdj(wpos.size());
        std::vector<char> band(wpos.size(), 0);
        for (const TriInfo& tr : tris) {
            if (!tr.cut) continue;
            const int vv[3] = {static_cast<int>(tr.v0), static_cast<int>(tr.v1),
                               static_cast<int>(tr.v2)};
            bool touchActiveRim = false;
            for (int v : vv)
                if (rimActive[v] && isRim[v]) touchActiveRim = true;
            if (!touchActiveRim) continue;
            for (int k = 0; k < 3; ++k) {
                const int a = vv[k], b = vv[(k + 1) % 3];
                if (a == b) continue;
                auto add = [&](int u, int w) {
                    std::vector<int>& adj = cutAdj[static_cast<std::size_t>(u)];
                    if (std::find(adj.begin(), adj.end(), w) == adj.end()) adj.push_back(w);
                };
                add(a, b);
                add(b, a);
            }
            for (int v : vv)
                if (!isRim[v]) band[v] = 1;
        }
        std::vector<int> bandIds;
        for (std::size_t v = 0; v < wpos.size(); ++v)
            if (band[v] && !cutAdj[v].empty()) bandIds.push_back(static_cast<int>(v));
        const double bandMove = std::max(0.5, 0.7 * medianEdge);
        for (int iter = 0; iter < 3 && !bandIds.empty(); ++iter) {
            for (int vid : bandIds) {
                const std::size_t v = static_cast<std::size_t>(vid);
                const Vec3& pcur = wpos[v];
                Vec3 avg{0.0, 0.0, 0.0};
                for (int nb : cutAdj[v]) avg = avg + wpos[static_cast<std::size_t>(nb)];
                avg = avg * (1.0 / static_cast<double>(cutAdj[v].size()));
                const Vec3 cand = pcur * 0.65 + avg * 0.35;
                if ((cand - origPos[v]).length() > bandMove) continue;
                if ((cand - pcur).lengthSq() <= 1e-14) continue;
                wpos[v] = cand;
                moved[v] = 1;
            }
        }
    }

    std::size_t movedCount = 0;
    for (const auto& v : moved) movedCount += v ? 1 : 0;
    if (movedCount == 0) return 0;

    // 6) 写回显示网格(同一位置的重复顶点同步更新，保持页内水密)。
    for (std::size_t i = 0; i < mesh.vertices.size(); ++i) {
        const int id = meshToWeld[i];
        if (id >= 0 && moved[static_cast<std::size_t>(id)])
            mesh.vertices[i] = wpos[static_cast<std::size_t>(id)];
    }
    return movedCount;
}

} // namespace camx::sim
