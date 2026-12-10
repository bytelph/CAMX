#include "Sim/Surface/unified_boundary_surface.h"

#include "Sim/Surface/dexel_surface_reconstructor.h"
#include "Sim/Sweep/dexel_projection.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

namespace camx::sim {
namespace {

// ---------------------------------------------------------------------------
// 统一 lattice(算法文档 §3.3/§3.4、§6.2)
// ---------------------------------------------------------------------------

struct Lattice {
    Vec3 origin;
    double h[3] = {0.0, 0.0, 0.0};
    int count[3] = {0, 0, 0}; // 每个轴向的采样点数(世界坐标 origin + k*h)
};

double compOf(const Vec3& p, int a) { return worldComp(p, a); }
void addComp(Vec3& p, int a, double v) {
    if (a == 0) p.x += v;
    else if (a == 1) p.y += v;
    else p.z += v;
}

bool nearly(double a, double b, double eps) {
    return std::fabs(a - b) <= eps * std::max({1.0, std::fabs(a), std::fabs(b)});
}

bool deriveLattice(const TriDexelModel& m, double eps, Lattice& L, std::string& err) {
    // X 网格 u=Y,v=Z;Y 网格 u=X,v=Z;Z 网格 u=X,v=Y(见 AxisProjection)。
    const DexelGrid& gx = m.xGrid;
    const DexelGrid& gy = m.yGrid;
    const DexelGrid& gz = m.zGrid;
    if (gx.empty() || gy.empty() || gz.empty()) {
        err = "统一边界重建:三向 Dexel 网格为空";
        return false;
    }
    auto bad = [&](const char* what) {
        err = std::string("统一边界重建:三向 Dexel 网格无法建立统一 lattice(") + what + ")";
        return false;
    };
    if (gy.uCount != gz.uCount) return bad("X 采样数不一致");
    if (gx.uCount != gz.vCount) return bad("Y 采样数不一致");
    if (gx.vCount != gy.vCount) return bad("Z 采样数不一致");
    if (!nearly(gy.uMin, gz.uMin, eps)) return bad("X 原点不一致");
    if (!nearly(gx.uMin, gz.vMin, eps)) return bad("Y 原点不一致");
    if (!nearly(gx.vMin, gy.vMin, eps)) return bad("Z 原点不一致");
    if (!nearly(gy.du, gz.du, eps)) return bad("X 步长不一致");
    if (!nearly(gx.du, gz.dv, eps)) return bad("Y 步长不一致");
    if (!nearly(gx.dv, gy.dv, eps)) return bad("Z 步长不一致");
    L.origin = {gy.uMin, gx.uMin, gx.vMin};
    L.h[0] = gy.du;
    L.h[1] = gx.du;
    L.h[2] = gx.dv;
    L.count[0] = gy.uCount;
    L.count[1] = gx.uCount;
    L.count[2] = gx.vCount;
    if (L.h[0] <= 0.0 || L.h[1] <= 0.0 || L.h[2] <= 0.0) return bad("步长非正");
    if (L.count[0] < 2 || L.count[1] < 2 || L.count[2] < 2) return bad("采样数过小");
    return true;
}

Vec3 latticePoint(const Lattice& L, int i, int j, int k) {
    return {L.origin.x + static_cast<double>(i) * L.h[0],
            L.origin.y + static_cast<double>(j) * L.h[1],
            L.origin.z + static_cast<double>(k) * L.h[2]};
}

// ---------------------------------------------------------------------------
// 统一网格边与边界交点(§3.4/§3.5/§6.3/§6.4)
// ---------------------------------------------------------------------------

struct EdgeKey {
    int i = 0;
    int j = 0;
    int k = 0;
    int axis = 0; // 0=X 1=Y 2=Z
    bool operator==(const EdgeKey& o) const {
        return i == o.i && j == o.j && k == o.k && axis == o.axis;
    }
};

struct EdgeKeyHash {
    std::size_t operator()(const EdgeKey& e) const {
        std::uint64_t h = static_cast<std::uint32_t>(e.i);
        h = h * 1000003ull ^ static_cast<std::uint32_t>(e.j);
        h = h * 1000003ull ^ static_cast<std::uint32_t>(e.k);
        h = h * 1000003ull ^ static_cast<std::uint32_t>(e.axis);
        return static_cast<std::size_t>(h ^ (h >> 32));
    }
};

const DexelGrid& gridOfAxis(const TriDexelModel& m, int axis) {
    return axis == 0 ? m.xGrid : (axis == 1 ? m.yGrid : m.zGrid);
}

// 网格边所在射线的 (u,v) 索引:边的另外两个轴向索引。
void rayIndexForEdge(const EdgeKey& e, int& u, int& v) {
    if (e.axis == 0) { u = e.j; v = e.k; }
    else if (e.axis == 1) { u = e.i; v = e.k; }
    else { u = e.i; v = e.j; }
}

int baseIndexOfEdge(const EdgeKey& e) {
    return e.axis == 0 ? e.i : (e.axis == 1 ? e.j : e.k);
}

// 半开区间包含:端点恰在网格节点时按“表面所在平面属于材料侧”处理,
// 由三向并集补足(算法文档 §4.1 OCCUPIED 定义)。
bool containsDepth(const DexelIntervals& ivs, double d) {
    for (const DexelInterval& iv : ivs) {
        if (d < iv.begin) break;
        if (d < iv.end) return true;
    }
    return false;
}

// 网格点占用:任一方向 Dexel 区间穿过该点即 OCCUPIED(§4.1)。
bool occupiedAt(const TriDexelModel& m, const Lattice& L, int i, int j, int k) {
    if (i < 0 || j < 0 || k < 0 || i >= L.count[0] || j >= L.count[1] || k >= L.count[2])
        return false;
    const Vec3 p = latticePoint(L, i, j, k);
    const DexelGrid& gx = m.xGrid; // u=Y,v=Z,深度 X
    if (j < gx.uCount && k < gx.vCount && containsDepth(gx.ray(j, k), p.x)) return true;
    const DexelGrid& gy = m.yGrid; // u=X,v=Z,深度 Y
    if (i < gy.uCount && k < gy.vCount && containsDepth(gy.ray(i, k), p.y)) return true;
    const DexelGrid& gz = m.zGrid; // u=X,v=Y,深度 Z
    if (i < gz.uCount && j < gz.vCount && containsDepth(gz.ray(i, j), p.z)) return true;
    return false;
}

struct EdgeNodeList {
    std::vector<double> ts;
    bool ambiguous = false;
    bool clamped = false;
};

// 从边所属方向的 Dexel 数据提取边界交点(§6.3)。
//
// 混合边(一端占用、一端空气)的真实交点是与空气侧相邻的那个区间端点:
//   - 下端占用、上端空气 → 取该边的 End(材料结束)候选;
//   - 下端空气、上端占用 → 取该边的 Begin(材料开始)候选。
// 这样既不会把相邻边共享的 lattice 节点重复计入,也不依赖候选的端点顺序。
// 所需侧候选缺失时退化为朝向空气侧的极值(零长度延伸);整条边没有端点时钳制到
// 占用侧网格节点(§4 Rule 1/3 的最小实现)。同一侧出现多个不同交点 = 薄壁/间隙,
// 标记 ambiguous,由调用方跳过该单元。
EdgeNodeList collectEdgeNodes(const TriDexelModel& m, const Lattice& L, const EdgeKey& e,
                              double eps) {
    EdgeNodeList out;
    const DexelGrid& g = gridOfAxis(m, e.axis);
    int u = 0;
    int v = 0;
    rayIndexForEdge(e, u, v);
    if (u < 0 || v < 0 || u >= g.uCount || v >= g.vCount) return out;

    int lo[3] = {e.i, e.j, e.k};
    int hi[3] = {e.i, e.j, e.k};
    hi[e.axis] += 1;
    const bool occLo = occupiedAt(m, L, lo[0], lo[1], lo[2]);
    const bool occHi = occupiedAt(m, L, hi[0], hi[1], hi[2]);
    if (occLo == occHi) return out; // 该边不跨越表面

    const int base = baseIndexOfEdge(e);
    const double h = L.h[e.axis];
    const double d0 = compOf(L.origin, e.axis) + static_cast<double>(base) * h;
    const double d1 = d0 + h;
    const double tEps = eps / h;

    struct Candidate {
        double t;
        int side; // 0=Begin 1=End
    };
    std::vector<Candidate> candidates;
    for (const DexelInterval& iv : g.ray(u, v)) {
        if (iv.begin > d1 + eps && iv.end > d1 + eps) break;
        const double ends[2] = {iv.begin, iv.end};
        for (int s = 0; s < 2; ++s) {
            const double d = ends[s];
            if (d < d0 - eps || d > d1 + eps) continue;
            double t = std::clamp((d - d0) / h, 0.0, 1.0);
            bool dup = false;
            for (const Candidate& c : candidates) {
                if (c.side == s && std::fabs(c.t - t) <= tEps) {
                    dup = true;
                    break;
                }
            }
            if (!dup) candidates.push_back({t, s});
        }
    }

    const int needSide = occLo ? 1 : 0; // 下占用取 End;下空气取 Begin
    std::vector<double> picked;
    for (const Candidate& c : candidates) {
        if (c.side != needSide) continue;
        if (!picked.empty() && std::fabs(picked.back() - c.t) <= tEps) continue;
        picked.push_back(c.t);
    }
    std::sort(picked.begin(), picked.end());

    if (picked.empty()) {
        if (!candidates.empty()) {
            // 所需侧缺失:退化为靠近空气侧的候选(数据不一致的诊断路径)。
            double t = candidates.front().t;
            for (const Candidate& c : candidates) {
                t = occLo ? std::max(t, c.t) : std::min(t, c.t);
            }
            out.ts = {t};
        } else {
            // 整条边没有任何端点:钳制到占用侧网格节点。
            out.ts.push_back(occLo ? 0.0 : 1.0);
            out.clamped = true;
        }
        return out;
    }
    out.ts = std::move(picked);
    if (out.ts.size() > 1) out.ambiguous = true;
    return out;
}

Vec3 edgePoint(const Lattice& L, const EdgeKey& e, double t) {
    Vec3 p = latticePoint(L, e.i, e.j, e.k);
    addComp(p, e.axis, t * L.h[e.axis]);
    return p;
}

// ---------------------------------------------------------------------------
// 局部多边形三角剖分(§9)
// ---------------------------------------------------------------------------

struct P2 {
    double x = 0.0;
    double y = 0.0;
};

double cross2(const P2& a, const P2& b, const P2& c) {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

// 阻塞判定用“含边界”的点在三角形内测试:共线的其他顶点也视为阻塞,从而不会
// 在剖分中被悄悄丢掉(否则相邻单元会留下 T-Junction/开放边)。
bool pointInTriangle2Inclusive(const P2& p, const P2& a, const P2& b, const P2& c) {
    const double d0 = cross2(a, b, p);
    const double d1 = cross2(b, c, p);
    const double d2 = cross2(c, a, p);
    return d0 >= -1e-18 && d1 >= -1e-18 && d2 >= -1e-18;
}

// 3D 边界环 → 三角形索引(引用 loop 下标)。
// 依次尝试 Newell 法向最大分量所在的两个投影平面(必要时退到第三个):非平面
// 边界环在某个投影下可能出现共线点,换一个投影仍可保持全部边界顶点。
bool triangulateLoop(const std::vector<Vec3>& loop, std::vector<std::array<int, 3>>& tris) {
    const int n = static_cast<int>(loop.size());
    if (n < 3) return false;

    Vec3 normal{0.0, 0.0, 0.0};
    for (int i = 0; i < n; ++i) {
        const Vec3& a = loop[static_cast<std::size_t>(i)];
        const Vec3& b = loop[static_cast<std::size_t>((i + 1) % n)];
        normal += a.cross(b);
    }
    const double mag[3] = {std::fabs(normal.x), std::fabs(normal.y), std::fabs(normal.z)};
    if (mag[0] <= 1e-18 && mag[1] <= 1e-18 && mag[2] <= 1e-18) return false;

    int order[3] = {0, 1, 2};
    std::sort(order, order + 3, [&](int a, int b) { return mag[a] > mag[b]; });

    for (int attempt = 0; attempt < 3; ++attempt) {
        const int drop = order[attempt];
        std::vector<P2> p2(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i) {
            const Vec3& p = loop[static_cast<std::size_t>(i)];
            if (drop == 0) p2[static_cast<std::size_t>(i)] = {p.y, p.z};
            else if (drop == 1) p2[static_cast<std::size_t>(i)] = {p.z, p.x};
            else p2[static_cast<std::size_t>(i)] = {p.x, p.y};
        }
        double area2 = 0.0;
        for (int i = 0; i < n; ++i) {
            const P2& a = p2[static_cast<std::size_t>(i)];
            const P2& b = p2[static_cast<std::size_t>((i + 1) % n)];
            area2 += a.x * b.y - a.y * b.x;
        }
        if (std::fabs(area2) <= 1e-18) continue;

        std::vector<int> poly(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i) poly[static_cast<std::size_t>(i)] = i;
        if (area2 < 0.0) std::reverse(poly.begin(), poly.end());

        std::vector<std::array<int, 3>> attemptTris;
        bool failed = false;
        int guard = 0;
        while (poly.size() > 3u && guard++ < 10000) {
            const int m = static_cast<int>(poly.size());
            bool clipped = false;
            for (int k = 0; k < m; ++k) {
                const int i0 = poly[static_cast<std::size_t>((k + m - 1) % m)];
                const int i1 = poly[static_cast<std::size_t>(k)];
                const int i2 = poly[static_cast<std::size_t>((k + 1) % m)];
                const P2& a = p2[static_cast<std::size_t>(i0)];
                const P2& b = p2[static_cast<std::size_t>(i1)];
                const P2& c = p2[static_cast<std::size_t>(i2)];
                const double cr = cross2(a, b, c);
                if (cr <= 1e-20) continue; // 反凹角 / 共线:换下一个候选
                bool ear = true;
                for (int j : poly) {
                    if (j == i0 || j == i1 || j == i2) continue;
                    if (pointInTriangle2Inclusive(p2[static_cast<std::size_t>(j)], a, b, c)) {
                        ear = false;
                        break;
                    }
                }
                if (ear) {
                    attemptTris.push_back({i0, i1, i2});
                    poly.erase(poly.begin() + k);
                    clipped = true;
                    break;
                }
            }
            if (!clipped) {
                failed = true;
                break;
            }
        }
        if (!failed && poly.size() == 3u) {
            attemptTris.push_back({poly[0], poly[1], poly[2]});
            tris = std::move(attemptTris);
            return true;
        }
        // 该投影失败:尝试下一个投影轴。
    }
    return false;
}

// 8 角占用形成的三线性场梯度(指向材料侧),用于三角形外法向定向。
Vec3 occupancyGradient(const bool occ[8], const Vec3& local, const Lattice& L) {
    auto o = [&](int i, int j, int k) {
        return occ[static_cast<std::size_t>(i | (j << 1) | (k << 2))] ? 1.0 : 0.0;
    };
    const double u = std::clamp(local.x, 0.0, 1.0);
    const double v = std::clamp(local.y, 0.0, 1.0);
    const double w = std::clamp(local.z, 0.0, 1.0);
    const double dU = (1.0 - v) * (1.0 - w) * (o(1, 0, 0) - o(0, 0, 0)) +
                      v * (1.0 - w) * (o(1, 1, 0) - o(0, 1, 0)) +
                      (1.0 - v) * w * (o(1, 0, 1) - o(0, 0, 1)) +
                      v * w * (o(1, 1, 1) - o(0, 1, 1));
    const double dV = (1.0 - u) * (1.0 - w) * (o(0, 1, 0) - o(0, 0, 0)) +
                      u * (1.0 - w) * (o(1, 1, 0) - o(1, 0, 0)) +
                      (1.0 - u) * w * (o(0, 1, 1) - o(0, 0, 1)) +
                      u * w * (o(1, 1, 1) - o(1, 0, 1));
    const double dW = (1.0 - u) * (1.0 - v) * (o(0, 0, 1) - o(0, 0, 0)) +
                      u * (1.0 - v) * (o(1, 0, 1) - o(1, 0, 0)) +
                      (1.0 - u) * v * (o(0, 1, 1) - o(0, 1, 0)) +
                      u * v * (o(1, 1, 1) - o(1, 1, 0));
    return {dU / L.h[0], dV / L.h[1], dW / L.h[2]};
}

// ---------------------------------------------------------------------------
// 顶点焊接 / 去重 / 输出(§11.1)
// ---------------------------------------------------------------------------

SurfaceMesh finalizeMesh(const std::vector<Vec3>& positions,
                         const std::vector<std::array<std::uint32_t, 3>>& triangles,
                         const Aabb* clip, double weldEps, double degArea) {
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

    std::vector<std::array<std::uint32_t, 3>> remapped;
    remapped.reserve(triangles.size());
    std::set<std::array<std::uint32_t, 3>> seen;
    for (const auto& t : triangles) {
        std::array<std::uint32_t, 3> r{addVertex(positions[t[0]]),
                                       addVertex(positions[t[1]]),
                                       addVertex(positions[t[2]])};
        if (r[0] == r[1] || r[1] == r[2] || r[0] == r[2]) continue;
        const Vec3& a = mesh.positions[r[0]];
        const Vec3& b = mesh.positions[r[1]];
        const Vec3& c = mesh.positions[r[2]];
        if ((b - a).cross(c - a).length() <= 2.0 * degArea) continue;
        const Vec3 cen = (a + b + c) / 3.0;
        if (clip != nullptr && !clip->contains(cen)) continue;
        std::array<std::uint32_t, 3> canon = r;
        std::sort(canon.begin(), canon.end());
        if (!seen.insert(canon).second) continue; // 完全重复面
        remapped.push_back(r);
    }

    // 丢弃孤立顶点(退化/裁剪后不再被任何三角形引用的顶点)。
    std::vector<char> used(mesh.positions.size(), 0);
    for (const auto& t : remapped) {
        used[t[0]] = 1;
        used[t[1]] = 1;
        used[t[2]] = 1;
    }
    std::vector<std::uint32_t> compact(mesh.positions.size(), 0);
    std::vector<Vec3> positions2;
    positions2.reserve(mesh.positions.size());
    for (std::size_t i = 0; i < mesh.positions.size(); ++i) {
        if (!used[i]) continue;
        compact[i] = static_cast<std::uint32_t>(positions2.size());
        positions2.push_back(mesh.positions[i]);
    }
    mesh.positions = std::move(positions2);
    mesh.triangles.reserve(remapped.size());
    for (const auto& t : remapped) {
        mesh.triangles.push_back({compact[t[0]], compact[t[1]], compact[t[2]]});
    }

    mesh.faceNormals.reserve(mesh.triangles.size());
    for (const auto& t : mesh.triangles) {
        const Vec3& a = mesh.positions[t[0]];
        const Vec3& b = mesh.positions[t[1]];
        const Vec3& c = mesh.positions[t[2]];
        mesh.faceNormals.push_back((b - a).cross(c - a).normalized());
    }
    mesh.updateBounds();
    return mesh;
}

// 单元格角序:bit = di | dj<<1 | dk<<2(与 Aabb::corner 编码一致)。
int cellCornerIndex(int di, int dj, int dk) { return di | (dj << 1) | (dk << 2); }

} // namespace

// ---------------------------------------------------------------------------
// 对外入口
// ---------------------------------------------------------------------------

UnifiedBoundaryReconstructor::UnifiedBoundaryReconstructor(const GeometryTolerance& tol)
    : tol_(tol) {}

bool UnifiedBoundaryReconstructor::build(const TriDexelModel& model, const Aabb* clipBounds,
                                         ReconstructionResult& out,
                                         UnifiedBoundaryStats* statsOut) const {
    out = {};
    UnifiedBoundaryStats stats;

    Lattice L;
    std::string err;
    if (!deriveLattice(model, tol_.vertexWeldEpsilon, L, err)) {
        out.warnings.push_back(err);
        if (statsOut != nullptr) *statsOut = stats;
        return false;
    }

    const double nodeEps = tol_.intervalMergeEpsilon;
    const double weldEps = tol_.vertexWeldEpsilon;
    const double degArea = tol_.degenerateTriangleArea;

    std::unordered_map<EdgeKey, EdgeNodeList, EdgeKeyHash> edgeCache;
    auto edgeNodes = [&](const EdgeKey& e) -> const EdgeNodeList& {
        const auto it = edgeCache.find(e);
        if (it != edgeCache.end()) return it->second;
        EdgeNodeList list = collectEdgeNodes(model, L, e, nodeEps);
        if (list.clamped) ++stats.clampedEdgeNodes;
        return edgeCache.emplace(e, std::move(list)).first->second;
    };

    // 单元遍历范围:lattice 单元索引 ∈ [-1, count-1](外侧补一层空气单元,
    // 使毛坯外表面和与 lattice 平面重合的表面也能成为边界单元)。
    int c0[3] = {-1, -1, -1};
    int c1[3] = {L.count[0] - 1, L.count[1] - 1, L.count[2] - 1};
    if (clipBounds != nullptr) {
        for (int a = 0; a < 3; ++a) {
            const double mn = compOf(clipBounds->min, a) - L.h[a];
            const double mx = compOf(clipBounds->max, a) + L.h[a];
            const int lo = static_cast<int>(std::floor(
                               (mn - compOf(L.origin, a)) / L.h[a])) -
                           1;
            const int hi = static_cast<int>(std::ceil(
                               (mx - compOf(L.origin, a)) / L.h[a])) +
                           1;
            c0[a] = std::max(c0[a], lo);
            c1[a] = std::min(c1[a], hi);
        }
    }

    std::vector<Vec3> outPositions;
    std::vector<std::array<std::uint32_t, 3>> outTriangles;

    for (int ci = c0[0]; ci <= c1[0]; ++ci) {
        for (int cj = c0[1]; cj <= c1[1]; ++cj) {
            for (int ck = c0[2]; ck <= c1[2]; ++ck) {
                ++stats.candidateCells;

                bool occ[8];
                int occCount = 0;
                for (int dk = 0; dk < 2; ++dk) {
                    for (int dj = 0; dj < 2; ++dj) {
                        for (int di = 0; di < 2; ++di) {
                            const bool o = occupiedAt(model, L, ci + di, cj + dj, ck + dk);
                            occ[static_cast<std::size_t>(cellCornerIndex(di, dj, dk))] = o;
                            occCount += o ? 1 : 0;
                        }
                    }
                }
                if (occCount == 0 || occCount == 8) continue; // 内部/外部单元
                ++stats.boundaryCells;
                const std::size_t posStart = outPositions.size();
                const std::size_t triStart = outTriangles.size();

                // 本单元用到的交点(按 EdgeKey 去重)。
                struct LocalNode {
                    EdgeKey key;
                    double t = 0.0;
                    Vec3 pos;
                };
                std::vector<LocalNode> nodes;
                std::unordered_map<EdgeKey, int, EdgeKeyHash> nodeIndex;
                bool invalid = false;

                auto nodeForEdge = [&](const EdgeKey& key) -> int {
                    const auto hit = nodeIndex.find(key);
                    if (hit != nodeIndex.end()) return hit->second;
                    const EdgeNodeList& list = edgeNodes(key);
                    if (list.ambiguous || list.ts.size() != 1u) return -1;
                    const int idx = static_cast<int>(nodes.size());
                    nodes.push_back({key, list.ts[0], edgePoint(L, key, list.ts[0])});
                    nodeIndex.emplace(key, idx);
                    return idx;
                };

                std::vector<std::pair<int, int>> segments;

                // 6 个面:每个面按 4 条边收集交点,并按 2/4 交叉连接成边界线段。
                for (int faceAxis = 0; faceAxis < 3 && !invalid; ++faceAxis) {
                    const int axisB = (faceAxis + 1) % 3;
                    const int axisC = (faceAxis + 2) % 3;
                    for (int side = 0; side <= 1 && !invalid; ++side) {
                        auto cornerOcc = [&](int b, int c) {
                            int v[3];
                            v[faceAxis] = side;
                            v[axisB] = b;
                            v[axisC] = c;
                            return occ[static_cast<std::size_t>(
                                cellCornerIndex(v[0], v[1], v[2]))];
                        };
                        auto makeEdge = [&](int axis, int offB, int offC) {
                            int base[3];
                            base[faceAxis] = (faceAxis == 0 ? ci : (faceAxis == 1 ? cj : ck)) + side;
                            base[axisB] = (axisB == 0 ? ci : (axisB == 1 ? cj : ck)) + offB;
                            base[axisC] = (axisC == 0 ? ci : (axisC == 1 ? cj : ck)) + offC;
                            return EdgeKey{base[0], base[1], base[2], axis};
                        };

                        struct FaceEdge {
                            EdgeKey key;
                            int cb0, cc0, cb1, cc1;
                        };
                        const FaceEdge fe[4] = {
                            {makeEdge(axisB, 0, 0), 0, 0, 1, 0},
                            {makeEdge(axisC, 1, 0), 1, 0, 1, 1},
                            {makeEdge(axisB, 0, 1), 1, 1, 0, 1},
                            {makeEdge(axisC, 0, 0), 0, 1, 0, 0},
                        };

                        int cross[4] = {-1, -1, -1, -1};
                        int nCross = 0;
                        for (int e = 0; e < 4; ++e) {
                            if (cornerOcc(fe[e].cb0, fe[e].cc0) ==
                                cornerOcc(fe[e].cb1, fe[e].cc1))
                                continue;
                            const int node = nodeForEdge(fe[e].key);
                            if (node < 0) {
                                invalid = true;
                                break;
                            }
                            cross[e] = node;
                            ++nCross;
                        }
                        if (invalid) break;

                        if (nCross == 0) continue;
                        if (nCross == 2) {
                            int a = -1;
                            int b = -1;
                            for (int e = 0; e < 4; ++e) {
                                if (cross[e] < 0) continue;
                                if (a < 0) a = cross[e];
                                else b = cross[e];
                            }
                            segments.emplace_back(a, b);
                        } else if (nCross == 4) {
                            // 对角歧义:用面法向方向 Dexel 给出四角标量,双线性鞍点判决
                            // (算法文档 §7.4 的渐近判决实现)。
                            ++stats.ambiguousFaces;
                            auto scalar = [&](int b, int c) {
                                int v[3];
                                v[faceAxis] = (faceAxis == 0 ? ci : (faceAxis == 1 ? cj : ck)) + side;
                                v[axisB] = (axisB == 0 ? ci : (axisB == 1 ? cj : ck)) + b;
                                v[axisC] = (axisC == 0 ? ci : (axisC == 1 ? cj : ck)) + c;
                                const bool o = cornerOcc(b, c);
                                const DexelGrid& g = gridOfAxis(model, faceAxis);
                                int u = 0;
                                int w = 0;
                                if (faceAxis == 0) {
                                    u = v[1];
                                    w = v[2];
                                } else if (faceAxis == 1) {
                                    u = v[0];
                                    w = v[2];
                                } else {
                                    u = v[0];
                                    w = v[1];
                                }
                                const double face = compOf(L.origin, faceAxis) +
                                                    static_cast<double>(v[faceAxis]) * L.h[faceAxis];
                                double mag = L.h[faceAxis];
                                if (u >= 0 && w >= 0 && u < g.uCount && w < g.vCount) {
                                    bool found = false;
                                    double best = 0.0;
                                    for (const DexelInterval& iv : g.ray(u, w)) {
                                        const double ends[2] = {iv.begin, iv.end};
                                        for (double d : ends) {
                                            const double dd = std::fabs(d - face);
                                            if (!found || dd < best) {
                                                best = dd;
                                                found = true;
                                            }
                                        }
                                    }
                                    if (found) mag = best;
                                }
                                return (o ? 1.0 : -1.0) * std::max(mag, 1e-12);
                            };
                            const double f00 = scalar(0, 0);
                            const double f10 = scalar(1, 0);
                            const double f11 = scalar(1, 1);
                            const double f01 = scalar(0, 1);
                            const double d = f00 - f10 - f01 + f11;
                            const double q = f00 * f11 - f10 * f01;
                            const double fs = std::fabs(d) > 1e-12 ? q / d : q;
                            // fs > 0:正(占用)角连通 → 隔离两个非占用角。
                            const bool isolateAir = fs > 0.0;
                            auto addAround = [&](int eA, int eB) {
                                if (cross[eA] >= 0 && cross[eB] >= 0)
                                    segments.emplace_back(cross[eA], cross[eB]);
                            };
                            const int eAround[4][2] = {{3, 0}, {0, 1}, {1, 2}, {2, 3}};
                            const int cb[4] = {0, 1, 1, 0};
                            const int cc[4] = {0, 0, 1, 1};
                            for (int corner = 0; corner < 4; ++corner) {
                                const bool o = cornerOcc(cb[corner], cc[corner]);
                                const bool isolate = isolateAir ? !o : o;
                                if (isolate) addAround(eAround[corner][0], eAround[corner][1]);
                            }
                        } else {
                            invalid = true;
                            break;
                        }
                    }
                }

                if (invalid) {
                    ++stats.invalidCells;
                    continue;
                }

                // 边界邻接图:每个交点度数必须为 2(§7.3)。
                const int nodeCount = static_cast<int>(nodes.size());
                std::vector<std::vector<int>> adj(static_cast<std::size_t>(nodeCount));
                for (int s = 0; s < static_cast<int>(segments.size()); ++s) {
                    const auto& seg = segments[static_cast<std::size_t>(s)];
                    if (seg.first < 0 || seg.second < 0 || seg.first == seg.second) {
                        invalid = true;
                        break;
                    }
                    adj[static_cast<std::size_t>(seg.first)].push_back(s);
                    adj[static_cast<std::size_t>(seg.second)].push_back(s);
                }
                if (!invalid) {
                    for (int i = 0; i < nodeCount; ++i) {
                        if (adj[static_cast<std::size_t>(i)].size() != 2u) {
                            invalid = true;
                            break;
                        }
                    }
                }
                if (invalid) {
                    ++stats.invalidCells;
                    continue;
                }

                std::vector<char> usedSegment(segments.size(), 0);
                std::vector<char> visitedNode(static_cast<std::size_t>(nodeCount), 0);
                std::vector<std::array<std::uint32_t, 3>> cellTriangles;
                bool cellTriFailed = false;

                for (int start = 0; start < nodeCount && !cellTriFailed; ++start) {
                    if (visitedNode[static_cast<std::size_t>(start)]) continue;
                    std::vector<int> loop;
                    int cur = start;
                    int prevSeg = -1;
                    bool closed = false;
                    for (int guard = 0; guard <= static_cast<int>(segments.size()) + 1; ++guard) {
                        const auto& a = adj[static_cast<std::size_t>(cur)];
                        const int seg = (a[0] != prevSeg) ? a[0] : a[1];
                        if (usedSegment[static_cast<std::size_t>(seg)]) break;
                        usedSegment[static_cast<std::size_t>(seg)] = 1;
                        loop.push_back(cur);
                        visitedNode[static_cast<std::size_t>(cur)] = 1;
                        const auto& sd = segments[static_cast<std::size_t>(seg)];
                        cur = (sd.first == cur) ? sd.second : sd.first;
                        prevSeg = seg;
                        if (cur == start) {
                            closed = true;
                            break;
                        }
                    }
                    if (!closed || loop.size() < 3u) {
                        // 退化细条(如恰好落在 lattice 节点上的尖角)不产生面,不计失败。
                        if (!closed) cellTriFailed = true;
                        continue;
                    }
                    visitedNode[static_cast<std::size_t>(cur)] = 1;

                    std::vector<Vec3> loopPos;
                    loopPos.reserve(loop.size());
                    for (int idx : loop) loopPos.push_back(nodes[static_cast<std::size_t>(idx)].pos);

                    // 去掉重合相邻点(尖角处不同 edge key 落在同一 lattice 节点)。
                    std::vector<Vec3> clean;
                    for (const Vec3& p : loopPos) {
                        if (!clean.empty() && (p - clean.back()).lengthSq() <= weldEps * weldEps)
                            continue;
                        clean.push_back(p);
                    }
                    if (clean.size() > 1u &&
                        (clean.front() - clean.back()).lengthSq() <= weldEps * weldEps)
                        clean.pop_back();
                    if (clean.size() < 3u) continue; // 退化环

                    std::vector<std::array<int, 3>> triIdx;
                    if (!triangulateLoop(clean, triIdx)) {
                        cellTriFailed = true;
                        break;
                    }

                    const Vec3 cellMin = latticePoint(L, ci, cj, ck);
                    for (const auto& ti : triIdx) {
                        Vec3 a = clean[static_cast<std::size_t>(ti[0])];
                        Vec3 b = clean[static_cast<std::size_t>(ti[1])];
                        Vec3 c = clean[static_cast<std::size_t>(ti[2])];
                        Vec3 n = (b - a).cross(c - a);
                        if (n.lengthSq() <= 1e-30) continue;
                        const Vec3 cen = (a + b + c) / 3.0;
                        const Vec3 local{(cen.x - cellMin.x) / L.h[0],
                                         (cen.y - cellMin.y) / L.h[1],
                                         (cen.z - cellMin.z) / L.h[2]};
                        const Vec3 grad = occupancyGradient(occ, local, L);
                        if (n.dot(grad) > 0.0) std::swap(b, c);

                        const std::uint32_t base =
                            static_cast<std::uint32_t>(outPositions.size());
                        outPositions.push_back(a);
                        outPositions.push_back(b);
                        outPositions.push_back(c);
                        outTriangles.push_back({base, base + 1u, base + 2u});
                    }
                    ++stats.boundaryLoops;
                }

                if (cellTriFailed) {
                    // 该单元整体作废:回退本单元已追加的顶点/三角形。
                    outPositions.resize(posStart);
                    outTriangles.resize(triStart);
                    ++stats.invalidCells;
                }
            }
        }
    }

    out.mesh = finalizeMesh(outPositions, outTriangles, clipBounds, weldEps, degArea);
    stats.triangles = out.mesh.triangles.size();

    if (stats.invalidCells > 0) {
        out.warnings.push_back("统一边界重建:" + std::to_string(stats.invalidCells) +
                               " 个边界单元因交点缺失/环不闭合/剖分失败被跳过");
    }
    if (stats.ambiguousFaces > 0) {
        out.warnings.push_back("统一边界重建:" + std::to_string(stats.ambiguousFaces) +
                               " 个 4 交叉面使用双线性鞍点判决");
    }
    if (stats.clampedEdgeNodes > 0) {
        out.warnings.push_back("统一边界重建:" + std::to_string(stats.clampedEdgeNodes) +
                               " 个交点因三向占用不一致被钳制到网格节点");
    }
    if (out.mesh.triangles.empty()) {
        out.warnings.push_back("统一边界重建:未生成任何三角形");
    }
    if (statsOut != nullptr) *statsOut = stats;
    return true;
}

} // namespace camx::sim
