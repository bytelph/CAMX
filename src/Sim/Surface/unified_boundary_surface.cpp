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

// 端点落在网格平面上(数值误差内)时吸附到平面:布尔/扫掠计算会把本应在
// z=18 的端点算成 18±4e-15,若不吸附,占用会被判到平面“内侧”多出一层,
// 导致槽底与壁面交界处出现多余的 Z 交点/斜面。吸附只作用于表面重建的只读视图。
double snapToPlane(double d, double origin, double h, double eps) {
    if (h <= 0.0) return d;
    const double f = (d - origin) / h;
    const double k = std::round(f);
    if (std::fabs(f - k) * h <= eps) return origin + k * h;
    return d;
}

// 半开区间包含:端点恰在网格节点时按“表面平面属于空气侧”处理(end 吸附到
// 平面后不属于材料;begin 吸附后属于材料),由三向并集补足(§4.1 OCCUPIED)。
bool containsDepth(const DexelIntervals& ivs, double d, double origin, double h, double snapEps) {
    for (const DexelInterval& iv : ivs) {
        const double b = snapToPlane(iv.begin, origin, h, snapEps);
        const double e = snapToPlane(iv.end, origin, h, snapEps);
        if (d < b) break;
        if (d < e) return true;
    }
    return false;
}

bool rawOccupiedAt(const TriDexelModel& m, const Lattice& L, int i, int j, int k,
                   double snapEps) {
    if (i < 0 || j < 0 || k < 0 || i >= L.count[0] || j >= L.count[1] || k >= L.count[2])
        return false;
    const Vec3 p = latticePoint(L, i, j, k);
    const DexelGrid& gx = m.xGrid; // u=Y,v=Z,深度 X
    if (j < gx.uCount && k < gx.vCount &&
        containsDepth(gx.ray(j, k), p.x, L.origin.x, L.h[0], snapEps))
        return true;
    const DexelGrid& gy = m.yGrid; // u=X,v=Z,深度 Y
    if (i < gy.uCount && k < gy.vCount &&
        containsDepth(gy.ray(i, k), p.y, L.origin.y, L.h[1], snapEps))
        return true;
    const DexelGrid& gz = m.zGrid; // u=X,v=Y,深度 Z
    if (i < gz.uCount && j < gz.vCount &&
        containsDepth(gz.ray(i, j), p.z, L.origin.z, L.h[2], snapEps))
        return true;
    return false;
}

// 轴对齐材料凸角的占用补齐(数据规则化的最小实现):
// 当布尔/扫掠在壁线(y=const 或 x=const)上采样时,会把恰好在壁线上的角点判成空气
// (例如方形/三角环槽的中心岛顶角)。若该点同时被相邻射线上的 X 向壁面与 Y 向壁面
// 证实(壁面位置等于该点坐标),且材料象限相邻的三个网格点都是材料,则该点属于材料
// 的凸角,补为 OCCUPIED。只对 lattice 点生效,不修改真实 Dexel。
bool cornerFillOccupied(const TriDexelModel& m, const Lattice& L, int i, int j, int k,
                        double snapEps) {
    if (i < 0 || j < 0 || k < 0 || i >= L.count[0] || j >= L.count[1] || k >= L.count[2])
        return false;
    const Vec3 p = latticePoint(L, i, j, k);
    const double eps = snapEps;

    int sx = 0; // 材料在 +x 还是 -x
    const DexelGrid& gx = m.xGrid;
    for (int s : {-1, 1}) {
        const int jd = j + s;
        if (jd < 0 || jd >= gx.uCount || k < 0 || k >= gx.vCount) continue;
        for (const DexelInterval& iv : gx.ray(jd, k)) {
            if (std::fabs(iv.begin - p.x) <= eps) {
                sx = +1;
                break;
            }
            if (std::fabs(iv.end - p.x) <= eps) {
                sx = -1;
                break;
            }
        }
        if (sx != 0) break;
    }
    if (sx == 0) return false;

    int sy = 0; // 材料在 +y 还是 -y
    const DexelGrid& gy = m.yGrid;
    for (int s : {-1, 1}) {
        const int id = i + s;
        if (id < 0 || id >= gy.uCount || k < 0 || k >= gy.vCount) continue;
        for (const DexelInterval& iv : gy.ray(id, k)) {
            if (std::fabs(iv.begin - p.y) <= eps) {
                sy = +1;
                break;
            }
            if (std::fabs(iv.end - p.y) <= eps) {
                sy = -1;
                break;
            }
        }
        if (sy != 0) break;
    }
    if (sy == 0) return false;

    // 材料象限内的对角点必须在材料中;两条相邻边至少一条在材料中(壁线上的相邻
    // 采样点可能同样被布尔在边界上漏掉,因此不要求两条都满足)。
    return rawOccupiedAt(m, L, i + sx, j + sy, k, snapEps) &&
           (rawOccupiedAt(m, L, i + sx, j, k, snapEps) ||
            rawOccupiedAt(m, L, i, j + sy, k, snapEps));
}

// 网格点占用:任一方向 Dexel 区间穿过该点即 OCCUPIED(§4.1),再做轴对齐凸角补齐。
bool occupiedAt(const TriDexelModel& m, const Lattice& L, int i, int j, int k, double snapEps) {
    if (rawOccupiedAt(m, L, i, j, k, snapEps)) return true;
    return cornerFillOccupied(m, L, i, j, k, snapEps);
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
                              double eps, double snapEps) {
    EdgeNodeList out;
    const DexelGrid& g = gridOfAxis(m, e.axis);
    int u = 0;
    int v = 0;
    rayIndexForEdge(e, u, v);
    if (u < 0 || v < 0 || u >= g.uCount || v >= g.vCount) return out;

    int lo[3] = {e.i, e.j, e.k};
    int hi[3] = {e.i, e.j, e.k};
    hi[e.axis] += 1;
    const bool occLo = occupiedAt(m, L, lo[0], lo[1], lo[2], snapEps);
    const bool occHi = occupiedAt(m, L, hi[0], hi[1], hi[2], snapEps);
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
            const double d = snapToPlane(ends[s], compOf(L.origin, e.axis), h, snapEps);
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

// 对一个简单多边形子集做耳切(索引引用 loop)。依次尝试 Newell 法向最大分量所在
// 的三个投影平面:非平面边界环在某个投影下可能出现共线点,换一个投影仍可保持
// 全部边界顶点。
bool earClipSubset(const std::vector<Vec3>& loop, std::vector<int> poly,
                   std::vector<std::array<int, 3>>& tris) {
    const int n = static_cast<int>(poly.size());
    if (n < 3) return false;

    Vec3 normal{0.0, 0.0, 0.0};
    for (int i = 0; i < n; ++i) {
        const Vec3& a = loop[static_cast<std::size_t>(poly[static_cast<std::size_t>(i)])];
        const Vec3& b = loop[static_cast<std::size_t>(poly[static_cast<std::size_t>((i + 1) % n)])];
        normal += a.cross(b);
    }
    const double mag[3] = {std::fabs(normal.x), std::fabs(normal.y), std::fabs(normal.z)};
    if (mag[0] <= 1e-18 && mag[1] <= 1e-18 && mag[2] <= 1e-18) return false;

    int order[3] = {0, 1, 2};
    std::sort(order, order + 3, [&](int a, int b) { return mag[a] > mag[b]; });

    for (int attempt = 0; attempt < 3; ++attempt) {
        const int drop = order[attempt];
        std::vector<P2> p2(loop.size());
        for (int idx : poly) {
            const Vec3& p = loop[static_cast<std::size_t>(idx)];
            if (drop == 0) p2[static_cast<std::size_t>(idx)] = {p.y, p.z};
            else if (drop == 1) p2[static_cast<std::size_t>(idx)] = {p.z, p.x};
            else p2[static_cast<std::size_t>(idx)] = {p.x, p.y};
        }
        double area2 = 0.0;
        for (int i = 0; i < n; ++i) {
            const P2& a = p2[static_cast<std::size_t>(poly[static_cast<std::size_t>(i)])];
            const P2& b =
                p2[static_cast<std::size_t>(poly[static_cast<std::size_t>((i + 1) % n)])];
            area2 += a.x * b.y - a.y * b.x;
        }
        if (std::fabs(area2) <= 1e-18) continue;

        std::vector<int> work = poly;
        if (area2 < 0.0) std::reverse(work.begin(), work.end());

        std::vector<std::array<int, 3>> attemptTris;
        bool failed = false;
        int guard = 0;
        while (work.size() > 3u && guard++ < 10000) {
            const int m = static_cast<int>(work.size());
            bool clipped = false;
            for (int k = 0; k < m; ++k) {
                const int i0 = work[static_cast<std::size_t>((k + m - 1) % m)];
                const int i1 = work[static_cast<std::size_t>(k)];
                const int i2 = work[static_cast<std::size_t>((k + 1) % m)];
                const P2& a = p2[static_cast<std::size_t>(i0)];
                const P2& b = p2[static_cast<std::size_t>(i1)];
                const P2& c = p2[static_cast<std::size_t>(i2)];
                const double cr = cross2(a, b, c);
                if (cr <= 1e-20) continue; // 反凹角 / 共线:换下一个候选
                bool ear = true;
                for (int j : work) {
                    if (j == i0 || j == i1 || j == i2) continue;
                    if (pointInTriangle2Inclusive(p2[static_cast<std::size_t>(j)], a, b, c)) {
                        ear = false;
                        break;
                    }
                }
                if (ear) {
                    attemptTris.push_back({i0, i1, i2});
                    work.erase(work.begin() + k);
                    clipped = true;
                    break;
                }
            }
            if (!clipped) {
                failed = true;
                break;
            }
        }
        if (!failed && work.size() == 3u) {
            attemptTris.push_back({work[0], work[1], work[2]});
            tris.insert(tris.end(), attemptTris.begin(), attemptTris.end());
            return true;
        }
        // 该投影失败:尝试下一个投影轴。
    }
    return false;
}

// 带强制对角线(尖角棱)的多边形三角剖分:先沿强制对角线把多边形拆成两个子多边形
// 再分别耳切。强制边因此成为两个子剖分共享的内部边,不会在折角处留下开放边。
bool triangulateSubset(const std::vector<Vec3>& loop, std::vector<int> poly,
                       const std::vector<std::pair<int, int>>& forced,
                       std::vector<std::array<int, 3>>& tris) {
    if (poly.size() < 3u) return false;
    if (poly.size() == 3u) {
        tris.push_back({poly[0], poly[1], poly[2]});
        return true;
    }

    const int m = static_cast<int>(poly.size());
    auto positionOf = [&](int value) {
        for (int k = 0; k < m; ++k)
            if (poly[static_cast<std::size_t>(k)] == value) return k;
        return -1;
    };
    for (const auto& fp : forced) {
        const int pu = positionOf(fp.first);
        const int pv = positionOf(fp.second);
        if (pu < 0 || pv < 0 || pu == pv) continue;
        if ((pu + 1) % m == pv || (pv + 1) % m == pu) continue; // 已是边界边
        std::vector<int> a;
        std::vector<int> b;
        for (int k = pu;; k = (k + 1) % m) {
            a.push_back(poly[static_cast<std::size_t>(k)]);
            if (k == pv) break;
        }
        for (int k = pv;; k = (k + 1) % m) {
            b.push_back(poly[static_cast<std::size_t>(k)]);
            if (k == pu) break;
        }
        auto filter = [&](const std::vector<int>& sub, int usedA, int usedB) {
            std::vector<std::pair<int, int>> out;
            for (const auto& f : forced) {
                if ((f.first == usedA && f.second == usedB) ||
                    (f.first == usedB && f.second == usedA))
                    continue;
                bool hasA = false;
                bool hasB = false;
                for (int v : sub) {
                    if (v == f.first) hasA = true;
                    if (v == f.second) hasB = true;
                }
                if (hasA && hasB) out.push_back(f);
            }
            return out;
        };
        std::vector<std::array<int, 3>> ta;
        std::vector<std::array<int, 3>> tb;
        if (triangulateSubset(loop, a, filter(a, fp.first, fp.second), ta) &&
            triangulateSubset(loop, b, filter(b, fp.first, fp.second), tb)) {
            tris.insert(tris.end(), ta.begin(), ta.end());
            tris.insert(tris.end(), tb.begin(), tb.end());
            return true;
        }
    }
    return earClipSubset(loop, poly, tris);
}

bool triangulateLoop(const std::vector<Vec3>& loop,
                     const std::vector<std::pair<int, int>>& forced,
                     std::vector<std::array<int, 3>>& tris) {
    std::vector<int> poly(loop.size());
    for (std::size_t i = 0; i < loop.size(); ++i) poly[i] = static_cast<int>(i);
    return triangulateSubset(loop, poly, forced, tris);
}

// T 型接点修复(§11.3):三角形一条边的内部落在另一个环顶点上时,沿该顶点把三角形
// 拆成两个,使该顶点在两侧网格中共享。尖角恰好落在两条边延长线交点上的退化情形
// 由这里兜底(耳切会产生零面积三角形,不能靠简单删面)。
bool vertexOnOpenSegment(const std::vector<Vec3>& pts, int v, int a, int b, double eps) {
    const Vec3 ab = pts[static_cast<std::size_t>(b)] - pts[static_cast<std::size_t>(a)];
    const double l2 = ab.lengthSq();
    if (l2 <= eps * eps) return false;
    const Vec3 av = pts[static_cast<std::size_t>(v)] - pts[static_cast<std::size_t>(a)];
    const double t = av.dot(ab) / l2;
    if (t <= 1e-9 || t >= 1.0 - 1e-9) return false;
    return (av - ab * t).length() <= eps;
}

void splitTJunctions(const std::vector<Vec3>& pts, std::vector<std::array<int, 3>>& tris,
                     double eps) {
    const int n = static_cast<int>(pts.size());
    for (int pass = 0; pass < 4; ++pass) {
        bool changed = false;
        std::vector<std::array<int, 3>> out;
        out.reserve(tris.size() + 4);
        for (const auto& t : tris) {
            bool split = false;
            for (int e = 0; e < 3 && !split; ++e) {
                const int a = t[static_cast<std::size_t>(e)];
                const int b = t[static_cast<std::size_t>((e + 1) % 3)];
                const int c = t[static_cast<std::size_t>((e + 2) % 3)];
                for (int v = 0; v < n; ++v) {
                    if (v == a || v == b || v == c) continue;
                    if (!vertexOnOpenSegment(pts, v, a, b, eps)) continue;
                    out.push_back({a, v, c});
                    out.push_back({v, b, c});
                    split = true;
                    changed = true;
                    break;
                }
            }
            if (!split) out.push_back(t);
        }
        tris.swap(out);
        if (!changed) break;
    }
}

// ---------------------------------------------------------------------------
// 尖角恢复(算法文档 §8.1 的最小实现)
//
// 边界环的两个相邻竖壁交点来自不同采样轴(X/Y)时,它们各自位于一张竖直壁上。
// 用同一方向 Dexel 在相邻射线上的端点把两段壁线拟合成直线,求交得到真实竖壁
// 棱的位置,插到环里,避免耳切把尖角切成斜边。只接受交点距两个原交点都不超过
// maxDist 的情况(圆弧/圆柱的切向交点通常远离采样点,会被拒绝)。
// ---------------------------------------------------------------------------

struct WallCorner {
    bool valid = false;
    double x = 0.0;
    double y = 0.0;
};

bool nearestEndpoint(const DexelIntervals& ivs, double v, double tol, double& out) {
    bool found = false;
    double best = tol;
    for (const DexelInterval& iv : ivs) {
        const double ends[2] = {iv.begin, iv.end};
        for (double d : ends) {
            const double dd = std::fabs(d - v);
            if (dd <= best) {
                best = dd;
                out = d;
                found = true;
            }
        }
    }
    return found;
}

// 取节点某侧相邻射线上的同壁端点,返回 xy 平面内的壁线两点。
bool wallLineCandidate(const TriDexelModel& m, const Lattice& L, int axis, const Vec3& p,
                       int sign, Vec3& a, Vec3& b) {
    const int k = static_cast<int>(std::lround((p.z - L.origin.z) / L.h[2]));
    const double flatTol = 0.02 * std::max(L.h[0], L.h[1]);
    if (axis == 0) { // X 边:壁线 x(y),相邻射线的 Y 索引
        const int j = static_cast<int>(std::lround((p.y - L.origin.y) / L.h[1]));
        const int jd = j + sign;
        const DexelGrid& g = m.xGrid; // u=Y,v=Z
        if (jd < 0 || jd >= L.count[1] || jd >= g.uCount || k < 0 || k >= g.vCount) return false;
        double xa = 0.0;
        if (!nearestEndpoint(g.ray(jd, k), p.x, 2.0 * L.h[0], xa)) return false;
        // 再下一根射线必须仍在同一条直壁线上:圆弧/圆柱的切向端点会偏离。
        const int jd2 = jd + sign;
        if (jd2 >= 0 && jd2 < L.count[1] && jd2 < g.uCount) {
            double xa2 = 0.0;
            const double target = p.x + 2.0 * (xa - p.x);
            if (nearestEndpoint(g.ray(jd2, k), target, 2.0 * L.h[0], xa2)) {
                const double y1 = L.origin.y + static_cast<double>(jd) * L.h[1];
                const double y2 = L.origin.y + static_cast<double>(jd2) * L.h[1];
                const double dx = xa - p.x;
                const double dy = y1 - p.y;
                const double ex = xa2 - p.x;
                const double ey = y2 - p.y;
                const double len = std::hypot(dx, dy);
                if (len > 1e-12 && std::fabs(dx * ey - dy * ex) / len > flatTol) return false;
            }
        }
        a = {p.x, p.y, 0.0};
        b = {xa, L.origin.y + static_cast<double>(jd) * L.h[1], 0.0};
        return true;
    }
    if (axis == 1) { // Y 边:壁线 y(x),相邻射线的 X 索引
        const int i = static_cast<int>(std::lround((p.x - L.origin.x) / L.h[0]));
        const int id = i + sign;
        const DexelGrid& g = m.yGrid; // u=X,v=Z
        if (id < 0 || id >= L.count[0] || id >= g.uCount || k < 0 || k >= g.vCount) return false;
        double ya = 0.0;
        if (!nearestEndpoint(g.ray(id, k), p.y, 2.0 * L.h[1], ya)) return false;
        const int id2 = id + sign;
        if (id2 >= 0 && id2 < L.count[0] && id2 < g.uCount) {
            double ya2 = 0.0;
            const double target = p.y + 2.0 * (ya - p.y);
            if (nearestEndpoint(g.ray(id2, k), target, 2.0 * L.h[1], ya2)) {
                const double x1 = L.origin.x + static_cast<double>(id) * L.h[0];
                const double x2 = L.origin.x + static_cast<double>(id2) * L.h[0];
                const double dx = x1 - p.x;
                const double dy = ya - p.y;
                const double ex = x2 - p.x;
                const double ey = ya2 - p.y;
                const double len = std::hypot(dx, dy);
                if (len > 1e-12 && std::fabs(dx * ey - dy * ex) / len > flatTol) return false;
            }
        }
        a = {p.x, p.y, 0.0};
        b = {L.origin.x + static_cast<double>(id) * L.h[0], ya, 0.0};
        return true;
    }
    return false;
}

WallCorner findWallCorner(const TriDexelModel& m, const Lattice& L, int axisA, const Vec3& pA,
                          int axisB, const Vec3& pB, double maxDist) {
    std::vector<std::pair<Vec3, Vec3>> linesA;
    std::vector<std::pair<Vec3, Vec3>> linesB;
    for (int s : {-1, 1}) {
        Vec3 a;
        Vec3 b;
        if (wallLineCandidate(m, L, axisA, pA, s, a, b)) linesA.emplace_back(a, b);
        if (wallLineCandidate(m, L, axisB, pB, s, a, b)) linesB.emplace_back(a, b);
    }
    WallCorner out;
    for (const auto& la : linesA) {
        const Vec3 d1 = la.second - la.first;
        if (d1.lengthSq() <= 1e-18) continue;
        for (const auto& lb : linesB) {
            const Vec3 d2 = lb.second - lb.first;
            if (d2.lengthSq() <= 1e-18) continue;
            const double cross = d1.x * d2.y - d1.y * d2.x;
            const double len1 = d1.length();
            const double len2 = d2.length();
            if (std::fabs(cross) <= 1e-12 * std::max(1.0, len1 * len2)) continue;
            // 两段壁线的夹角必须足够大才是尖角;圆弧/圆柱上相邻 X/Y 采样点的切向
            // 夹角很小(≈cell/R),求交只是把光滑曲面折成小面片,必须拒绝。
            if (std::fabs(cross) < 0.7 * len1 * len2) continue;
            const double t =
                ((lb.first.x - la.first.x) * d2.y - (lb.first.y - la.first.y) * d2.x) / cross;
            const double x = la.first.x + t * d1.x;
            const double y = la.first.y + t * d1.y;
            if (std::hypot(x - pA.x, y - pA.y) > maxDist) continue;
            if (std::hypot(x - pB.x, y - pB.y) > maxDist) continue;
            if (std::hypot(x - pA.x, y - pA.y) <= 1e-9) continue;
            if (std::hypot(x - pB.x, y - pB.y) <= 1e-9) continue;
            out.valid = true;
            out.x = x;
            out.y = y;
            return out;
        }
    }
    return out;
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
    const double snapEps = tol_.intervalMergeEpsilon;
    const double weldEps = tol_.vertexWeldEpsilon;
    const double degArea = tol_.degenerateTriangleArea;

    std::unordered_map<EdgeKey, EdgeNodeList, EdgeKeyHash> edgeCache;
    auto edgeNodes = [&](const EdgeKey& e) -> const EdgeNodeList& {
        const auto it = edgeCache.find(e);
        if (it != edgeCache.end()) return it->second;
        EdgeNodeList list = collectEdgeNodes(model, L, e, nodeEps, snapEps);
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
                            const bool o =
                                occupiedAt(model, L, ci + di, cj + dj, ck + dk, snapEps);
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

                    // 尖角恢复:相邻的 X/Y 竖壁交点之间插入两壁线的交点(§8.1)。
                    // 竖壁环中两个 z 层的尖角点组成一条竖直棱,作为强制对角线传入
                    // 三角剖分,保证折角两侧共享同一条内部边。
                    std::vector<Vec3> loopPos;
                    std::vector<std::pair<int, Vec3>> cornerPts; // (loopPos 下标, 位置)
                    loopPos.reserve(loop.size() + 4);
                    const double cornerMaxDist = 1.5 * std::max({L.h[0], L.h[1], L.h[2]});
                    for (std::size_t li = 0; li < loop.size(); ++li) {
                        const auto& na = nodes[static_cast<std::size_t>(loop[li])];
                        const auto& nb =
                            nodes[static_cast<std::size_t>(loop[(li + 1) % loop.size()])];
                        loopPos.push_back(na.pos);
                        if (na.key.axis > 1 || nb.key.axis > 1 || na.key.axis == nb.key.axis)
                            continue;
                        const WallCorner c =
                            findWallCorner(model, L, na.key.axis, na.pos, nb.key.axis, nb.pos,
                                           cornerMaxDist);
                        if (!c.valid) continue;
                        cornerPts.emplace_back(static_cast<int>(loopPos.size()),
                                               Vec3{c.x, c.y, na.pos.z});
                        loopPos.push_back({c.x, c.y, na.pos.z});
                        if (std::fabs(nb.pos.z - na.pos.z) > nodeEps) {
                            cornerPts.emplace_back(static_cast<int>(loopPos.size()),
                                                   Vec3{c.x, c.y, nb.pos.z});
                            loopPos.push_back({c.x, c.y, nb.pos.z});
                        }
                    }
                    // 同一 (x,y) 尖角在不同 z 层的点连成竖直棱,作为强制对角线。
                    std::vector<std::pair<int, int>> forced;
                    for (std::size_t i = 0; i < cornerPts.size(); ++i) {
                        for (std::size_t j = i + 1; j < cornerPts.size(); ++j) {
                            const Vec3& a = cornerPts[i].second;
                            const Vec3& b = cornerPts[j].second;
                            if (std::hypot(a.x - b.x, a.y - b.y) > weldEps) continue;
                            if (std::fabs(a.z - b.z) <= nodeEps) continue;
                            forced.emplace_back(cornerPts[i].first, cornerPts[j].first);
                        }
                    }

                    // 去掉重合相邻点(尖角处不同 edge key 落在同一 lattice 节点),
                    // 同时把强制对角线索引映射到 clean 环上。
                    std::vector<Vec3> clean;
                    std::vector<int> remap(loopPos.size(), -1);
                    for (std::size_t i = 0; i < loopPos.size(); ++i) {
                        const Vec3& p = loopPos[i];
                        if (!clean.empty() && (p - clean.back()).lengthSq() <= weldEps * weldEps) {
                            remap[i] = static_cast<int>(clean.size()) - 1;
                            continue;
                        }
                        clean.push_back(p);
                        remap[i] = static_cast<int>(clean.size()) - 1;
                    }
                    if (clean.size() > 1u &&
                        (clean.front() - clean.back()).lengthSq() <= weldEps * weldEps) {
                        const int removed = static_cast<int>(clean.size()) - 1;
                        clean.pop_back();
                        for (int& r : remap)
                            if (r == removed) r = 0;
                    }
                    if (clean.size() < 3u) continue; // 退化环

                    std::vector<std::pair<int, int>> forcedClean;
                    for (const auto& f : forced) {
                        if (f.first < 0 || f.second < 0 ||
                            f.first >= static_cast<int>(remap.size()) ||
                            f.second >= static_cast<int>(remap.size()))
                            continue;
                        const int u = remap[static_cast<std::size_t>(f.first)];
                        const int v = remap[static_cast<std::size_t>(f.second)];
                        if (u >= 0 && v >= 0 && u != v) forcedClean.emplace_back(u, v);
                    }


                    std::vector<std::array<int, 3>> triIdx;
                    if (!triangulateLoop(clean, forcedClean, triIdx)) {
                        cellTriFailed = true;
                        break;
                    }
                    splitTJunctions(clean, triIdx, weldEps);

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
