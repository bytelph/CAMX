#include "Sim/Surface/unified_boundary_surface.h"

#include "Sim/Surface/dexel_surface_reconstructor.h"
#include "Sim/Sweep/dexel_projection.h"
#include "Sim/Stock/stock_surface_index.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <unordered_set>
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
        bool dup = false;
        for (double t : picked) {
            if (std::fabs(t - c.t) <= tEps) {
                dup = true;
                break;
            }
        }
        if (!dup) picked.push_back(c.t);
    }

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
    // 同一单元边上出现多个同侧交点,通常来自布尔/扫掠残留的亚网格薄片(5 轴近水平
    // 切削时常见)。取最靠近占用角的一端作为主表面交线:下角占用取最小 End,下角
    // 空气取最大 Begin。直接标记歧义会跳过整个边界单元 → 显示为针孔/漏洞。
    double chosen = picked.front();
    for (double t : picked) {
        chosen = occLo ? std::min(chosen, t) : std::max(chosen, t);
    }
    out.ts = {chosen};
    return out;
}

Vec3 edgePoint(const Lattice& L, const EdgeKey& e, double t) {
    Vec3 p = latticePoint(L, e.i, e.j, e.k);
    addComp(p, e.axis, t * L.h[e.axis]);
    return p;
}

// 由同一方向 Dexel 网格相邻射线的同侧端点估计边界节点处的局部表面法向。
// Dexel 不存储法向；用局部深度场有限差分 + 8 邻域内点投票，避免锐边另一侧
// 的射线污染平面拟合。
struct NodeNormal {
    bool valid = false;
    Vec3 n{0.0, 0.0, 0.0};
};

NodeNormal estimateNodeNormal(const TriDexelModel& m, const Lattice& L, const EdgeKey& e,
                              const Vec3& p) {
    NodeNormal out;
    const int a = e.axis;
    const AxisProjection pr = axisProjection(static_cast<DexelAxis>(a));
    const int uAxis = pr.uAxis;
    const int vAxis = pr.vAxis;
    int u = 0;
    int v = 0;
    rayIndexForEdge(e, u, v);
    const DexelGrid& g = gridOfAxis(m, a);
    if (u < 0 || v < 0 || u >= g.uCount || v >= g.vCount) return out;

    const double pc = compOf(p, a);
    double dc = 0.0;
    bool sideBegin = false;
    bool foundCenter = false;
    double bestCenter = 1e300;
    for (const DexelInterval& iv : g.ray(u, v)) {
        const double cands[2] = {iv.begin, iv.end};
        for (int s = 0; s < 2; ++s) {
            const double dd = std::fabs(cands[s] - pc);
            if (dd < bestCenter) {
                bestCenter = dd;
                dc = cands[s];
                sideBegin = (s == 0);
                foundCenter = true;
            }
        }
    }
    if (!foundCenter || bestCenter > 0.25 * L.h[a]) return out;

    auto endpointAt = [&](int du, int dv, double& dOut) -> bool {
        const int uu = u + du;
        const int vv = v + dv;
        if (uu < 0 || vv < 0 || uu >= g.uCount || vv >= g.vCount) return false;
        bool found = false;
        double best = 1e300;
        for (const DexelInterval& iv : g.ray(uu, vv)) {
            const double cand = sideBegin ? iv.begin : iv.end;
            const double dd = std::fabs(cand - dc);
            if (dd < best) {
                best = dd;
                dOut = cand;
                found = true;
            }
        }
        return found;
    };

    double dGrid[3][3];
    bool okGrid[3][3];
    for (int dv = -1; dv <= 1; ++dv)
        for (int du = -1; du <= 1; ++du) {
            double d = 0.0;
            okGrid[dv + 1][du + 1] =
                (du == 0 && dv == 0) ? true : endpointAt(du, dv, d);
            if (du == 0 && dv == 0) d = dc;
            if (okGrid[dv + 1][du + 1]) dGrid[dv + 1][du + 1] = d;
        }

    const double duStep = g.du > 0.0 ? g.du : L.h[uAxis];
    const double dvStep = g.dv > 0.0 ? g.dv : L.h[vAxis];
    // 局部二次曲面拟合（同时覆盖严格平面与球头/圆弧等连续曲面）：
    // Δd = a·u + b·v + c·u² + e·uv + f·v²（u/v 以格距为单位），取中心处切平面
    // 法向；跨锐边邻域按残差修剪，剩余不足 6 点或残差过大则放弃。
    struct QPoint {
        double u;
        double v;
        double z;
    };
    std::vector<QPoint> pts;
    for (int dv = -1; dv <= 1; ++dv)
        for (int du = -1; du <= 1; ++du) {
            if (du == 0 && dv == 0) continue;
            if (!okGrid[dv + 1][du + 1]) continue;
            pts.push_back({static_cast<double>(du), static_cast<double>(dv),
                           dGrid[dv + 1][du + 1] - dc});
        }
    if (pts.size() >= 6) {
        auto fitQuadratic = [](const std::vector<QPoint>& p, double coeff[5]) -> bool {
            double m[5][6] = {};
            for (const QPoint& q : p) {
                const double u = q.u;
                const double v = q.v;
                const double basis[5] = {u, v, u * u, u * v, v * v};
                for (int r = 0; r < 5; ++r) {
                    for (int c = 0; c < 5; ++c) m[r][c] += basis[r] * basis[c];
                    m[r][5] += basis[r] * q.z;
                }
            }
            // 5x5 高斯消元（列主元）。
            for (int col = 0; col < 5; ++col) {
                int pivot = col;
                for (int r = col + 1; r < 5; ++r)
                    if (std::fabs(m[r][col]) > std::fabs(m[pivot][col])) pivot = r;
                if (std::fabs(m[pivot][col]) <= 1e-12) return false;
                if (pivot != col)
                    for (int c = col; c < 6; ++c) std::swap(m[col][c], m[pivot][c]);
                const double inv = 1.0 / m[col][col];
                for (int c = col; c < 6; ++c) m[col][c] *= inv;
                for (int r = 0; r < 5; ++r) {
                    if (r == col) continue;
                    const double f = m[r][col];
                    if (f == 0.0) continue;
                    for (int c = col; c < 6; ++c) m[r][c] -= f * m[col][c];
                }
            }
            for (int r = 0; r < 5; ++r) coeff[r] = m[r][5];
            return true;
        };
        auto evalResidual = [](const QPoint& q, const double c[5]) {
            return std::fabs(c[0] * q.u + c[1] * q.v + c[2] * q.u * q.u +
                             c[3] * q.u * q.v + c[4] * q.v * q.v - q.z);
        };
        const double quadTol = std::max(0.02 * L.h[a], 1e-6);
        std::vector<QPoint> work = pts;
        bool ok = false;
        double coeff[5] = {};
        while (work.size() >= 6) {
            if (!fitQuadratic(work, coeff)) return out;
            double worst = -1.0;
            std::size_t worstIdx = 0;
            for (std::size_t i = 0; i < work.size(); ++i) {
                const double r = evalResidual(work[i], coeff);
                if (r > worst) {
                    worst = r;
                    worstIdx = i;
                }
            }
            if (worst <= quadTol) {
                ok = true;
                break;
            }
            if (work.size() == 6) return out;
            work.erase(work.begin() + static_cast<std::ptrdiff_t>(worstIdx));
        }
        if (!ok) return out;
        Vec3 n{0.0, 0.0, 0.0};
        n[a] = 1.0;
        n[uAxis] = -(coeff[0] / duStep);
        n[vAxis] = -(coeff[1] / dvStep);
        const double nl = n.length();
        if (!(nl > 1e-12)) return out;
        out.valid = true;
        out.n = n * (1.0 / nl);
        return out;
    }
    return out;
}

// 边界环相邻节点 A/B 法向差异明显时，用“过 A 的法向平面 + 过 B 的法向平面 +
// 该边所在 cell 面”三面求交，把交点插入边界环（Normal Refinement §8.1），
// 恢复锐棱/尖角并消除 sharp edge 在 lattice 单元内的阶梯状倒角。
bool refineCreasePoint(const Vec3& pA, const Vec3& nA, const Vec3& pB, const Vec3& nB,
                       int faceAxis, double faceCoord, const Vec3& cellMin,
                       const Vec3& cellMax, double eps, Vec3& out, int* reject = nullptr) {
    Vec3 eFace{0.0, 0.0, 0.0};
    eFace[faceAxis] = 1.0;
    const double det = nA.dot(nB.cross(eFace));
    if (std::fabs(det) < 0.05) {
        if (reject) *reject = 1;
        return false;
    }
    const double d1 = nA.dot(pA);
    const double d2 = nB.dot(pB);
    const double d3 = faceCoord;
    const Vec3 x =
        (nB.cross(eFace) * d1 + eFace.cross(nA) * d2 + nA.cross(nB) * d3) *
        (1.0 / det);
    Vec3 q = x;
    q[faceAxis] = faceCoord;
    for (int a = 0; a < 3; ++a) {
        if (a == faceAxis) continue;
        if (q[a] < cellMin[a] - eps || q[a] > cellMax[a] + eps) {
            if (reject) *reject = 2;
            return false;
        }
    }
    const Vec3 ab = pB - pA;
    const double l2 = ab.lengthSq();
    if (l2 <= eps * eps) {
        if (reject) *reject = 3;
        return false;
    }
    const double t = std::clamp((q - pA).dot(ab) / l2, 0.0, 1.0);
    const Vec3 closest = pA + ab * t;
    if ((q - closest).length() <= eps) {
        if (reject) *reject = 4;
        return false;
    }
    if ((q - pA).length() <= eps || (q - pB).length() <= eps) {
        if (reject) *reject = 5;
        return false;
    }
    out = q;
    return true;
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

    auto tryProjection = [&](const std::vector<P2>& p2) -> bool {
        double area2 = 0.0;
        for (int i = 0; i < n; ++i) {
            const P2& a = p2[static_cast<std::size_t>(poly[static_cast<std::size_t>(i)])];
            const P2& b =
                p2[static_cast<std::size_t>(poly[static_cast<std::size_t>((i + 1) % n)])];
            area2 += a.x * b.y - a.y * b.x;
        }
        if (std::fabs(area2) <= 1e-18) return false;

        std::vector<int> work = poly;
        if (area2 < 0.0) std::reverse(work.begin(), work.end());

        std::vector<std::array<int, 3>> attemptTris;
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
            if (!clipped) return false;
        }
        if (work.size() != 3u) return false;
        attemptTris.push_back({work[0], work[1], work[2]});
        tris.insert(tris.end(), attemptTris.begin(), attemptTris.end());
        return true;
    };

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
        if (tryProjection(p2)) return true;
        // 该投影失败:尝试下一个投影轴。
    }
    // 三个坐标轴投影都失败时(如竖壁条带含重复投影点/共线退化)，再投影到
    // Newell 法向平面重试，避免整格被跳过留下漏洞。
    {
        const double nl = normal.length();
        if (nl > 1e-18) {
            const Vec3 N = normal * (1.0 / nl);
            const Vec3 ref = std::fabs(N.x) < 0.9 ? Vec3{1.0, 0.0, 0.0}
                                                  : Vec3{0.0, 1.0, 0.0};
            Vec3 U = N.cross(ref);
            const double ul = U.length();
            if (ul > 1e-12) {
                U = U * (1.0 / ul);
                const Vec3 V = N.cross(U);
                std::vector<P2> p2(loop.size());
                for (int idx : poly) {
                    const Vec3& p = loop[static_cast<std::size_t>(idx)];
                    p2[static_cast<std::size_t>(idx)] = {p.dot(U), p.dot(V)};
                }
                if (tryProjection(p2)) return true;
            }
        }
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

// Collapse independent interior stars only. Keep all boundary samples and
// reject folds, links shared outside the star and changes across a crease.
void reducePlanarStars(const std::vector<Vec3>& p, std::vector<std::array<std::uint32_t, 3>>& faces,
                       double h, const Aabb* clip) {
    using Id = std::uint32_t;
    std::vector<std::vector<Id>> incident(p.size());
    for (Id f = 0; f < faces.size(); ++f)
        for (Id i : faces[f])
            incident[i].push_back(f);
    std::vector<char> locked(p.size());
    std::vector<Id> ring;
    for (Id i = 0; i < p.size(); ++i) {
        if (locked[i] || incident[i].size() < 4 || incident[i].size() > 12) continue;
        // ChunkMeshBuilder clips one grid step inside the reconstruction box.
        if (clip && (!clip->contains(p[i] - Vec3{2.01 * h, 2.01 * h, 2.01 * h}) ||
                     !clip->contains(p[i] + Vec3{2.01 * h, 2.01 * h, 2.01 * h})))
            continue;
        ring.clear();
        bool valid = true;
        for (Id f : incident[i]) {
            const auto& t = faces[f];
            for (Id j : t) {
                if (j == i) continue;
                if (locked[j]) valid = false;
                ring.push_back(j);
            }
        }
        if (!valid || ring.size() != incident[i].size() * 2) continue;
        std::sort(ring.begin(), ring.end());
        for (size_t k = 0; k < ring.size(); k += 2)
            if (ring[k] != ring[k + 1] || (k && ring[k] == ring[k - 1])) valid = false;
        if (!valid) continue;
        Id dst = *std::min_element(ring.begin(), ring.end(), [&](Id a, Id b) {
            return (p[a] - p[i]).lengthSq() < (p[b] - p[i]).lengthSq();
        });
        // Only the two triangles removed by this collapse may share links.
        std::array<Id, 2> opposite{};
        int common = 0;
        for (Id f : incident[dst]) {
            const auto& t = faces[f];
            if (std::find(t.begin(), t.end(), i) == t.end()) continue;
            for (Id j : t)
                if (j != i && j != dst && common < 2) opposite[common++] = j;
        }
        if (common != 2 || opposite[0] == opposite[1]) continue;
        for (Id f : incident[dst])
            for (Id j : faces[f])
                if (j != dst && j != opposite[0] && j != opposite[1] &&
                    std::binary_search(ring.begin(), ring.end(), j))
                    valid = false;
        if (!valid) continue;
        Vec3 ref{};
        for (Id f : incident[i]) {
            const auto& t = faces[f];
            int k = t[0] == i ? 0 : t[1] == i ? 1 : 2;
            Id a = t[(k + 1) % 3], b = t[(k + 2) % 3];
            Vec3 n = (p[a] - p[i]).cross(p[b] - p[i]);
            double len = n.length();
            if (len <= 1e-14) {
                valid = false;
                break;
            }
            n = n / len;
            if (ref.lengthSq() == 0) ref = n;
            if (std::fabs(n.dot(ref)) < 0.98 || std::fabs(n.dot(p[dst] - p[i])) > 0.004 * h) {
                valid = false;
                break;
            }
            if (a == dst || b == dst) continue;
            Vec3 u = p[a] - p[dst], v = p[b] - p[dst];
            double area = u.cross(v).dot(n);
            if (area < 0.08 * std::max({u.lengthSq(), v.lengthSq(), (u - v).lengthSq()})) {
                valid = false;
                break;
            }
        }
        if (!valid) continue;
        for (Id j : ring)
            locked[j] = true;
        for (Id f : incident[i])
            for (Id& j : faces[f])
                if (j == i) j = dst;
    }
    faces.erase(
        std::remove_if(faces.begin(), faces.end(),
                       [](const auto& t) { return t[0] == t[1] || t[1] == t[2] || t[0] == t[2]; }),
        faces.end());
}

SurfaceMesh finalizeMesh(const std::vector<Vec3>& positions,
                         const std::vector<std::array<std::uint32_t, 3>>& triangles,
                         const Aabb* clip, double weldEps, double degArea, double previewStep) {
    SurfaceMesh mesh;
    using Key = std::tuple<long long, long long, long long>;
    // 焊接编号仅由输入顺序决定，不遍历哈希表。
    struct TripleHash {
        std::size_t operator()(const Key& k) const noexcept {
            const auto [x, y, z] = k;
            const auto h = (x * 73856093ULL) ^ (y * 19349663ULL) ^ (z * 83492791ULL);
            return h ^ (h >> 23);
        }
        std::size_t operator()(const std::array<std::uint32_t, 3>& k) const noexcept {
            return (k[0] * 73856093ULL) ^ (k[1] * 19349663ULL) ^ (k[2] * 83492791ULL);
        }
    };
    std::unordered_map<Key, std::uint32_t, TripleHash> lut;
    lut.reserve(triangles.size());
    mesh.positions.reserve(triangles.size());

    auto addVertex = [&](const Vec3& p) -> std::uint32_t {
        const Key k = {static_cast<long long>(std::llround(p.x / weldEps)),
                       static_cast<long long>(std::llround(p.y / weldEps)),
                       static_cast<long long>(std::llround(p.z / weldEps))};
        const std::uint32_t idx = static_cast<std::uint32_t>(mesh.positions.size());
        const auto [it, inserted] = lut.try_emplace(k, idx);
        if (!inserted) return it->second;
        mesh.positions.push_back(p);
        return idx;
    };

    std::vector<std::array<std::uint32_t, 3>> remapped;
    remapped.reserve(triangles.size());
    std::unordered_set<std::array<std::uint32_t, 3>, TripleHash> seen;
    seen.reserve(triangles.size());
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

    if (previewStep > 0.0) {
        for (int pass = 0; pass < 2; ++pass) {
            const auto before = remapped.size();
            reducePlanarStars(mesh.positions, remapped, previewStep, clip);
            if (before == remapped.size()) break;
        }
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
                                         UnifiedBoundaryStats* statsOut,
                                         const Aabb* stockBounds, bool recoverFeatures,
                                         bool machinePreview, BoundaryCellCache* cache,
                                         const StockSurfaceIndex* reference) const {
    out = {};
    UnifiedBoundaryStats stats;

    Lattice L;
    std::string err;
    if (!deriveLattice(model, tol_.vertexWeldEpsilon, L, err)) {
        out.warnings.push_back(err);
        if (statsOut != nullptr) *statsOut = stats;
        return false;
    }
    Aabb stockExtent;
    if (stockBounds != nullptr && !stockBounds->empty()) {
        stockExtent = *stockBounds;
    } else {
        stockExtent.min = L.origin;
        stockExtent.max = {L.origin.x + static_cast<double>(L.count[0] - 1) * L.h[0],
                           L.origin.y + static_cast<double>(L.count[1] - 1) * L.h[1],
                           L.origin.z + static_cast<double>(L.count[2] - 1) * L.h[2]};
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
    std::unordered_map<EdgeKey, NodeNormal, EdgeKeyHash> normalCache;
    auto nodeNormalOf = [&](const EdgeKey& key, const Vec3& p) -> const NodeNormal& {
        const auto it = normalCache.find(key);
        if (it != normalCache.end()) return it->second;
        NodeNormal nn = estimateNodeNormal(model, L, key, p);
        if (nn.valid)
            ++stats.normalValidNodes;
        else
            ++stats.normalInvalidNodes;
        return normalCache.emplace(key, nn).first->second;
    };
    // 一个竖直格面上的 Z 交点与水平交点确定唯一的壁面折点。
    // 规则仅依赖共享面上的射线，两侧单元（包括不同块）采用相同判据。
    struct WallHit { EdgeKey wall; Vec3 point; };
    std::unordered_multimap<EdgeKey, WallHit, EdgeKeyHash> wallHits;
    auto sharedCorner = [&](const auto& z, const auto& w, Vec3& p) {
        if (z.t <= 1e-5 || z.t >= 1.0 - 1e-5 || w.t <= 1e-5 || w.t >= 1.0 - 1e-5)
            return false;
        const auto range = wallHits.equal_range(z.key);
        for (auto it = range.first; it != range.second; ++it) {
            if (it->second.wall == w.key) {
                p = it->second.point;
                return true;
            }
        }
        int u, v;
        rayIndexForEdge(w.key, u, v);
        const auto& g = gridOfAxis(model, w.key.axis);
        const bool floor = w.pos.z > z.pos.z;
        const int next = v + (floor ? 1 : -1);
        if (!g.inRange(u, next)) return false;
        double match;
        if (!nearestEndpoint(g.ray(u, next), w.pos[w.key.axis], weldEps, match))
            return false;
        // 原始立壁不作为切削壁。槽底需有相邻等高端点佐证。
        if (reference->onSurface(w.pos, Vec3{})) return false;
        p = {w.pos.x, w.pos.y, z.pos.z};
        if (floor) {
            bool flat = false;
            for (int d : {-1, 1}) {
                const int i = z.key.i + (w.key.axis == 0 ? d : 0);
                const int j = z.key.j + (w.key.axis == 1 ? d : 0);
                if (!model.zGrid.inRange(i, j)) continue;
                for (const auto& iv : model.zGrid.ray(i, j))
                    if (std::abs(iv.end - p.z) <= weldEps) flat = true;
            }
            if (!flat) return false;
        } else {
            if (!reference->onSurface(z.pos, Vec3{0, 0, 1})) return false;
            double hit;
            if (!reference->verticalHit(p, w.pos.z + 4 * weldEps,
                                        w.pos.z + L.h[2] - 4 * weldEps, hit)) return false;
            p.z = hit;
        }
        wallHits.emplace(z.key, WallHit{w.key, p});
        return true;
    };
    struct BoundarySegment {
        int a = -1;
        int b = -1;
        int faceAxis = 0;
        double faceCoord = 0.0;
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

    // 缓存焊接前、按原遍历顺序生成的单元三角形。整块的焊接和裁剪仍统一执行。
    // 带诊断的调用需要完整统计，机器预览另有特征修复规则。
    if (statsOut || machinePreview || (!recoverFeatures && !reference)) cache = nullptr;
    BoundaryCellCache next;
    std::vector<unsigned char> dirty[3];
    bool reuse = false;
    std::size_t cursor = 0;
    if (cache) {
        next.layout = {nodeEps, weldEps, degArea};
        for (int a = 0; a < 3; ++a) {
            next.layout.insert(next.layout.end(), {L.origin[a], L.h[a], double(L.count[a]),
                double(c0[a]), double(c1[a]), stockExtent.min[a], stockExtent.max[a]});
        }
        reuse = next.layout == cache->layout && !cache->cells.empty();
        if (reuse) {
            outPositions.reserve(cache->positions.size());
            outTriangles.reserve(cache->positions.size() / 3);
            next.cells.reserve(cache->cells.size());
        }
        for (int a = 0; a < 3; ++a) {
            const auto& g = gridOfAxis(model, a);
            const int width = g.uCount + 1;
            if (reuse) dirty[a].resize(width * (g.vCount + 1));
            for (int v = 0; v < g.vCount; ++v) {
                for (int u = 0; u < g.uCount; ++u) {
                    const auto& ray = g.ray(u, v);
                    const auto n = next.ends.size();
                    next.intervals.insert(next.intervals.end(), ray.begin(), ray.end());
                    next.ends.push_back(next.intervals.size());
                    if (!reuse) continue;
                    const auto first = n ? cache->ends[n - 1] : 0;
                    if (cache->ends[n] - first == ray.size() &&
                        std::equal(ray.begin(), ray.end(), cache->intervals.begin() + first,
                            [](const auto& x, const auto& y) {
                                return x.begin == y.begin && x.end == y.end;
                            })) continue;
                    // 投影坐标偏移 1（空气单元从 -1 开始）。两个角点及两侧
                    // 各两根射线覆盖法向、凸角修复和直壁拟合。沿深度整列失效。
                    for (int y = std::max(0, v - 2); y <= std::min(g.vCount, v + 3); ++y)
                        std::fill(dirty[a].begin() + y * width + std::max(0, u - 2),
                                  dirty[a].begin() + y * width + std::min(width, u + 4), 1);
                }
            }
        }
    }

    // 相邻单元共用格点。沿 X 滚动复用两层 YZ 占用值，保持单元和顶点遍历顺序。
    const std::size_t stride = std::max(0, c1[2] - c0[2] + 2);
    const auto planeSize = stride * std::max(0, c1[1] - c0[1] + 2);
    std::vector<unsigned char> planes[2];
    auto fillPlane = [&](int x, std::vector<unsigned char>& plane) {
        plane.resize(planeSize);
        std::size_t n = 0;
        for (int y = c0[1]; y <= c1[1] + 1; ++y)
            for (int z = c0[2]; z <= c1[2] + 1; ++z)
                plane[n++] = occupiedAt(model, L, x, y, z, snapEps);
    };
    for (int ci = c0[0]; ci <= c1[0]; ++ci) {
        if (ci == c0[0]) fillPlane(ci, planes[0]);
        else planes[0].swap(planes[1]);
        fillPlane(ci + 1, planes[1]);
        for (int cj = c0[1]; cj <= c1[1]; ++cj) {
            for (int ck = c0[2]; ck <= c1[2]; ++ck) {
                ++stats.candidateCells;

                bool occ[8];
                int occCount = 0;
                for (int dk = 0; dk < 2; ++dk) {
                    for (int dj = 0; dj < 2; ++dj) {
                        for (int di = 0; di < 2; ++di) {
                            const auto index = (cj - c0[1] + dj) * stride + (ck - c0[2] + dk);
                            const bool o = planes[di][index] != 0;
                            occ[static_cast<std::size_t>(cellCornerIndex(di, dj, dk))] = o;
                            occCount += o ? 1 : 0;
                        }
                    }
                }
                if (occCount == 0 || occCount == 8) continue; // 内部/外部单元
                ++stats.boundaryCells;
                if (reuse) {
                    const auto id = stats.candidateCells;
                    while (cursor < cache->cells.size() && cache->cells[cursor].index < id)
                        ++cursor;
                    if (cursor < cache->cells.size() && cache->cells[cursor].index == id &&
                        !dirty[0][(ck + 1) * (L.count[1] + 1) + cj + 1] &&
                        !dirty[1][(ck + 1) * (L.count[0] + 1) + ci + 1] &&
                        !dirty[2][(cj + 1) * (L.count[0] + 1) + ci + 1]) {
                        const auto first = cursor ? cache->cells[cursor - 1].end : 0;
                        const auto end = cache->cells[cursor].end;
                        const auto base = static_cast<std::uint32_t>(outPositions.size());
                        outPositions.insert(outPositions.end(), cache->positions.begin() + first,
                                            cache->positions.begin() + end);
                        for (auto k = base; k < outPositions.size(); k += 3)
                            outTriangles.push_back({k, k + 1, k + 2});
                        next.cells.push_back({id, outPositions.size()});
                        ++next.reused;
                        continue;
                    }
                }
                const std::size_t posStart = outPositions.size();
                const std::size_t triStart = outTriangles.size();

                // 本单元用到的交点(按 EdgeKey 去重)。
                struct LocalNode {
                    EdgeKey key;
                    double t = 0.0;
                    Vec3 pos;
                };
                // 立方体只有 12 条边，每条有效边只取一个交点。
                std::array<LocalNode, 12> nodes;
                int nodeCount = 0;
                bool invalid = false;

                auto nodeForEdge = [&](const EdgeKey& key) -> int {
                    for (int i = 0; i < nodeCount; ++i)
                        if (nodes[i].key == key) return i;
                    const EdgeNodeList& list = edgeNodes(key);
                    if (list.ambiguous || list.ts.size() != 1u) return -1;
                    if (nodeCount == 12) return -1;
                    nodes[nodeCount] = {key, list.ts[0], edgePoint(L, key, list.ts[0])};
                    return nodeCount++;
                };

                std::vector<BoundarySegment> segments;

                // 6 个面:每个面按 4 条边收集交点,并按 2/4 交叉连接成边界线段。
                for (int faceAxis = 0; faceAxis < 3 && !invalid; ++faceAxis) {
                    const int axisB = (faceAxis + 1) % 3;
                    const int axisC = (faceAxis + 2) % 3;
                    for (int side = 0; side <= 1 && !invalid; ++side) {
                        const int faceBase =
                            (faceAxis == 0 ? ci : (faceAxis == 1 ? cj : ck)) + side;
                        const double faceCoord =
                            compOf(L.origin, faceAxis) +
                            static_cast<double>(faceBase) * L.h[faceAxis];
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
                                ++stats.invalidMissingNode;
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
                            segments.push_back({a, b, faceAxis, faceCoord});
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
                                    segments.push_back(
                                        {cross[eA], cross[eB], faceAxis, faceCoord});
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
                            ++stats.invalidCrossing;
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
                int adj[12][2];
                int degree[12]{};
                for (int s = 0; s < static_cast<int>(segments.size()); ++s) {
                    const auto& seg = segments[static_cast<std::size_t>(s)];
                    if (seg.a < 0 || seg.b < 0 || seg.a == seg.b) {
                        invalid = true;
                        break;
                    }
                    if (degree[seg.a] == 2 || degree[seg.b] == 2) {
                        ++stats.invalidDegree;
                        invalid = true;
                        break;
                    }
                    adj[seg.a][degree[seg.a]++] = s;
                    adj[seg.b][degree[seg.b]++] = s;
                }
                if (!invalid) {
                    for (int i = 0; i < nodeCount; ++i) {
                        if (degree[i] != 2) {
                            ++stats.invalidDegree;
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
                    std::vector<int> loopSegs;
                    int cur = start;
                    int prevSeg = -1;
                    bool closed = false;
                    for (int guard = 0; guard <= static_cast<int>(segments.size()) + 1; ++guard) {
                        const auto& a = adj[static_cast<std::size_t>(cur)];
                        const int seg = (a[0] != prevSeg) ? a[0] : a[1];
                        if (usedSegment[static_cast<std::size_t>(seg)]) break;
                        usedSegment[static_cast<std::size_t>(seg)] = 1;
                        loop.push_back(cur);
                        loopSegs.push_back(seg);
                        visitedNode[static_cast<std::size_t>(cur)] = 1;
                        const auto& sd = segments[static_cast<std::size_t>(seg)];
                        cur = (sd.a == cur) ? sd.b : sd.a;
                        prevSeg = seg;
                        if (cur == start) {
                            closed = true;
                            break;
                        }
                    }
                    if (!closed || loop.size() < 3u) {
                        // 退化细条(如恰好落在 lattice 节点上的尖角)不产生面,不计失败。
                        if (!closed) {
                            ++stats.invalidLoop;
                            cellTriFailed = true;
                        }
                        continue;
                    }
                    visitedNode[static_cast<std::size_t>(cur)] = 1;

                    // ---- 非 lattice 高度的水平底面与竖壁交界拆分 ----
                    // 当水平底面高度 z_f 落在 Z 网格平面之间时，底面交点位于竖直网格边
                    // (axis=2, 0<t<1)，而竖壁交点只能来自 Z 网格平面上的 X/Y 射线
                    // (axis=0/1)。直接连接两者会在 cell 内生成跨越 z_f 与壁面所在网格
                    // 平面的斜三角凸起面片。这里用显式几何规则重建：
                    //   - 竖壁节点 W 沿竖直方向延伸到水平底面 z_f 得到基点 Wb：
                    //     cell 顶面的壁(普通槽壁向上)向下延伸，cell 底面的壁(层铣台阶
                    //     壁向下)向上延伸；
                    //   - 同一 cell 的边界拆成水平底面多边形(含 Wb)与竖直壁面多边形
                    //     (Wb 与 W 之间的竖直棱)，两者共享 Wb 边，不新增/猜测拓扑；
                    //   - 只对「材质在下/空气在上」的水平底面节点、位于 cell 顶/底面
                    //     的 X/Y 壁节点生效；斜壁/曲面/多高度等情形由水平底面连续性
                    //     校验收敛回原统一边界环路径。不再按相邻 Z 层端点偏移硬拒绝
                    //     壁节点：实际扫掠采样在边界层可能有小偏移，硬拒绝会让相邻
                    //     cell 拆分不一致而产生漏洞。
                    bool splitHandled = false;
                    if (recoverFeatures) {
                        const Vec3 splitCellMin = latticePoint(L, ci, cj, ck);
                        const double zBottom = splitCellMin.z;
                        const double zTop = splitCellMin.z + L.h[2];
                        const double epsT = 1e-7;
                        const double zTol = std::max(weldEps * 10.0, 1e-6);
                        bool classifyOk = true;
                        bool haveFloor = false;
                        bool hasTopWall = false;
                        bool hasBottomWall = false;
                        double floorZ = 0.0;
                        std::vector<char> isWall(loop.size(), 0);
                        std::vector<char> isFloor(loop.size(), 0);
                        std::vector<char> wallPlane(loop.size(), 0); // 1=顶面, 2=底面
                        std::vector<Vec3> pos(loop.size());
                        for (std::size_t li = 0; li < loop.size(); ++li) {
                            if (!classifyOk) break;
                            const LocalNode& nd = nodes[static_cast<std::size_t>(loop[li])];
                            pos[li] = nd.pos;
                            if (nd.key.axis == 2) {
                                // 竖直网格边上的 lattice 角点节点(钳制/零长度端点)：
                                //  - 位于 cell 顶面且「下材质/上空气」是恰好落在网格平面
                                //    上的水平底面节点(如层铣旧底面 z=18)，按底面处理；
                                //  - 其它角点按该平面的竖壁角点处理，参与壁面拆分。
                                const bool atCorner = nd.t <= epsT || nd.t >= 1.0 - epsT;
                                if (atCorner && nd.key.k == ck) {
                                    const bool atBottom =
                                        std::fabs(nd.pos.z - zBottom) <= zTol;
                                    const bool atTop =
                                        std::fabs(nd.pos.z - zTop) <= zTol;
                                    const bool occLo = occupiedAt(model, L, nd.key.i,
                                                                  nd.key.j, nd.key.k,
                                                                  snapEps);
                                    const bool occHi = occupiedAt(model, L, nd.key.i,
                                                                  nd.key.j, nd.key.k + 1,
                                                                  snapEps);
                                    if (atTop && occLo && !occHi) {
                                        if (!haveFloor) {
                                            floorZ = nd.pos.z;
                                            haveFloor = true;
                                        } else if (std::fabs(nd.pos.z - floorZ) > zTol) {
                                            classifyOk = false;
                                            break;
                                        }
                                        isFloor[li] = 1;
                                        continue;
                                    }
                                    if (atBottom || atTop) {
                                        isWall[li] = 1;
                                        wallPlane[li] = static_cast<char>(atBottom ? 2 : 1);
                                        if (atBottom) hasBottomWall = true;
                                        else hasTopWall = true;
                                        continue;
                                    }
                                }
                                if (nd.key.k != ck || atCorner) {
                                    classifyOk = false;
                                    break;
                                }
                                const bool occLo = occupiedAt(model, L, nd.key.i, nd.key.j,
                                                              nd.key.k, snapEps);
                                const bool occHi = occupiedAt(model, L, nd.key.i, nd.key.j,
                                                              nd.key.k + 1, snapEps);
                                if (!(occLo && !occHi)) {
                                    classifyOk = false;
                                    break;
                                }
                                if (!haveFloor) {
                                    floorZ = nd.pos.z;
                                    haveFloor = true;
                                } else if (std::fabs(nd.pos.z - floorZ) > zTol) {
                                    classifyOk = false;
                                    break;
                                }
                                isFloor[li] = 1;
                            } else if (nd.key.axis <= 1) {
                                int direction = 0;
                                if (nd.key.k == ck + 1 &&
                                    std::fabs(nd.pos.z - zTop) <= zTol) {
                                    direction = 1;
                                } else if (nd.key.k == ck &&
                                           std::fabs(nd.pos.z - zBottom) <= zTol) {
                                    direction = -1;
                                }
                                if (direction == 0) {
                                    classifyOk = false;
                                    break;
                                }
                                isWall[li] = 1;
                                wallPlane[li] = static_cast<char>(direction > 0 ? 1 : 2);
                                if (direction > 0) hasTopWall = true;
                                else hasBottomWall = true;
                            } else {
                                classifyOk = false;
                                break;
                            }
                        }
                        // 纯底面环(无壁面节点)原路径已是水平平面，无需拆分。
                        if (!hasTopWall && !hasBottomWall) classifyOk = false;
                        // 水平底面校验：要求至少有一个相邻 Z 射线顶面端点与
                        // 当前底面同高，确保底面确为水平面而非孤立曲面采样点。
                        // 底面与 Z 网格平面重合(zTop)时允许 8 邻域；若相切薄条
                        // 没有任何采样列落在平台上(8 邻域也无同高采样)，记为弱
                        // 支撑，稍后由壁面竖直性校验决定能否拆分。
                        bool topFloorUnsupported = false;
                        if (classifyOk && haveFloor) {
                            const DexelGrid& gz = model.zGrid;
                            const double flatTol = std::max(1e-5, 1e-4 * L.h[2]);
                            const bool floorAtTop = std::fabs(floorZ - zTop) <= weldEps;
                            const int kNeighbor[8][2] = {{1, 0},  {-1, 0}, {0, 1}, {0, -1},
                                                         {1, 1},  {1, -1}, {-1, 1}, {-1, -1}};
                            const int neighborCount = floorAtTop ? 8 : 4;
                            for (std::size_t li = 0; li < loop.size() && classifyOk; ++li) {
                                if (!isFloor[li]) continue;
                                const LocalNode& nd =
                                    nodes[static_cast<std::size_t>(loop[li])];
                                const int fu = nd.key.i;
                                const int fv = nd.key.j;
                                if (fu < 0 || fv < 0 || fu >= gz.uCount ||
                                    fv >= gz.vCount) {
                                    classifyOk = false;
                                    break;
                                }
                                int sameCount = 0;
                                for (int ni = 0; ni < neighborCount; ++ni) {
                                    const int uu = fu + kNeighbor[ni][0];
                                    const int vv = fv + kNeighbor[ni][1];
                                    if (uu < 0 || vv < 0 || uu >= gz.uCount ||
                                        vv >= gz.vCount)
                                        continue;
                                    double top = -1e300;
                                    for (const DexelInterval& iv : gz.ray(uu, vv))
                                        top = std::max(top, iv.end);
                                    if (std::fabs(top - nd.pos.z) <= flatTol)
                                        ++sameCount;
                                }
                                if (sameCount == 0) {
                                    if (floorAtTop) {
                                        topFloorUnsupported = true;
                                    } else {
                                        classifyOk = false;
                                        break;
                                    }
                                }
                            }
                        }
                        // 确认壁面确为竖直壁：竖直壁的定向 Dexel 交点应在相邻 Z
                        // 平面同一坐标处延续(至少一侧)：壁从当前平面向上/向下延伸
                        // 时，相邻 Z 平面仍应在同一坐标处有交点；层铣台阶壁在
                        // 底面一侧被水平底面遮挡时由另一侧证实。球头刀等斜曲面壁
                        // 在相邻平面上的交点会横向漂移，不能按“竖直壁+水平底面”
                        // 拆分，否则会把连续曲面切成台阶并产生裂缝。
                        auto rayEndpointNear = [&](const LocalNode& nd, int planeV,
                                                   double coord) {
                            const DexelGrid& g = gridOfAxis(model, nd.key.axis);
                            int u = 0;
                            int v = 0;
                            rayIndexForEdge(nd.key, u, v);
                            if (u < 0 || planeV < 0 || u >= g.uCount ||
                                planeV >= g.vCount)
                                return false;
                            const double tol =
                                std::max(weldEps * 8.0, 0.05 * L.h[nd.key.axis]);
                            for (const DexelInterval& iv : g.ray(u, planeV)) {
                                if (std::fabs(iv.begin - coord) <= tol ||
                                    std::fabs(iv.end - coord) <= tol)
                                    return true;
                            }
                            return false;
                        };
                        bool wallsVertical = true;
                        for (std::size_t li = 0; li < loop.size() && wallsVertical; ++li) {
                            if (!isWall[li]) continue;
                            const LocalNode& nd = nodes[static_cast<std::size_t>(loop[li])];
                            const double coord = compOf(nd.pos, nd.key.axis);
                            if (!rayEndpointNear(nd, nd.key.k - 1, coord) &&
                                !rayEndpointNear(nd, nd.key.k + 1, coord)) {
                                wallsVertical = false;
                            }
                        }
                        if (classifyOk && topFloorUnsupported && !wallsVertical)
                            classifyOk = false;
                        // 旧底面恰落在 cell 顶面、且底面薄条完全位于 cell 内部
                        // (四个角点都不落在底面平台上)时，cell 内没有竖直网格边
                        // 穿越 z=zTop 的底面节点；但底面同时连接“cell 底面高度的
                        // 竖壁节点”和“cell 顶面高度的竖壁节点”(典型如层铣第二层
                        // 进刀圆柱壁与第一层槽壁相切处)。此时底面高度由拓扑确定
                        // 为 zTop：底部壁节点竖直投影到 zTop 与顶部壁节点构成水平
                        // 底面薄条，底部壁节点保持竖直壁面。
                        bool inferredTopFloor = false;
                        if (classifyOk && !haveFloor && hasTopWall && hasBottomWall &&
                            wallsVertical) {
                            floorZ = zTop;
                            haveFloor = true;
                            inferredTopFloor = true;
                        }
                        // 底面位于 cell 内部，或恰好落在 cell 顶面且为「底面壁在
                        // cell 底面」的层铣台阶(旧底面 z=zTop 与下方台阶壁相连)。
                        // 旧底面恰落在 cell 顶面时，cell 顶面的 X/Y 壁节点只是
                        // “向下延伸的层铣台阶壁”与底面外缘/相邻上方竖壁的交点
                        // (例如第二层进刀圆柱壁与第一层底面/槽外壁相切处)，它们
                        // 在 cell 内不形成有高度的壁面，应并入水平底面多边形；
                        // 因此不再要求 !hasTopWall。
                        const bool alignedTopFloor =
                            std::fabs(floorZ - zTop) <= weldEps && hasBottomWall;
                        if (classifyOk && haveFloor &&
                            floorZ > splitCellMin.z + weldEps &&
                            (floorZ < zTop - weldEps || alignedTopFloor)) {
                            std::size_t rot = 0;
                            while (rot < loop.size() && !isFloor[rot]) ++rot;
                            if (rot == loop.size()) {
                                // 底面薄条位于 cell 内部时环上没有底面节点；壁面
                                // 节点在环上首尾可能同属一段(同一平面)，需要从
                                // 平面发生变化的位置起算，保证首尾壁段能合并为
                                // 完整壁面多边形而不是被切成两段单节点退化段。
                                rot = 0;
                                for (std::size_t i = 0; i < loop.size(); ++i) {
                                    const std::size_t prev =
                                        (i + loop.size() - 1) % loop.size();
                                    if (wallPlane[i] != wallPlane[prev]) {
                                        rot = i;
                                        break;
                                    }
                                }
                            }
                            const auto cleanPoly = [&](std::vector<Vec3> p) {
                                std::vector<Vec3> out;
                                out.reserve(p.size());
                                for (const Vec3& q : p) {
                                    if (!out.empty() &&
                                        (q - out.back()).lengthSq() <= weldEps * weldEps)
                                        continue;
                                    out.push_back(q);
                                }
                                if (out.size() > 1 &&
                                    (out.front() - out.back()).lengthSq() <= weldEps * weldEps)
                                    out.pop_back();
                                return out;
                            };
                            std::vector<Vec3> floorPoly;
                            floorPoly.reserve(loop.size());
                            std::vector<char> wallOrder;
                            wallOrder.reserve(loop.size());
                            for (std::size_t k = 0; k < loop.size(); ++k) {
                                const std::size_t li = (rot + k) % loop.size();
                                wallOrder.push_back(isWall[li]);
                                if (isWall[li]) {
                                    floorPoly.push_back({pos[li].x, pos[li].y, floorZ});
                                } else {
                                    floorPoly.push_back(pos[li]);
                                }
                            }
                            floorPoly = cleanPoly(std::move(floorPoly));
                            // 毛坯外侧空气 cell 的底面多边形会全部落在边界平面的一条
                            // 直线上(零面积)；此类 cell 不拆分，回退原统一边界环避免
                            // 生成退化壁/地面片造成边界漏洞。
                            Vec3 floorAreaVec{0.0, 0.0, 0.0};
                            if (floorPoly.size() >= 3u) {
                                for (std::size_t i = 0; i < floorPoly.size(); ++i)
                                    floorAreaVec = floorAreaVec +
                                        floorPoly[i].cross(floorPoly[(i + 1) % floorPoly.size()]);
                            }
                            const bool floorAreaOk = floorAreaVec.lengthSq() > 1e-18;
                            // 退化底边(如毛坯外边界空气 cell)：仅当整条退化线落在
                            // 毛坯外边界平面上时，仍拆出壁面多边形以与内侧单元共享
                            // 底/壁交点；球头碗底等内部退化环保持原路径。
                            bool floorOnStockBoundary = false;
                            // 由拓扑推断的顶面底面必须是非退化薄条；若投影后退化
                            // 为一条线/点(如竖直筒壁 cell)，说明 cell 内没有水平
                            // 底面，交回原统一边界环处理，不能用毛坯边界退化分支
                            // 拆出重复竖壁。
                            if (!inferredTopFloor && !floorAreaOk && floorPoly.size() >= 2u) {
                                const double bEps = std::max(weldEps * 4.0, 1e-6);
                                for (int a = 0; a < 3 && !floorOnStockBoundary; ++a) {
                                    const double dlo = compOf(stockExtent.min, a);
                                    const double dhi = compOf(stockExtent.max, a);
                                    bool allLo = true, allHi = true;
                                    for (const Vec3& p : floorPoly) {
                                        const double v = compOf(p, a);
                                        if (std::fabs(v - dlo) > bEps) allLo = false;
                                        if (std::fabs(v - dhi) > bEps) allHi = false;
                                    }
                                    if (allLo || allHi) floorOnStockBoundary = true;
                                }
                            }
                            std::vector<std::vector<Vec3>> polys;
                            if (floorAreaOk && floorPoly.size() >= 3u)
                                polys.push_back(floorPoly);
                            bool wallRunsOk = floorAreaOk || floorOnStockBoundary;
                            // 壁面基点链边插入底面多边形上落在该边内部的顶点
                            // （毛坯外边界 cell 的底面退化为直线时，需把相对壁面
                            // 的基点插入本壁面底边，才能与相邻 cell 的底/壁面共享
                            // 同一条细分边，避免 T 型接缝/漏洞）。
                            auto expandBaseChain =
                                [&](const std::vector<Vec3>& chain) {
                                    std::vector<Vec3> out;
                                    if (floorAreaOk) return chain;
                                    out.reserve(chain.size() * 2u);
                                    constexpr double kOnTol = 1e-4;
                                    for (std::size_t ci2 = 0; ci2 < chain.size(); ++ci2) {
                                        out.push_back(chain[ci2]);
                                        if (ci2 + 1 >= chain.size()) break;
                                        const Vec3& a = chain[ci2];
                                        const Vec3& b = chain[ci2 + 1];
                                        const Vec3 ab = b - a;
                                        const double l2 = ab.lengthSq();
                                        if (l2 <= 1e-18) continue;
                                        std::vector<std::pair<double, Vec3>> mids;
                                        for (const Vec3& p : floorPoly) {
                                            if ((p - a).lengthSq() <= kOnTol * kOnTol ||
                                                (p - b).lengthSq() <= kOnTol * kOnTol)
                                                continue;
                                            const double t = (p - a).dot(ab) / l2;
                                            if (t <= 1e-6 || t >= 1.0 - 1e-6) continue;
                                            const Vec3 q = a + ab * t;
                                            if ((p - q).lengthSq() > kOnTol * kOnTol)
                                                continue;
                                            bool dup = false;
                                            for (const auto& m : mids) {
                                                if (std::fabs(m.first - t) <= 1e-5) {
                                                    dup = true;
                                                    break;
                                                }
                                            }
                                            if (!dup) mids.emplace_back(t, p);
                                        }
                                        std::sort(mids.begin(), mids.end(),
                                                  [](const auto& x, const auto& y) {
                                                      return x.first < y.first;
                                                  });
                                        for (const auto& m : mids) out.push_back(m.second);
                                    }
                                    return out;
                                };
                            std::size_t k = 0;
                            while (k < wallOrder.size()) {
                                if (!wallOrder[k]) {
                                    ++k;
                                    continue;
                                }
                                const char plane = wallPlane[(rot + k) % loop.size()];
                                std::size_t e = k;
                                while (e + 1 < wallOrder.size() && wallOrder[e + 1] &&
                                       wallPlane[(rot + e + 1) % loop.size()] == plane) {
                                    ++e;
                                }
                                const std::size_t runLen = e - k + 1;
                                if (runLen >= 2) {
                                    std::vector<Vec3> wp;
                                    wp.reserve(2u * runLen);
                                    if (plane == 1) {
                                        // 顶面竖壁(普通槽壁)：底面基点链 + 原壁节点链。
                                        std::vector<Vec3> chain;
                                        chain.reserve(runLen);
                                        for (std::size_t i = k; i <= e; ++i) {
                                            const Vec3& q = pos[(rot + i) % loop.size()];
                                            chain.push_back({q.x, q.y, floorZ});
                                        }
                                        std::vector<Vec3> exp = expandBaseChain(chain);
                                        wp.insert(wp.end(), exp.begin(), exp.end());
                                        for (std::size_t i = e + 1; i-- > k;) {
                                            wp.push_back(pos[(rot + i) % loop.size()]);
                                        }
                                    } else {
                                        // 底面竖壁(层铣台阶壁)：原底部壁节点链 + 顶面
                                        // 基点链，台阶壁位于底面以下、延伸到 z_f。
                                        for (std::size_t i = k; i <= e; ++i) {
                                            wp.push_back(pos[(rot + i) % loop.size()]);
                                        }
                                        std::vector<Vec3> chain;
                                        chain.reserve(runLen);
                                        for (std::size_t i = e + 1; i-- > k;) {
                                            const Vec3& q = pos[(rot + i) % loop.size()];
                                            chain.push_back({q.x, q.y, floorZ});
                                        }
                                        std::vector<Vec3> exp = expandBaseChain(chain);
                                        wp.insert(wp.end(), exp.begin(), exp.end());
                                    }
                                    wp = cleanPoly(std::move(wp));
                                    if (wp.size() >= 3u) polys.push_back(std::move(wp));
                                }
                                k = e + 1;
                            }
                            std::vector<Vec3> splitPos;
                            std::vector<std::array<int, 3>> splitTris;
                            bool splitOk = wallRunsOk && !polys.empty();
                            for (const auto& p : polys) {
                                std::vector<std::array<int, 3>> tri;
                                if (!triangulateLoop(p, {}, tri)) {
                                    splitOk = false;
                                    break;
                                }
                                splitTJunctions(p, tri, weldEps);
                                const int base = static_cast<int>(splitPos.size());
                                splitPos.insert(splitPos.end(), p.begin(), p.end());
                                for (const auto& t : tri) {
                                    splitTris.push_back({base + t[0], base + t[1],
                                                         base + t[2]});
                                }
                            }
                            if (splitOk) {
                                for (const auto& ti : splitTris) {
                                    Vec3 a = splitPos[static_cast<std::size_t>(ti[0])];
                                    Vec3 b = splitPos[static_cast<std::size_t>(ti[1])];
                                    Vec3 c = splitPos[static_cast<std::size_t>(ti[2])];
                                    const Vec3 n = (b - a).cross(c - a);
                                    if (n.lengthSq() <= 1e-30) continue;
                                    const Vec3 cen = (a + b + c) / 3.0;
                                    const Vec3 local{(cen.x - splitCellMin.x) / L.h[0],
                                                     (cen.y - splitCellMin.y) / L.h[1],
                                                     (cen.z - splitCellMin.z) / L.h[2]};
                                    const Vec3 grad = occupancyGradient(occ, local, L);
                                    // 水平底面是“材质在下、空气在上”的顶面，外法向
                                    // 恒为 +Z；薄条底面拆分的 cell 角点占用可能只在
                                    // xy 方向变化，占用梯度 z 分量为 0，不能用来定
                                    // 水平三角形朝向(否则相邻 cell 法向相反形成翻边)。
                                    if (std::fabs(n.z) >= 0.999 * n.length()) {
                                        if (n.z < 0.0) std::swap(b, c);
                                    } else if (n.dot(grad) > 0.0) {
                                        std::swap(b, c);
                                    }
                                    const std::uint32_t base = static_cast<std::uint32_t>(
                                        outPositions.size());
                                    outPositions.push_back(a);
                                    outPositions.push_back(b);
                                    outPositions.push_back(c);
                                    outTriangles.push_back({base, base + 1u, base + 2u});
                                }
                                ++stats.boundaryLoops;
                                splitHandled = true;
                            }
                        }
                    }
                    if (splitHandled) continue;

                    // 尖角恢复:
                    // 1) 相邻 X/Y 竖壁交点插入两壁线交点（原 §8.1 垂直棱实现）；
                    // 2) 相邻节点局部法向差异明显时，用两法向平面 + cell 面三面求交
                    //    插入锐棱交点（Normal Refinement），支持非竖直/五轴切削壁面。
                    // 竖壁环中两个 z 层的尖角点组成竖直棱、同一锐棱在 cell 内外的两个
                    // 细化点组成锐棱对角线，作为强制对角线传入三角剖分，保证折角两侧
                    // 共享同一条内部边。
                    std::vector<Vec3> loopPos;
                    std::vector<std::pair<int, Vec3>> cornerPts; // (loopPos 下标, 位置)
                    struct RefinedPoint {
                        int index = -1;
                        Vec3 pos;
                        Vec3 nA;
                        Vec3 nB;
                    };
                    std::vector<RefinedPoint> refinedPts;
                    std::vector<int> wallCorners;
                    loopPos.reserve(loop.size() + 8);
                    const double cornerMaxDist = 1.5 * std::max({L.h[0], L.h[1], L.h[2]});
                    const Vec3 cellMin = latticePoint(L, ci, cj, ck);
                    const Vec3 cellMax{cellMin.x + L.h[0], cellMin.y + L.h[1],
                                       cellMin.z + L.h[2]};
                    for (std::size_t li = 0; li < loop.size(); ++li) {
                        const auto& na = nodes[static_cast<std::size_t>(loop[li])];
                        const auto& nb =
                            nodes[static_cast<std::size_t>(loop[(li + 1) % loop.size()])];
                        loopPos.push_back(na.pos);
                        // 缓斜壁的层间偏移可能远小于格距，单侧插入的投影点会
                        // 产生薄片和 T 形接缝。曲面模式仅使用两格共享的交点。
                        if (reference && (na.key.axis == 2) != (nb.key.axis == 2)) {
                            Vec3 p;
                            if (na.key.axis == 2 ? sharedCorner(na, nb, p)
                                                 : sharedCorner(nb, na, p)) {
                                wallCorners.push_back(static_cast<int>(loopPos.size()));
                                loopPos.push_back(p);
                            }
                        }
                        if (!recoverFeatures && !machinePreview) continue;
                        bool insertedCorner = false;
                        if (recoverFeatures && na.key.axis <= 1 && nb.key.axis <= 1 &&
                            na.key.axis != nb.key.axis) {
                            const WallCorner c = findWallCorner(
                                model, L, na.key.axis, na.pos, nb.key.axis, nb.pos,
                                cornerMaxDist);
                            if (c.valid) {
                                cornerPts.emplace_back(static_cast<int>(loopPos.size()),
                                                       Vec3{c.x, c.y, na.pos.z});
                                loopPos.push_back({c.x, c.y, na.pos.z});
                                if (std::fabs(nb.pos.z - na.pos.z) > nodeEps) {
                                    cornerPts.emplace_back(
                                        static_cast<int>(loopPos.size()),
                                        Vec3{c.x, c.y, nb.pos.z});
                                    loopPos.push_back({c.x, c.y, nb.pos.z});
                                }
                                insertedCorner = true;
                            }
                        }
                        if (insertedCorner || li >= loopSegs.size()) continue;
                        const NodeNormal& nA = nodeNormalOf(na.key, na.pos);
                        const NodeNormal& nB = nodeNormalOf(nb.key, nb.pos);
                        if (!nA.valid || !nB.valid) continue;
                        // 仅对强折角（法向夹角 > 60°）做三面求交；缓曲面/粗格圆弧
                        // 保持原统一边界交点，避免切线近似把顶点拉离真实曲面。
                        if (std::fabs(nA.n.dot(nB.n)) >= 0.5) continue;
                        ++stats.creaseCandidates;
                        const BoundarySegment& bs =
                            segments[static_cast<std::size_t>(loopSegs[li])];
                        Vec3 q;
                        int reject = 0;
                        if (!refineCreasePoint(na.pos, nA.n, nb.pos, nB.n, bs.faceAxis,
                                               bs.faceCoord, cellMin, cellMax,
                                               std::max(weldEps * 4.0, 1e-6), q,
                                               &reject)) {
                            ++stats.creaseRejected;
                            if (reject == 1) ++stats.creaseRejectDet;
                            else if (reject == 2) ++stats.creaseRejectBounds;
                            else ++stats.creaseRejectClose;
                            continue;
                        }
                        if (machinePreview) {
                            // Reject extrapolated intersections and sub-grid slivers.
                            const Vec3 ab = nb.pos - na.pos;
                            const double h = std::min({L.h[0], L.h[1], L.h[2]});
                            const double t = (q - na.pos).dot(ab) / ab.lengthSq();
                            if (t <= 0.06 || t >= 0.94 ||
                                (q - na.pos).length() < 0.08 * h ||
                                (q - nb.pos).length() < 0.08 * h ||
                                (q - na.pos - ab * t).length() > 0.45 * h)
                                continue;
                        }
                        refinedPts.push_back(
                            {static_cast<int>(loopPos.size()), q, nA.n, nB.n});
                        loopPos.push_back(q);
                        ++stats.refinedCreasePoints;
                    }
                    // 同一 (x,y) 尖角在不同 z 层的点连成竖直棱,作为强制对角线。
                    std::vector<std::pair<int, int>> forced;
                    if (wallCorners.size() == 2)
                        forced.emplace_back(wallCorners[0], wallCorners[1]);
                    for (std::size_t i = 0; i < cornerPts.size(); ++i) {
                        for (std::size_t j = i + 1; j < cornerPts.size(); ++j) {
                            const Vec3& a = cornerPts[i].second;
                            const Vec3& b = cornerPts[j].second;
                            if (std::hypot(a.x - b.x, a.y - b.y) > weldEps) continue;
                            if (std::fabs(a.z - b.z) <= nodeEps) continue;
                            forced.emplace_back(cornerPts[i].first, cornerPts[j].first);
                        }
                    }
                    // 同一锐棱（相同两邻接平面）的细化点连成强制对角线。
                    for (std::size_t i = 0; i < refinedPts.size(); ++i) {
                        for (std::size_t j = i + 1; j < refinedPts.size(); ++j) {
                            const RefinedPoint& ri = refinedPts[i];
                            const RefinedPoint& rj = refinedPts[j];
                            const bool direct =
                                std::fabs(ri.nA.dot(rj.nA)) >= 0.99 &&
                                std::fabs(ri.nB.dot(rj.nB)) >= 0.99;
                            const bool swapped =
                                std::fabs(ri.nA.dot(rj.nB)) >= 0.99 &&
                                std::fabs(ri.nB.dot(rj.nA)) >= 0.99;
                            if (!direct && !swapped) continue;
                            if ((ri.pos - rj.pos).length() <= weldEps * 4.0) continue;
                            forced.emplace_back(ri.index, rj.index);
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
                    bool ok = triangulateLoop(clean, forcedClean, triIdx);
                    if (!wallCorners.empty()) {
                        // 特征对角线不得吞掉环边或生成退化三角形。失败时保留
                        // 两侧共用的轮廓，仅放弃当前格的内部对角线约束。
                        // 原环最多 12 个交点，每段最多增加一个特征点。
                        const int n = static_cast<int>(clean.size());
                        auto valid = [&]() {
                            if (triIdx.size() + 2 != clean.size() || n > 24) return false;
                            unsigned char uses[24][24]{};
                            for (const auto& t : triIdx) {
                                const Vec3 a = clean[t[1]] - clean[t[0]];
                                const Vec3 b = clean[t[2]] - clean[t[0]];
                                if (a.cross(b).lengthSq() <= 4 * degArea * degArea) return false;
                            }
                            for (const auto& t : triIdx) {
                                for (int j = 0; j < 3; ++j) {
                                    auto [a, b] = std::minmax(t[j], t[(j + 1) % 3]);
                                    if (++uses[a][b] > 2) return false;
                                }
                            }
                            for (int i = 0; i < n; ++i) {
                                for (int j = i + 1; j < n; ++j) {
                                    const bool rim = j == i + 1 || (i == 0 && j == n - 1);
                                    if (rim ? uses[i][j] != 1 : uses[i][j] == 1) return false;
                                }
                            }
                            return true;
                        };
                        if (!ok || !valid()) {
                            triIdx.clear();
                            ok = triangulateLoop(clean, {}, triIdx) && valid();
                        }
                        if (!ok) {
                            // 局部非平面环无可用投影时，用内部点保留每条共享边。
                            Vec3 center{};
                            for (const auto& p : clean) center += p;
                            clean.push_back(center / double(n));
                            triIdx.clear();
                            for (int j = 0; j < n; ++j) triIdx.push_back({j, (j + 1) % n, n});
                            ok = true;
                        }
                    }
                    if (!ok) {
                        ++stats.invalidTriangulate;
                        cellTriFailed = true;
                        break;
                    }
                    splitTJunctions(clean, triIdx, weldEps);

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
                if (cache && outPositions.size() != posStart)
                    next.cells.push_back({stats.candidateCells, outPositions.size()});
            }
        }
    }

    out.mesh = finalizeMesh(outPositions, outTriangles, clipBounds, weldEps, degArea,
                            machinePreview ? std::min({L.h[0], L.h[1], L.h[2]}) : 0.0);
    stats.triangles = out.mesh.triangles.size();
    if (cache) {
        next.positions = std::move(outPositions);
        *cache = std::move(next);
    }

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
