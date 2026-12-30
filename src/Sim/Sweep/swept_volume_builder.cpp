#include "Sim/Sweep/swept_volume_builder.h"

#include "Sim/Surface/surface_mesh.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace camx::sim {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
// 供 camx::sim 作用域(成员函数)使用,避免与 sim_types.h 的 kPi 歧义。
constexpr double kHalfPi = 0.5 * kPi;

struct Ring {
    double r = 0.0, z = 0.0;
    double nr = 0.0, nz = 1.0;
    double zA = 0.0;
};

enum class RingKind {
    Two,        // 两个包络解
    None,       // 整环同号(全前区或全后区)
    All,        // 整环都是包络(退化,当前回退)
    BottomHalf  // 底面环(法矢沿刀轴朝下):整环切向,用半圆处理(论文 2.2.2 ①)
};

struct RingEnv {
    RingKind kind = RingKind::None;
    double th[2] = {0.0, 0.0}; // 两个包络角度(Two)/ 两个半圆起点(BottomHalf)
    double backStart = 0.0;    // 后区弧起点(逆时针)
    double backLen = 0.0;      // 后区弧长度
    bool backFull = false;     // None: 整环是否后区; BottomHalf: 底面是否后区
    bool bottomFlat = false;   // BottomHalf: 底面整体切向(Z 向速度为 0)
};

bool isEnvelopeRing(RingKind k) {
    return k == RingKind::Two || k == RingKind::BottomHalf;
}

double normAngle(double a) {
    a = std::fmod(a, kTwoPi);
    if (a < 0.0) a += kTwoPi;
    return a;
}

bool lastIsTopFace(const ProfileSegment& s, bool last) {
    if (!last) return false;
    return std::fabs(s.z1 - s.z0) <= 1e-9 && std::fabs(s.r1) <= 1e-9 && s.r0 > 0.0;
}

std::vector<Ring> buildRings(const ToolProfile& profile, const SweptVolumeConfig& cfg,
                             std::string& error) {
    std::vector<Ring> rings;
    const int nSeg = std::max(1, cfg.ringsPerSegment);

    auto addRing = [&](double r, double z, double nr, double nz) {
        const double len = std::hypot(nr, nz);
        if (len < 1e-12) return;
        nr /= len;
        nz /= len;
        if (!rings.empty()) {
            const Ring& b = rings.back();
            if (std::fabs(b.r - r) <= 1e-9 && std::fabs(b.z - z) <= 1e-9 &&
                b.nr * nr + b.nz * nz > 1.0 - 1e-6) {
                return; // 平滑连接去重
            }
        }
        const double zA = std::fabs(nr) > 1e-9 ? z - r * nz / nr : z;
        rings.push_back({r, z, nr, nz, zA});
    };

    for (std::size_t si = 0; si < profile.segments.size(); ++si) {
        const ProfileSegment& s = profile.segments[si];
        if (lastIsTopFace(s, si + 1 == profile.segments.size())) continue; // 顶部开放
        if (s.type == ProfileSegmentType::Line) {
            const double dr = s.r1 - s.r0;
            const double dz = s.z1 - s.z0;
            for (int i = 0; i <= nSeg; ++i) {
                const double t = static_cast<double>(i) / nSeg;
                addRing(s.r0 + dr * t, s.z0 + dz * t, dz, -dr);
            }
        } else {
            for (int i = 0; i <= nSeg; ++i) {
                const double t = static_cast<double>(i) / nSeg;
                const double a = s.startAngle + (s.endAngle - s.startAngle) * t;
                const double r = s.centerR + s.radius * std::cos(a);
                const double z = s.centerZ + s.radius * std::sin(a);
                addRing(r, z, s.radius * std::cos(a), s.radius * std::sin(a));
            }
        }
    }
    if (rings.size() < 2) error = "tool profile produced fewer than 2 rings";
    return rings;
}

Vec3 axisVelocity(const std::vector<ToolPose>& poses, std::size_t i, double zA) {
    const std::size_t n = poses.size();
    const std::size_t i0 = i == 0 ? 0 : i - 1;
    const std::size_t i1 = i + 1 >= n ? n - 1 : i + 1;
    const Vec3 a0 = poses[i0].toolToWorld.transformPoint({0.0, 0.0, zA});
    const Vec3 a1 = poses[i1].toolToWorld.transformPoint({0.0, 0.0, zA});
    const double scale = (i == 0 || i + 1 == n) ? 1.0 : 0.5;
    return (a1 - a0) * scale;
}

// 刀轴方向变化产生的角速度(工具局部系,按相邻位姿中心差分;端点单边差分)。
// 只取刀轴方向的转动分量:绕刀轴自转对回转面几何无影响。
Vec3 angularVelocityLocal(const std::vector<ToolPose>& poses, std::size_t i) {
    const std::size_t n = poses.size();
    if (n < 2) return Vec3{};
    const std::size_t i0 = i == 0 ? 0 : i - 1;
    const std::size_t i1 = i + 1 >= n ? n - 1 : i + 1;
    const Vec3 a0 = poses[i0].toolAxis.normalized();
    const Vec3 a1 = poses[i1].toolAxis.normalized();
    const Vec3 cr = a0.cross(a1);
    const double s = cr.length();
    const double c = std::clamp(a0.dot(a1), -1.0, 1.0);
    const double angle = std::atan2(s, c);
    if (angle <= 1e-12 || s <= 1e-15) return Vec3{};
    const double scale = (i == 0 || i + 1 == n) ? 1.0 : 0.5;
    const Vec3 omegaWorld = cr * (angle * scale / s);
    return poses[i].toolToWorld.inverseRigid().transformDirection(omegaWorld);
}

RingEnv solveRing(const Ring& ring, const std::vector<ToolPose>& poses,
                  std::size_t pi, double eps, const Vec3& omegaL) {
    RingEnv e;
    const Vec3 vA = axisVelocity(poses, pi, ring.zA);
    const Vec3 vL = poses[pi].toolToWorld.inverseRigid().transformDirection(vA);
    // 环上点 q 相对刀轴上 zA 点的速度还包含 ω×(q-axisPoint);其法向投影
    // 对圆锥/底面环贡献 ±r·nz 项(刀轴转动扫掠包络)。
    const double k = ring.r * ring.nz;
    const double A = ring.nr * vL.x - k * omegaL.y;
    const double B = ring.nr * vL.y + k * omegaL.x;
    const double C = ring.nz * vL.z;
    const double R = std::hypot(A, B);

    if (R < eps) {
        // 底面环(|n_r|≈0、朝下)始终按论文 2.2.2 ① 的半圆退化处理:
        // 水平运动时底面整体切向;Z 向速度非零时底面整体落入前/后区。
        if (std::fabs(ring.nr) < 1e-9 && ring.nz < 0.0) {
            const double mag = std::hypot(vL.x, vL.y);
            if (mag < eps) {
                e.kind = RingKind::All; // 纯 Z 向运动:无水平包络方向,回退离散
                return e;
            }
            const double phi = std::atan2(vL.y, vL.x);
            e.kind = RingKind::BottomHalf;
            e.th[0] = normAngle(phi + 0.5 * kPi);
            e.th[1] = e.th[0] + kPi;
            e.backStart = e.th[0];
            e.backLen = kPi;
            e.backFull = C <= 0.0;
            e.bottomFlat = std::fabs(C) <= eps;
            return e;
        }
        if (std::fabs(C) > eps) {
            e.kind = RingKind::None;
            e.backFull = C < 0.0;
            return e;
        }
        e.kind = RingKind::All;
        return e;
    }
    if (std::fabs(C) > R + eps) {
        e.kind = RingKind::None;
        e.backFull = C < 0.0;
        return e;
    }

    const double phi = std::atan2(B, A);
    const double alpha = std::acos(std::clamp(-C / R, -1.0, 1.0));
    const double t1 = normAngle(phi + alpha);
    const double t2 = normAngle(phi - alpha);
    e.kind = RingKind::Two;
    e.th[0] = t1;
    e.th[1] = t2;

    // 后区弧:在 t1→t2 与 t2→t1 两条弧中取 f<0 的那条。
    const double d = normAngle(t2 - t1);
    const double mid1 = normAngle(t1 + 0.5 * d);
    const double fmid = R * std::cos(mid1 - phi) + C;
    if (fmid < 0.0) {
        e.backStart = t1;
        e.backLen = d;
    } else {
        e.backStart = t2;
        e.backLen = kTwoPi - d;
    }
    return e;
}

// 取环上某个弧(后区或前区);返回空表示该环没有此区域。
struct Arc {
    double start = 0.0;
    double len = 0.0;
    bool full = false;
    bool empty() const { return len <= 1e-12; }
};

Arc ringArc(const RingEnv& e, bool front) {
    Arc a;
    if (e.kind == RingKind::Two) {
        a.len = front ? kTwoPi - e.backLen : e.backLen;
        a.start = front ? normAngle(e.backStart + e.backLen) : e.backStart;
        a.full = a.len >= kTwoPi - 1e-9;
        return a;
    }
    if (e.kind == RingKind::BottomHalf) {
        // 底面环:后区帽取背离速度的半圆,前区帽取朝向速度的半圆。
        if (front == e.backFull) return a; // 该环不在这个区域
        a.start = e.backFull ? e.th[0] : e.th[1];
        a.len = kPi;
        return a;
    }
    if (e.kind == RingKind::None) {
        const bool isBack = e.backFull;
        if (front != isBack) {
            a.start = 0.0;
            a.len = kTwoPi;
            a.full = true;
        }
        return a;
    }
    return a; // All: 暂不处理
}

Vec3 ringPoint(const Ring& ring, const ToolPose& pose, double theta) {
    const Vec3 local{ring.r * std::cos(theta), ring.r * std::sin(theta), ring.z};
    return pose.toolToWorld.transformPoint(local);
}

// 封闭扫掠体顶面开口:开放边界必须是刀具顶面圆环上的简单凸环,用环心扇形补齐。
// 仅封顶已知的刀具顶面边界(不是表面重建的猜测补面),使 Dexel 射线与扫掠体
// 的相交次数恒为偶数;近水平刀轴时顶面进入毛坯也不会漏切。
// 是否需要封闭顶面:只有当刀具顶面圆盘在某个 Dexel 射线方向上有可观的投影
// (|axis·dir| ∈ (0, 0.5))且该轴未被采样器的“沿刀轴补远端”逻辑处理时才需要。
// 竖直刀轴(0,0,1)的顶面投影在 X/Y 方向为 0、Z 方向由既有逻辑处理,无需封顶,
// 可为三轴/近竖直程序省去封顶开销。
bool topCapNeeded(const std::vector<ToolPose>& poses) {
    if (poses.empty()) return false;
    double avg[3] = {0, 0, 0};
    for (const ToolPose& p : poses) {
        const Vec3 a = p.toolAxis.normalized();
        avg[0] += a.x;
        avg[1] += a.y;
        avg[2] += a.z;
    }
    const double len = std::sqrt(avg[0] * avg[0] + avg[1] * avg[1] + avg[2] * avg[2]);
    if (!(len > 1e-12)) return true;
    for (int k = 0; k < 3; ++k) {
        const double d = std::fabs(avg[k] / len);
        if (d > 1e-6 && d < 0.5) return true;
    }
    return false;
}

using BoundaryAdj = std::map<std::uint32_t, std::vector<std::uint32_t>>;
struct BallTemplate {
    std::vector<std::array<std::uint32_t, 3>> openFaces, checkedFaces;
    BoundaryAdj boundary;
    bool closed = false;
    struct Ring {
        double radius = 0, angle = 0;
        std::vector<Vec2> xy;
    } rings[2];
};

BoundaryAdj findBoundary(const TriMesh& mesh) {
    auto keyOf = [](std::uint32_t a, std::uint32_t b) {
        return std::make_pair(std::min(a, b), std::max(a, b));
    };
    std::map<std::pair<std::uint32_t, std::uint32_t>, int> edgeCount;
    for (const auto& t : mesh.triangles) {
        ++edgeCount[keyOf(t[0], t[1])];
        ++edgeCount[keyOf(t[1], t[2])];
        ++edgeCount[keyOf(t[2], t[0])];
    }
    BoundaryAdj adj;
    for (const auto& kv : edgeCount) {
        if (kv.second != 1) continue;
        adj[kv.first.first].push_back(kv.first.second);
        adj[kv.first.second].push_back(kv.first.first);
    }
    return adj;
}

bool capOpenTopBoundary(SweptVolumeMesh& out, const std::vector<ToolPose>& poses,
                        double topR, double topZ, std::string& reason,
                        BallTemplate* pattern = nullptr) {
    if (topR <= 1e-9) {
        reason = "top ring is degenerate";
        return false;
    }
    TriMesh& mesh = out.mesh;
    BoundaryAdj local;
    if (!pattern) {
        local = findBoundary(mesh);
    } else if (pattern->openFaces != mesh.triangles) {
        auto boundary = findBoundary(mesh);
        pattern->openFaces = mesh.triangles;
        pattern->boundary = std::move(boundary);
    }
    const auto& adj = pattern ? pattern->boundary : local;
    if (adj.empty()) return true;

    auto onTopRing = [&](std::uint32_t vi) {
        const Vec3& p = mesh.vertices[vi];
        for (const ToolPose& pose : poses) {
            const Vec3 l = pose.toolToWorld.inverseRigid().transformPoint(p);
            if (std::fabs(l.z - topZ) <= 1e-4 &&
                std::fabs(std::hypot(l.x, l.y) - topR) <= 1e-4) {
                return true;
            }
        }
        return false;
    };
    for (const auto& kv : adj) {
        if (kv.second.size() != 2 || !onTopRing(kv.first)) {
            reason = "top boundary is not a simple loop on the tool top ring";
            return false;
        }
    }

    Vec3 avgAxis{0, 0, 0};
    for (const ToolPose& pose : poses) avgAxis = avgAxis + pose.toolAxis.normalized();
    const double axisLen = avgAxis.length();
    if (!(axisLen > 1e-12)) {
        reason = "top boundary has degenerate tool axis";
        return false;
    }
    avgAxis = avgAxis * (1.0 / axisLen);
    const Vec3 ref = std::fabs(avgAxis.x) < 0.9 ? Vec3{1, 0, 0} : Vec3{0, 1, 0};
    const Vec3 u = avgAxis.cross(ref).normalized();
    const Vec3 v = avgAxis.cross(u).normalized(); // u × v = avgAxis
    auto project = [&](const Vec3& p) { return Vec2{p.dot(u), p.dot(v)}; };

    std::set<std::uint32_t> visited;
    for (const auto& startKv : adj) {
        const std::uint32_t start = startKv.first;
        if (visited.count(start)) continue;
        std::vector<std::uint32_t> loop;
        std::uint32_t prev = 0;
        std::uint32_t cur = start;
        bool first = true;
        for (std::size_t guard = 0; guard <= adj.size() + 1; ++guard) {
            if (!first && cur == start) break;
            if (visited.count(cur) && cur != start) {
                reason = "top boundary loop is self-intersecting";
                return false;
            }
            loop.push_back(cur);
            visited.insert(cur);
            const std::vector<std::uint32_t>& nb = adj.at(cur);
            const std::uint32_t next = first ? nb[0] : (nb[0] == prev ? nb[1] : nb[0]);
            prev = cur;
            cur = next;
            first = false;
        }
        if (cur != start || loop.size() < 3) {
            reason = "top boundary loop is open";
            return false;
        }

        std::vector<Vec2> pts;
        pts.reserve(loop.size());
        for (std::uint32_t vi : loop) pts.push_back(project(mesh.vertices[vi]));
        double area2 = 0.0;
        for (std::size_t i = 0; i < pts.size(); ++i) {
            const Vec2& a = pts[i];
            const Vec2& b = pts[(i + 1) % pts.size()];
            area2 += a.x * b.y - b.x * a.y;
        }
        if (std::fabs(area2) <= 1e-12) {
            reason = "top boundary loop is degenerate";
            return false;
        }
        if (area2 < 0.0) {
            std::reverse(loop.begin(), loop.end());
            std::reverse(pts.begin(), pts.end());
        }
        // 凸性检查:闭合扇形封顶仅对凸环保证不产生折叠/自交。
        for (std::size_t i = 0; i < pts.size(); ++i) {
            const Vec2& a = pts[i];
            const Vec2& b = pts[(i + 1) % pts.size()];
            const Vec2& c = pts[(i + 2) % pts.size()];
            const double cross = (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x);
            const double len = std::hypot(b.x - a.x, b.y - a.y) *
                               std::hypot(c.x - b.x, c.y - b.y);
            if (cross < -1e-7 * std::max(1.0, len)) {
                reason = "top boundary loop is non-convex";
                return false;
            }
        }
        Vec3 center{0, 0, 0};
        for (std::uint32_t vi : loop) center = center + mesh.vertices[vi];
        center = center * (1.0 / static_cast<double>(loop.size()));
        const std::uint32_t ci = static_cast<std::uint32_t>(mesh.vertices.size());
        mesh.vertices.push_back(center);
        for (std::size_t i = 0; i < loop.size(); ++i) {
            const std::uint32_t a = loop[i];
            const std::uint32_t b = loop[(i + 1) % loop.size()];
            Vec3 n = (mesh.vertices[a] - center).cross(mesh.vertices[b] - center);
            if (n.lengthSq() <= 1e-24) {
                reason = "top cap triangle is degenerate";
                return false;
            }
            if (n.dot(avgAxis) < 0.0) {
                mesh.triangles.push_back({ci, b, a});
            } else {
                mesh.triangles.push_back({ci, a, b});
            }
        }
    }
    return true;
}

std::vector<Vec3> sampleArc(const Ring& ring, const ToolPose& pose, const Arc& arc,
                            int samples) {
    std::vector<Vec3> out;
    if (arc.empty()) return out;
    const int m = std::max(2, samples);
    if (arc.full) {
        out.reserve(static_cast<std::size_t>(m));
        for (int k = 0; k < m; ++k) {
            out.push_back(ringPoint(ring, pose, kTwoPi * k / m));
        }
    } else {
        out.reserve(static_cast<std::size_t>(m));
        for (int k = 0; k < m; ++k) {
            const double t = static_cast<double>(k) / (m - 1);
            out.push_back(ringPoint(ring, pose, arc.start + arc.len * t));
        }
    }
    return out;
}

bool isBallEndProfile(const ToolProfile& p, double& R, double& L) {
    if (p.segments.size() < 2) return false;
    const ProfileSegment& a = p.segments[0];
    if (a.type != ProfileSegmentType::Arc) return false;
    if (std::fabs(a.centerR) > 1e-9 || a.centerZ <= 0.0) return false;
    if (std::fabs(a.radius - a.centerZ) > 1e-9) return false;
    if (std::fabs(a.startAngle + 0.5 * kPi) > 1e-9 || std::fabs(a.endAngle) > 1e-9)
        return false;
    R = a.radius;
    for (std::size_t i = 1; i < p.segments.size(); ++i) {
        const ProfileSegment& s = p.segments[i];
        if (s.type == ProfileSegmentType::Line && std::fabs(s.r0 - R) < 1e-9 &&
            std::fabs(s.r1 - R) < 1e-9 && std::fabs(s.z0 - R) < 1e-9 &&
            s.z1 > R) {
            L = s.z1;
            return true;
        }
    }
    return false;
}

// 球头刀纯轴向运动(竖直下刀/退刀,论文 2.2.2 ②):包络 = 球面赤道圆(法矢 ⟂ 速度),
// 扫掠体 = 半径 R 的柱面 + 前端(运动方向一侧)的球冠,顶端开放(高于毛坯)。
using BallKey = std::tuple<long long, long long, long long>;
struct BallKeyHash {
    std::size_t operator()(const BallKey& key) const noexcept {
        const auto [x, y, z] = key;
        return (x * 73856093ULL) ^ (y * 19349663ULL) ^ (z * 83492791ULL);
    }
};
using BallWeld = std::unordered_map<BallKey, std::uint32_t, BallKeyHash>;

// 球冠的每条无向边最多允许两个不同的对顶点。沿较小端点挂接短邻接链，
// 同时检测重复面和非流形边，避免每个微段复制网格、构造两棵有序树。
MeshValidationReport validateBallSweep(const TriMesh& mesh, BallTemplate* pattern = nullptr) {
    struct Edge {
        std::uint32_t end, opposite;
        std::size_t next;
        bool paired;
    };
    MeshValidationReport r;
    // 索引序列完全相同才复用边关联和重复面判定。面积依赖当前坐标，始终重算。
    const bool reuse = pattern && pattern->checkedFaces == mesh.triangles;
    std::vector<std::size_t> head(reuse ? 0 : mesh.vertices.size(), 0);
    std::vector<Edge> edges;
    if (!reuse) edges.reserve(mesh.triangles.size() * 2);
    for (const auto& t : mesh.triangles) {
        const auto& a = mesh.vertices[t[0]];
        const auto& b = mesh.vertices[t[1]];
        const auto& c = mesh.vertices[t[2]];
        if ((b - a).cross(c - a).length() <= GeometryTolerance{}.degenerateTriangleArea * 2.0) {
            ++r.degenerateTriangles;
            return r;
        }
        if (reuse) continue;
        for (int k = 0; k < 3; ++k) {
            auto x = t[k], y = t[(k + 1) % 3];
            const auto z = t[(k + 2) % 3];
            if (x > y) std::swap(x, y);
            auto i = head[x];
            while (i && edges[i - 1].end != y) i = edges[i - 1].next;
            if (!i) {
                edges.push_back({y, z, head[x], false});
                head[x] = edges.size();
                ++r.openEdges;
            } else {
                auto& e = edges[i - 1];
                if (e.paired || e.opposite == z) {
                    if (e.paired) ++r.nonManifoldEdges;
                    else ++r.duplicateFaces;
                    return r;
                }
                e.paired = true;
                --r.openEdges;
            }
        }
    }
    r.watertight = reuse ? pattern->closed : !mesh.vertices.empty() && !r.openEdges;
    if (pattern && !reuse) {
        pattern->checkedFaces = mesh.triangles;
        pattern->closed = r.watertight;
    }
    return r;
}

SweptVolumeMesh buildBallEndAxial(const std::vector<ToolPose>& poses, double R, double L,
                                  const SweptVolumeConfig& cfg) {
    SweptVolumeMesh out;
    const std::size_t N = poses.size();
    if (N < 2) {
        out.fallbackRecommended = true;
        out.fallbackReason = "ball-end axial swept volume needs at least 2 poses";
        return out;
    }
    const double eps = std::max(1e-12, cfg.epsilon);
    const double weldEps = std::max(1e-7, eps * 10.0);
    const int M = std::max(cfg.angularSubdiv,
                           samplesForChord(R, kTwoPi, cfg.chordTolerance, 8, 256));

    BallWeld weld;
    weld.reserve(1024);
    auto addVertex = [&](const Vec3& p) -> std::uint32_t {
        const auto key = std::make_tuple(
            static_cast<long long>(std::llround(p.x / weldEps)),
            static_cast<long long>(std::llround(p.y / weldEps)),
            static_cast<long long>(std::llround(p.z / weldEps)));
        auto it = weld.find(key);
        if (it != weld.end()) return it->second;
        const std::uint32_t idx = static_cast<std::uint32_t>(out.mesh.vertices.size());
        out.mesh.vertices.push_back(p);
        weld.emplace(key, idx);
        return idx;
    };
    auto addTri = [&](const Vec3& a, const Vec3& b, const Vec3& c) {
        if ((b - a).cross(c - a).lengthSq() <= 1e-24) return;
        const std::uint32_t ia = addVertex(a), ib = addVertex(b), ic = addVertex(c);
        if (ia == ib || ib == ic || ia == ic) return;
        out.mesh.triangles.push_back({ia, ib, ic});
    };
    auto addQuad = [&](const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) {
        addTri(a, b, c);
        addTri(a, c, d);
    };

    // 运动方向:沿刀轴的前进方向;前端位姿(球冠)在运动前方。
    const Vec3 axis0 = poses.front().toolAxis.normalized();
    const double t0 = poses.front().tipPosition.dot(axis0);
    const double t1 = poses.back().tipPosition.dot(axis0);
    if (std::fabs(t1 - t0) <= eps) {
        out.fallbackRecommended = true;
        out.fallbackReason = "ball-end axial swept volume has no axial travel";
        return out;
    }
    const std::size_t front = (t1 < t0) ? N - 1 : 0;  // 运动前端(最低/最高)
    const std::size_t back = (t1 < t0) ? 0 : N - 1;   // 起始端(柱面延伸到顶端)

    // 每个位姿的赤道圆环(局部 z=R):世界坐标。
    auto equatorRing = [&](std::size_t i, int k) {
        const double th = kTwoPi * static_cast<double>(k) / M;
        return poses[i].toolToWorld.transformPoint(
            {R * std::cos(th), R * std::sin(th), R});
    };

    // 1) 侧壁:相邻位姿赤道圆之间的柱面(直纹,精确)。
    for (std::size_t i = 0; i + 1 < N; ++i) {
        for (int k = 0; k < M; ++k) {
            const int kn = (k + 1) % M;
            addQuad(equatorRing(i, k), equatorRing(i, kn), equatorRing(i + 1, kn),
                    equatorRing(i + 1, k));
        }
    }

    // 2) 最高端(back 位姿)的柱面:赤道 → 顶端(r 不变,顶端开放)。
    {
        const int CZ = std::max(2, cfg.ringsPerSegment);
        for (int j = 0; j + 1 < CZ; ++j) {
            const double z0 = R + (L - R) * static_cast<double>(j) / (CZ - 1);
            const double z1 = R + (L - R) * static_cast<double>(j + 1) / (CZ - 1);
            for (int k = 0; k < M; ++k) {
                const int kn = (k + 1) % M;
                const double t0k = kTwoPi * static_cast<double>(k) / M;
                const double t1k = kTwoPi * static_cast<double>(kn) / M;
                const Vec3 a = poses[back].toolToWorld.transformPoint(
                    {R * std::cos(t0k), R * std::sin(t0k), z0});
                const Vec3 b = poses[back].toolToWorld.transformPoint(
                    {R * std::cos(t1k), R * std::sin(t1k), z0});
                const Vec3 c = poses[back].toolToWorld.transformPoint(
                    {R * std::cos(t1k), R * std::sin(t1k), z1});
                const Vec3 d = poses[back].toolToWorld.transformPoint(
                    {R * std::cos(t0k), R * std::sin(t0k), z1});
                addQuad(a, b, c, d);
            }
        }
    }

    // 3) 前端的球冠:赤道圆 → 刀尖极点(球面 meridian,按弦高容差分纬向行)。
    {
        const int rows = std::max(4, samplesForChord(R, 0.5 * kPi, cfg.chordTolerance, 4, 128));
        const Vec3 C = poses[front].toolToWorld.transformPoint({0.0, 0.0, R});
        const Vec3 tip = poses[front].toolToWorld.transformPoint({0.0, 0.0, 0.0});
        auto spherePoint = [&](int k, int r) {
            const double th = kTwoPi * static_cast<double>(k % M) / M;
            const double phi = 0.5 * kPi * static_cast<double>(r) / rows; // 0=赤道
            const Vec3 local{R * std::cos(phi) * std::cos(th),
                             R * std::cos(phi) * std::sin(th), R - R * std::sin(phi)};
            return poses[front].toolToWorld.transformPoint(local);
        };
        for (int r = 0; r + 1 < rows; ++r) {
            for (int k = 0; k < M; ++k) {
                const int kn = (k + 1) % M;
                addQuad(spherePoint(k, r), spherePoint(kn, r), spherePoint(kn, r + 1),
                        spherePoint(k, r + 1));
            }
        }
        // 最后一圈到极点:扇形
        for (int k = 0; k < M; ++k) {
            const int kn = (k + 1) % M;
            addTri(spherePoint(k, rows - 1), spherePoint(kn, rows - 1), tip);
        }
    }

    if (out.mesh.vertices.empty() || out.mesh.triangles.empty()) {
        out.fallbackRecommended = true;
        out.fallbackReason = "ball-end axial swept volume mesh is empty";
        return out;
    }

    const auto report = validateBallSweep(out.mesh);
    if (report.degenerateTriangles > 0 || report.duplicateFaces > 0 ||
        report.nonManifoldEdges > 0) {
        out.fallbackRecommended = true;
        out.fallbackReason = "ball-end axial swept volume mesh is non-manifold";
        return out;
    }
    out.closed = report.watertight;
    if (cfg.requireClosed && !out.closed) {
        out.fallbackRecommended = true;
        out.fallbackReason = "ball-end axial swept volume is not closed";
        return out;
    }
    if (!out.closed) out.warnings.push_back("ball-end axial swept volume is open at the top");
    return out;
}

// 球头刀专用连续扫掠体(论文 2.3):
//   球面:包络为大圆(法矢 ⟂ 球心速度),取下半球部分;
//   柱面:每 z 环两条母线(法矢 ⟂ 轴点速度);
//   起/终点 cap = 球面后/前斑 + 柱面后/前半周;顶部开放。
SweptVolumeMesh buildBallEnd(const std::vector<ToolPose>& poses, double R, double L,
                             const SweptVolumeConfig& cfg) {
    SweptVolumeMesh out;
    const std::size_t N = poses.size();
    if (N < 2) {
        out.fallbackRecommended = true;
        out.fallbackReason = "ball-end swept volume needs at least 2 poses";
        return out;
    }
    const double eps = std::max(1e-12, cfg.epsilon);
    // 球头方位采样:覆盖包络大圆的半圆 R·π,弦高不超过 cfg.chordTolerance。
    const int M = std::max(cfg.angularSubdiv,
                           samplesForChord(R, kPi, cfg.chordTolerance, 8, 256));
    const int CZ = 8;                                  // 柱面 z 环(直纹,精确)

    // 纯轴向运动(竖直下刀,论文 2.2.2 ②):球面赤道包络 + 前端球冠,走专用分支。
    {
        bool allAxial = true;
        bool monotone = true;
        double prevT = poses.front().tipPosition.dot(poses.front().toolAxis.normalized());
        const double sign0 = [&] {
            const double tEnd = poses.back().tipPosition.dot(poses.front().toolAxis.normalized());
            return tEnd >= prevT ? 1.0 : -1.0;
        }();
        for (std::size_t i = 0; i < N && allAxial; ++i) {
            const std::size_t i0 = i == 0 ? 0 : i - 1;
            const std::size_t i1 = i + 1 >= N ? N - 1 : i + 1;
            const Vec3 axis = poses[i].toolAxis.normalized();
            const Vec3 C0 = poses[i0].toolToWorld.transformPoint({0.0, 0.0, R});
            const Vec3 C1 = poses[i1].toolToWorld.transformPoint({0.0, 0.0, R});
            const Vec3 v = C1 - C0;
            if (axis.cross(v).lengthSq() > 1e-20) allAxial = false;
            const double t = poses[i].tipPosition.dot(axis);
            if ((t - prevT) * sign0 < -1e-9) monotone = false;
            prevT = t;
        }
        if (allAxial && monotone) return buildBallEndAxial(poses, R, L, cfg);
    }
    // 同一工作线程串行复用最近的拓扑。超大扫掠体走通用路径，限制常驻内存。
    BallTemplate* pattern = nullptr;
    if (cfg.reuseBallTemplate && M <= 256 && N <= 64) {
        thread_local BallTemplate local;
        pattern = &local;
    }
    const double weldEps = std::max(1e-7, eps * 10.0);

    BallWeld weld;
    weld.reserve(1024);
    auto addVertex = [&](const Vec3& p) -> std::uint32_t {
        const auto key = std::make_tuple(
            static_cast<long long>(std::llround(p.x / weldEps)),
            static_cast<long long>(std::llround(p.y / weldEps)),
            static_cast<long long>(std::llround(p.z / weldEps)));
        auto it = weld.find(key);
        if (it != weld.end()) return it->second;
        const std::uint32_t idx = static_cast<std::uint32_t>(out.mesh.vertices.size());
        out.mesh.vertices.push_back(p);
        weld.emplace(key, idx);
        return idx;
    };
    auto addTri = [&](const Vec3& a, const Vec3& b, const Vec3& c) {
        const Vec3 cr = (b - a).cross(c - a);
        if (cr.lengthSq() <= 1e-24) return;
        const std::uint32_t ia = addVertex(a), ib = addVertex(b), ic = addVertex(c);
        if (ia == ib || ib == ic || ia == ic) return;
        out.mesh.triangles.push_back({ia, ib, ic});
    };
    auto addQuad = [&](const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) {
        addTri(a, b, c);
        addTri(a, c, d);
    };

    // 两行局部编号按首次引用顺序焊接。退化三角形不能提前分配顶点。
    constexpr std::uint32_t missing = ~std::uint32_t{0};
    std::vector<std::uint32_t> prevIds, currIds;
    auto emitStrip = [&](const std::vector<Vec3>& prev, const std::vector<Vec3>& curr,
                         bool first, bool sphere) {
        const auto count = std::min(prev.size(), curr.size());
        if (pattern) {
            if (first) prevIds.assign(count, missing);
            currIds.assign(count, missing);
        }
        auto indexedTri = [&](const Vec3& a, const Vec3& b, const Vec3& c,
                              std::uint32_t& ia, std::uint32_t& ib, std::uint32_t& ic) {
            if ((b - a).cross(c - a).lengthSq() <= 1e-24) return;
            if (ia == missing) ia = addVertex(a);
            if (ib == missing) ib = addVertex(b);
            if (ic == missing) ic = addVertex(c);
            if (ia != ib && ib != ic && ia != ic) out.mesh.triangles.push_back({ia, ib, ic});
        };
        for (std::size_t j = 1; j < count; ++j) {
            const auto& a = prev[j - 1];
            const auto& b = sphere ? curr[j - 1] : prev[j];
            const auto& c = curr[j];
            const auto& d = sphere ? prev[j] : curr[j - 1];
            if (!pattern) {
                addQuad(a, b, c, d);
                continue;
            }
            auto& ib = sphere ? currIds[j - 1] : prevIds[j];
            auto& id = sphere ? prevIds[j] : currIds[j - 1];
            indexedTri(a, b, c, prevIds[j - 1], ib, currIds[j]);
            indexedTri(a, c, d, prevIds[j - 1], currIds[j], id);
        }
        prevIds.swap(currIds);
    };

    struct PoseData {
        std::vector<Vec3> ballEnv;      // 球面包络弧(M)
        std::vector<Vec3> ballEqBack;   // 球面赤道后区弧(M)
        std::vector<Vec3> ballEqFront;  // 球面赤道前区弧(M)
        std::vector<std::vector<Vec3>> cylBack;  // [z][M]
        std::vector<std::vector<Vec3>> cylFront; // [z][M]
        std::vector<Vec3> cylLineA;              // [z] 两条母线
        std::vector<Vec3> cylLineB;
    };
    std::vector<PoseData> data(N);

    for (std::size_t i = 0; i < N; ++i) {
        const ToolPose& pose = poses[i];
        const Vec3 axis = pose.toolAxis.normalized();
        const Vec3 C = pose.toolToWorld.transformPoint({0.0, 0.0, R});
        const std::size_t i0 = i == 0 ? 0 : i - 1;
        const std::size_t i1 = i + 1 >= N ? N - 1 : i + 1;
        const Vec3 C0 = poses[i0].toolToWorld.transformPoint({0.0, 0.0, R});
        const Vec3 C1 = poses[i1].toolToWorld.transformPoint({0.0, 0.0, R});
        const double scale = (i == 0 || i + 1 == N) ? 1.0 : 0.5;
        const Vec3 vC = (C1 - C0) * scale;
        if (vC.lengthSq() < 1e-20 || axis.cross(vC).lengthSq() < 1e-20) {
            out.fallbackRecommended = true;
            out.fallbackReason = "ball-end envelope degenerate (velocity along tool axis)";
            return out;
        }

        // 球面包络大圆基
        const Vec3 vn = vC.normalized();
        const Vec3 ref = std::fabs(vn.x) < 0.9 ? Vec3{1, 0, 0} : Vec3{0, 1, 0};
        const Vec3 u = vn.cross(ref).normalized();
        const Vec3 w = vn.cross(u).normalized();
        const double a = u.dot(axis);
        const double b = w.dot(axis);
        const double rr = std::hypot(a, b);
        if (rr < 1e-12) {
            out.fallbackRecommended = true;
            out.fallbackReason = "ball-end envelope degenerate (axis parallel velocity)";
            return out;
        }
        const double phi = std::atan2(b, a);
        const double beta0 = phi + 0.5 * kPi; // cos(beta-phi)<=0 -> 下半球
        PoseData& d = data[i];
        d.ballEnv.reserve(M);
        for (int k = 0; k < M; ++k) {
            const double beta = beta0 + kPi * k / (M - 1);
            const Vec3 n = u * std::cos(beta) + w * std::sin(beta);
            d.ballEnv.push_back(C + n * R);
        }

        // 中间位姿只参与放样，首尾分别只用后弧、前弧。
        if (!pattern || i == 0 || i + 1 == N) {
            // 赤道基与后/前弧:与球面包络端点对齐
            const Vec3 ref2 = std::fabs(axis.x) < 0.9 ? Vec3{1, 0, 0} : Vec3{0, 1, 0};
            const Vec3 ue = axis.cross(ref2).normalized();
            const Vec3 we = axis.cross(ue).normalized();
            const Vec3 n0 = (d.ballEnv.front() - C) / R;
            const double g0 = std::atan2(n0.dot(we), n0.dot(ue));
            const Vec3 nMid = ue * std::cos(g0 + 0.5 * kPi) + we * std::sin(g0 + 0.5 * kPi);
            const bool backIsPositive = nMid.dot(vC) < 0.0; // 该半弧是后区
            auto& eq = i == 0 ? d.ballEqBack : d.ballEqFront;
            eq.reserve(M);
            for (int k = 0; k < M; ++k) {
                const double t = static_cast<double>(k) / (M - 1);
                const double g = (backIsPositive == (i == 0) ? g0 : g0 + kPi) + kPi * t;
                const Vec3 n = ue * std::cos(g) + we * std::sin(g);
                eq.push_back(C + n * R);
            }

        }
        // 柱面:每个 z 环两条母线
        d.cylBack.resize(CZ);
        d.cylFront.resize(CZ);
        d.cylLineA.resize(CZ);
        d.cylLineB.resize(CZ);
        for (int k = 0; k < CZ; ++k) {
            const double z = R + (L - R) * static_cast<double>(k) / (CZ - 1);
            const Vec3 A0 = poses[i0].toolToWorld.transformPoint({0.0, 0.0, z});
            const Vec3 A1 = poses[i1].toolToWorld.transformPoint({0.0, 0.0, z});
            const Vec3 vA = (A1 - A0) * scale;
            const Vec3 vL = pose.toolToWorld.inverseRigid().transformDirection(vA);
            const double cr = std::hypot(vL.x, vL.y);
            if (cr < 1e-12) {
                out.fallbackRecommended = true;
                out.fallbackReason = "cylinder envelope degenerate (axial velocity)";
                return out;
            }
            const double cp = std::atan2(vL.y, vL.x);
            const double th1 = cp + 0.5 * kPi;
            const double th2 = cp + 1.5 * kPi;
            d.cylLineA[k] = pose.toolToWorld.transformPoint(
                {R * std::cos(th1), R * std::sin(th1), z});
            d.cylLineB[k] = pose.toolToWorld.transformPoint(
                {R * std::cos(th2), R * std::sin(th2), z});
            if (pattern) {
                if (i != 0 && i + 1 != N) continue;
                const bool back = i == 0;
                auto& ring = pattern->rings[back ? 0 : 1];
                const double angle = back ? th1 : th2;
                // 只缓存局部 XY；每个高度的相切角必须精确一致，不能量化刀轴。
                if (ring.radius != R || ring.angle != angle ||
                    ring.xy.size() != static_cast<std::size_t>(M)) {
                    ring.xy.resize(M);
                    ring.radius = R;
                    ring.angle = angle;
                    for (int m = 0; m < M; ++m) {
                        const double t = static_cast<double>(m) / (M - 1);
                        const double theta = angle + kPi * t;
                        ring.xy[m] = {R * std::cos(theta), R * std::sin(theta)};
                    }
                }
                auto& row = back ? d.cylBack[k] : d.cylFront[k];
                row.reserve(M);
                for (const auto& xy : ring.xy)
                    row.push_back(pose.toolToWorld.transformPoint({xy.x, xy.y, z}));
                continue;
            }
            d.cylBack[k].reserve(M);
            d.cylFront[k].reserve(M);
            for (int m = 0; m < M; ++m) {
                const double t = static_cast<double>(m) / (M - 1);
                const double tb = th1 + kPi * t;
                const double tf = th2 + kPi * t;
                d.cylBack[k].push_back(pose.toolToWorld.transformPoint(
                    {R * std::cos(tb), R * std::sin(tb), z}));
                d.cylFront[k].push_back(pose.toolToWorld.transformPoint(
                    {R * std::cos(tf), R * std::sin(tf), z}));
            }
        }
    }

    // cap:球面斑 + 柱面半周
    // 球面 cap = 包络大圆与赤道圆之间的球面片。两个边界都是球面上的大圆,
    // 必须用球面插值(slerp)细分;直接直纹连接会退化成锥面(既不是球面,
    // 也会少切起/终点处的材料)。纬度行数按弦高容差与两圆夹角决定。
    const int capRows = [&]() {
        double span = 0.5 * kPi;
        const ToolPose& p0 = poses.front();
        const std::size_t i1 = poses.size() > 1 ? 1 : 0;
        const Vec3 v = p0.toolToWorld.inverseRigid().transformDirection(
            poses[i1].toolToWorld.transformPoint({0, 0, 0}) -
            p0.toolToWorld.transformPoint({0, 0, 0}));
        if (v.lengthSq() > 1e-20) {
            span = std::acos(std::clamp(v.normalized().z, -1.0, 1.0));
        }
        return std::max(4, samplesForChord(R, span, cfg.chordTolerance, 3, 128) - 1);
    }();
    auto unitDir = [&](const Vec3& p, const Vec3& c) { return (p - c) * (1.0 / R); };
    auto slerpUnit = [](const Vec3& a, const Vec3& b, double t) {
        const double dot = std::clamp(a.dot(b), -1.0, 1.0);
        const double ang = std::acos(dot);
        if (ang < 1e-12) return a;
        const double s = std::sin(ang);
        return (a * std::sin((1.0 - t) * ang) + b * std::sin(t * ang)) * (1.0 / s);
    };
    auto addCaps = [&](std::size_t pi, bool back) {
        const PoseData& d = data[pi];
        const Vec3 center = poses[pi].toolToWorld.transformPoint({0.0, 0.0, R});
        const std::vector<Vec3>& eq = back ? d.ballEqBack : d.ballEqFront;
        // 对齐赤道弧与包络弧端点
        std::vector<Vec3> eqAligned = eq;
        if ((eqAligned.front() - d.ballEnv.front()).lengthSq() >
            (eqAligned.front() - d.ballEnv.back()).lengthSq()) {
            std::reverse(eqAligned.begin(), eqAligned.end());
        }
        // 相邻球冠条带共享一列。保留原来的球面插值、四边形顺序和焊接顺序。
        std::vector<Vec3> left(capRows + 1), right(capRows + 1);
        const auto columns = std::min(d.ballEnv.size(), eqAligned.size());
        for (std::size_t k = 0; k < columns; ++k) {
            const Vec3 n = unitDir(d.ballEnv[k], center);
            const Vec3 m = unitDir(eqAligned[k], center);
            right[0] = d.ballEnv[k];
            for (int t = 1; t <= capRows; ++t) {
                const double s = static_cast<double>(t) / capRows;
                right[t] = center + slerpUnit(n, m, s) * R;
            }
            if (k) emitStrip(left, right, k == 1, true);
            left.swap(right);
        }
        const auto& cyl = back ? d.cylBack : d.cylFront;
        for (std::size_t k = 0; k + 1 < cyl.size(); ++k) {
            emitStrip(cyl[k], cyl[k + 1], k == 0, false);
        }
    };
    addCaps(0, true);
    addCaps(N - 1, false);

    // 球面包络带
    for (std::size_t i = 0; i + 1 < N; ++i) {
        const auto& a0 = data[i].ballEnv;
        const auto& a1 = data[i + 1].ballEnv;
        const std::size_t n = std::min(a0.size(), a1.size());
        for (std::size_t k = 0; k + 1 < n; ++k) {
            addQuad(a0[k], a0[k + 1], a1[k + 1], a1[k]);
        }
    }

    // 柱面包络带(两条母线 × z 环 × 位姿)
    for (std::size_t i = 0; i + 1 < N; ++i) {
        for (int k = 0; k + 1 < CZ; ++k) {
            const Vec3 a00 = data[i].cylLineA[k];
            const Vec3 a01 = data[i].cylLineA[k + 1];
            const Vec3 a10 = data[i + 1].cylLineA[k];
            const Vec3 a11 = data[i + 1].cylLineA[k + 1];
            addQuad(a00, a01, a11, a10);
            const Vec3 b00 = data[i].cylLineB[k];
            const Vec3 b01 = data[i].cylLineB[k + 1];
            const Vec3 b10 = data[i + 1].cylLineB[k];
            const Vec3 b11 = data[i + 1].cylLineB[k + 1];
            addQuad(b00, b01, b11, b10);
        }
    }

    if (out.mesh.vertices.empty() || out.mesh.triangles.empty()) {
        out.fallbackRecommended = true;
        out.fallbackReason = "ball-end swept volume mesh is empty";
        return out;
    }
    if (cfg.capTop && topCapNeeded(poses)) {
        std::string capReason;
        if (!capOpenTopBoundary(out, poses, R, L, capReason, pattern)) {
            out.fallbackRecommended = true;
            out.fallbackReason = "ball-end top cap: " + capReason;
            return out;
        }
    }

    const auto report = validateBallSweep(out.mesh, pattern);
    if (report.degenerateTriangles > 0 || report.duplicateFaces > 0 ||
        report.nonManifoldEdges > 0) {
        out.fallbackRecommended = true;
        out.fallbackReason = "ball-end swept volume mesh is non-manifold";
        return out;
    }
    out.closed = report.watertight;
    if (cfg.requireClosed && !out.closed) {
        out.fallbackRecommended = true;
        out.fallbackReason = "ball-end swept volume is not closed";
        return out;
    }
    if (!out.closed) {
        out.warnings.push_back("ball-end swept volume is open at the top");
    }
    return out;
}

} // namespace

SweptVolumeBuilder::SweptVolumeBuilder(const SweptVolumeConfig& cfg) : cfg_(cfg) {}

SweptVolumeMesh SweptVolumeBuilder::build(const ToolProfile& profile,
                                          const std::vector<ToolPose>& poses) const {
    SweptVolumeMesh out;
    if (poses.size() < 2) {
        out.fallbackRecommended = true;
        out.fallbackReason = "swept volume needs at least 2 poses";
        return out;
    }

    double ballR = 0.0, ballL = 0.0;
    if (isBallEndProfile(profile, ballR, ballL)) {
        return buildBallEnd(poses, ballR, ballL, cfg_);
    }

    std::string ringError;
    const std::vector<Ring> rings = buildRings(profile, cfg_, ringError);
    if (!ringError.empty()) {
        out.fallbackRecommended = true;
        out.fallbackReason = ringError;
        return out;
    }

    const double eps = std::max(1e-12, cfg_.epsilon);
    const std::size_t N = poses.size();
    const std::size_t M = rings.size();

    // env[i][j]
    std::vector<Vec3> omegaLocal(N);
    for (std::size_t i = 0; i < N; ++i)
        omegaLocal[i] = angularVelocityLocal(poses, i);
    std::vector<std::vector<RingEnv>> env(N, std::vector<RingEnv>(M));
    for (std::size_t i = 0; i < N; ++i) {
        for (std::size_t j = 0; j < M; ++j)
            env[i][j] = solveRing(rings[j], poses, i, eps, omegaLocal[i]);
    }

    // 分支连续化:逐环沿位姿序列交换 th[0]/th[1],使同一分支的角度平滑变化。
    // (底面环 BottomHalf 的 th[0] 有"背向速度"语义,不参与交换。)
    {
        auto circDelta = [](double a, double b) {
            double d = std::fmod(std::fabs(normAngle(a) - normAngle(b)), kTwoPi);
            return d > kHalfPi * 2.0 ? kTwoPi - d : d;
        };
        for (std::size_t j = 0; j < M; ++j) {
            if (env[0][j].kind != RingKind::Two) continue;
            double prev0 = env[0][j].th[0];
            double prev1 = env[0][j].th[1];
            for (std::size_t i = 1; i < N; ++i) {
                RingEnv& e = env[i][j];
                if (e.kind != RingKind::Two) break;
                const double keep = circDelta(e.th[0], prev0) + circDelta(e.th[1], prev1);
                const double swap = circDelta(e.th[0], prev1) + circDelta(e.th[1], prev0);
                if (swap < keep) std::swap(e.th[0], e.th[1]);
                prev0 = e.th[0];
                prev1 = e.th[1];
            }
        }
    }

    const double weldEps = std::max(1e-7, eps * 10.0);
    std::map<std::tuple<long long, long long, long long>, std::uint32_t> weld;
    auto addVertex = [&](const Vec3& p) -> std::uint32_t {
        const auto key = std::make_tuple(
            static_cast<long long>(std::llround(p.x / weldEps)),
            static_cast<long long>(std::llround(p.y / weldEps)),
            static_cast<long long>(std::llround(p.z / weldEps)));
        auto it = weld.find(key);
        if (it != weld.end()) return it->second;
        const std::uint32_t idx = static_cast<std::uint32_t>(out.mesh.vertices.size());
        out.mesh.vertices.push_back(p);
        weld.emplace(key, idx);
        return idx;
    };
    auto addTri = [&](const Vec3& a, const Vec3& b, const Vec3& c) {
        const Vec3 cr = (b - a).cross(c - a);
        if (cr.lengthSq() <= 1e-24) return;
        const std::uint32_t ia = addVertex(a), ib = addVertex(b), ic = addVertex(c);
        if (ia == ib || ib == ic || ia == ic) return;
        out.mesh.triangles.push_back({ia, ib, ic});
    };
    auto addQuad = [&](const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) {
        addTri(a, b, c);
        addTri(a, c, d);
    };

    // cap / 底面弧采样数:按弦高容差与环半径推导(不低于 angularSubdiv/2 量级),
    // 避免半圆盘折线把刀具轮廓内缩。
    double maxRingRadius = 0.0;
    for (const Ring& r : rings) maxRingRadius = std::max(maxRingRadius, r.r);
    const int arcSamples = std::max(
        std::max(8, cfg_.angularSubdiv / 2),
        samplesForChord(maxRingRadius, kTwoPi, cfg_.chordTolerance, 8, 256));

    // 底面环(论文 2.2.2 ①):所有位姿上都整环切向、法矢朝下的环。
    std::size_t bottomRim = M;
    for (std::size_t j = 0; j < M; ++j) {
        if (std::fabs(rings[j].nr) > 1e-9 || rings[j].nz >= 0.0) continue;
        if (rings[j].r <= 1e-9) continue; // 轴心点环无面积,不能作为底面边界环
        bool allBottom = true;
        for (std::size_t i = 0; i < N; ++i) {
            if (env[i][j].kind != RingKind::BottomHalf) {
                allBottom = false;
                break;
            }
        }
        if (!allBottom) continue;
        if (bottomRim == M || rings[j].r > rings[bottomRim].r) bottomRim = j;
    }

    // 起点后区 / 终点前区：环之间按弧采样铺面。
    auto addCap = [&](std::size_t pi, bool front) {
        // 轴点(tip):第一个 r≈0 的环与下一个环之间用扇形。
        std::size_t first = 0;
        while (first < M && rings[first].r <= 1e-9) ++first;
        const bool tipIsBottomFace = bottomRim != M && first <= bottomRim;
        if (first > 0 && first < M && !tipIsBottomFace) {
            const Arc a1 = ringArc(env[pi][first], front);
            if (!a1.empty()) {
                const Vec3 tip = poses[pi].toolToWorld.transformPoint(
                    {0.0, 0.0, rings[0].z});
                const std::vector<Vec3> s1 = sampleArc(rings[first], poses[pi], a1, arcSamples);
                if (a1.full) {
                    for (std::size_t k = 0; k < s1.size(); ++k)
                        addTri(tip, s1[k], s1[(k + 1) % s1.size()]);
                } else {
                    for (std::size_t k = 0; k + 1 < s1.size(); ++k)
                        addTri(tip, s1[k], s1[k + 1]);
                }
            }
        }

        for (std::size_t j = first; j + 1 < M; ++j) {
            // 底面内部环对由底面扫描面覆盖,cap 只负责底面边界环与柱面/环面的衔接。
            if (bottomRim != M && j + 1 <= bottomRim) continue;
            Arc a0 = ringArc(env[pi][j], front);
            Arc a1 = ringArc(env[pi][j + 1], front);
            if (bottomRim != M && j == bottomRim) {
                // 底面边界环即使整体落在另一侧,也要与环面/柱面按同一角度范围
                // 衔接(该半边由底面扫描面与环面 cap 共享)。
                if (a0.empty() && !a1.empty()) {
                    a0.start = a1.start;
                    a0.len = a1.len;
                    a0.full = a1.full;
                } else if (!a0.empty() && a1.empty()) {
                    a1.start = a0.start;
                    a1.len = a0.len;
                    a1.full = a0.full;
                }
            }
            if (a0.empty() && a1.empty()) continue;
            if (a0.empty() || a1.empty()) {
                // 底面边界环在该区域不存在(切削面在另一侧)时,由底面扫描面补边;
                // 其余环的弧突然出现/消失属于拓扑异常,回退离散。
                const bool bottomSeam = bottomRim != M && j == bottomRim;
                if (!bottomSeam && rings[j].r > 1e-9 && rings[j + 1].r > 1e-9) {
                    out.fallbackRecommended = true;
                    out.fallbackReason = "cap arc appears/disappears between rings";
                    return;
                }
                continue;
            }
            const std::vector<Vec3> s0 = sampleArc(rings[j], poses[pi], a0, arcSamples);
            const std::vector<Vec3> s1 = sampleArc(rings[j + 1], poses[pi], a1, arcSamples);
            const std::size_t n = std::min(s0.size(), s1.size());
            if (a0.full && a1.full) {
                for (std::size_t k = 0; k < n; ++k) {
                    const std::size_t kn = (k + 1) % n;
                    addQuad(s0[k], s0[kn], s1[kn], s1[k]);
                }
            } else {
                for (std::size_t k = 0; k + 1 < n; ++k) {
                    addQuad(s0[k], s0[k + 1], s1[k + 1], s1[k]);
                }
            }
        }
    };
    addCap(0, false);       // 起点后区
    addCap(N - 1, true);    // 终点前区

    // 尖端包络带:球头刀尖若在包络线上,补齐 tip→第一非轴环的包络面。
    std::size_t firstRing = 0;
    while (firstRing < M && rings[firstRing].r <= 1e-9) ++firstRing;
    for (std::size_t i = 0; i + 1 < N && firstRing < M; ++i) {
        if (env[i][firstRing].kind != RingKind::Two ||
            env[i + 1][firstRing].kind != RingKind::Two) {
            continue;
        }
        const Vec3 tip0 =
            poses[i].toolToWorld.transformPoint({0.0, 0.0, rings[0].z});
        const Vec3 tip1 =
            poses[i + 1].toolToWorld.transformPoint({0.0, 0.0, rings[0].z});
        for (int b = 0; b < 2; ++b) {
            const double a0 = env[i][firstRing].th[b];
            const double a1 = env[i + 1][firstRing].th[b];
            addQuad(tip0, ringPoint(rings[firstRing], poses[i], a0),
                    ringPoint(rings[firstRing], poses[i + 1], a1), tip1);
        }
    }

    // 中间包络带:相邻位姿、相邻环的包络点放样。
    // 分支编号(0/1)由 solveRing 给出并已沿位姿序列连续化,这里不再按角度排序:
    // 按 normAngle 排序会在速度方向跨过 90°/270° 时把两个分支对调,导致包络带
    // 与 cap/底面共边错位(非流形)。
    auto envPoint = [&](std::size_t pi, std::size_t rj, int branch) {
        return ringPoint(rings[rj], poses[pi], env[pi][rj].th[branch]);
    };

    for (std::size_t i = 0; i + 1 < N; ++i) {
        for (std::size_t j = 0; j + 1 < M; ++j) {
            // 底面内部环对由底面扫描面覆盖。
            if (bottomRim != M && j + 1 <= bottomRim) continue;
            // 轴点环(r≈0)由 cap 的扇形处理,不参与包络带。
            if (rings[j].r <= 1e-9 || rings[j + 1].r <= 1e-9) continue;
            const RingEnv& e00 = env[i][j];
            const RingEnv& e01 = env[i][j + 1];
            const RingEnv& e10 = env[i + 1][j];
            const RingEnv& e11 = env[i + 1][j + 1];
            if (!isEnvelopeRing(e00.kind) || !isEnvelopeRing(e01.kind) ||
                !isEnvelopeRing(e10.kind) || !isEnvelopeRing(e11.kind)) {
                if (e00.kind == RingKind::All || e01.kind == RingKind::All ||
                    e10.kind == RingKind::All || e11.kind == RingKind::All) {
                    out.fallbackRecommended = true;
                    out.fallbackReason = "degenerate envelope ring (all tangential)";
                    return out;
                }
                // 整环前/后区(包络大圆未覆盖该纬度)由起点/终点 cap 覆盖,
                // 该环不参与中间包络带;若出现整环切向(All)则仍回退。
                continue;
            }
            for (int b = 0; b < 2; ++b) {
                const Vec3 p00 = envPoint(i, j, b);
                const Vec3 p01 = envPoint(i, j + 1, b);
                const Vec3 p10 = envPoint(i + 1, j, b);
                const Vec3 p11 = envPoint(i + 1, j + 1, b);
                addQuad(p00, p01, p11, p10);
            }
        }
    }

    // 底面扫描面(论文 2.2.2 ①):水平运动时底面整体切向,扫出胶囊形平面;
    // Z 向速度非零时底面扫出下包络面。两者都在 cap 之后补齐,使网格封闭。
    if (bottomRim != M) {
        const Ring& rim = rings[bottomRim];
        if (rim.r <= 1e-12) {
            out.fallbackRecommended = true;
            out.fallbackReason = "bottom face ring is degenerate";
            return out;
        }
        const int m = arcSamples;
        const bool flat = env[0][bottomRim].bottomFlat;
        const bool back = env[0][bottomRim].backFull;
        for (std::size_t i = 0; i < N; ++i) {
            const RingEnv& e = env[i][bottomRim];
            if (e.bottomFlat != flat || e.backFull != back) {
                out.fallbackRecommended = true;
                out.fallbackReason = "bottom face sweep changes mode along the segment";
                return out;
            }
        }
        // 底面处理假设底面在自身平面内滑动(3 轴)。刀具姿态变化时旋转速度项
        // ω×p 未被计入 → 回退离散。
        {
            const Vec3 axis0 = poses.front().toolAxis.normalized();
            for (const ToolPose& pose : poses) {
                if (pose.toolAxis.normalized().dot(axis0) < 1.0 - 1e-9) {
                    out.fallbackRecommended = true;
                    out.fallbackReason = "bottom face sweep with rotating tool axis";
                    return out;
                }
            }
        }
        auto arcPts = [&](std::size_t pi, int which) {
            Arc a;
            a.start = env[pi][bottomRim].th[which];
            a.len = kHalfPi * 2.0;
            return sampleArc(rim, poses[pi], a, m);
        };
        // 半圆盘:以弧端点为扇形中心三角化,边界 = 弧 + 直径弦。
        auto addHalfDisk = [&](const std::vector<Vec3>& arc) {
            for (std::size_t k = 1; k + 1 < arc.size(); ++k) {
                addTri(arc.front(), arc[k + 1], arc[k]);
            }
        };
        // 四边形折叠检测:①同一个四边形两个三角形法矢反向 → 蝴蝶结(自交);
        // ②沿轨迹方向,相邻四边形的法矢反向 → 条带折返。规则曲面的法矢会随
        // 方位角转动,因此只沿轨迹(相同采样序号)比较,不与全局参考比较。
        auto quadNormal = [](const Vec3& a, const Vec3& b, const Vec3& c) {
            return (b - a).cross(c - a);
        };
        auto quadOk = [&](const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d,
                          Vec3& out) -> bool {
            const Vec3 n1 = quadNormal(a, b, c);
            const Vec3 n2 = quadNormal(a, c, d);
            if (n1.lengthSq() <= 1e-24 || n2.lengthSq() <= 1e-24) return false;
            if (n1.dot(n2) <= 0.0) return false; // 蝴蝶结
            out = n1.normalized();
            return true;
        };

        if (flat) {
            // 底面 = 两条切点链之间的条带 + 起/终点半圆盘。
            std::vector<Vec3> sideA(N), sideB(N);
            for (std::size_t i = 0; i < N; ++i) {
                sideA[i] = ringPoint(rim, poses[i], env[i][bottomRim].th[0]);
                sideB[i] = ringPoint(rim, poses[i], env[i][bottomRim].th[1]);
            }
            Vec3 prevN;
            bool havePrev = false;
            for (std::size_t i = 0; i + 1 < N; ++i) {
                Vec3 n;
                if (!quadOk(sideA[i], sideA[i + 1], sideB[i + 1], sideB[i], n) ||
                    (havePrev && n.dot(prevN) <= 0.0)) {
                    out.fallbackRecommended = true;
                    out.fallbackReason = "bottom footprint folds back on itself";
                    return out;
                }
                prevN = n;
                havePrev = true;
                addQuad(sideA[i], sideA[i + 1], sideB[i + 1], sideB[i]);
            }
            addHalfDisk(arcPts(0, 0));     // 起点后区半圆盘
            addHalfDisk(arcPts(N - 1, 1)); // 终点前区半圆盘
        } else {
            // Z 向速度非零:底面沿轨迹扫出的下包络面 = 未被 cap 覆盖的半圆带。
            // 该半圆带以底面 ±90°(相对水平速度)为边界,只有当底面外侧接的是
            // 竖直侧壁(n_z≈0)时才与侧壁包络角域一致;圆角/锥度底边的近底面环
            // 整体落入前/后区、角域不同,无法共边闭合 → 回退离散。
            if (bottomRim + 1 >= M || std::fabs(rings[bottomRim + 1].nz) > 1e-6) {
                out.fallbackRecommended = true;
                out.fallbackReason = "slanted bottom sweep with a round bottom edge";
                return out;
            }
            const int which = back ? 1 : 0;
            std::vector<std::vector<Vec3>> arcs(N);
            for (std::size_t i = 0; i < N; ++i) arcs[i] = arcPts(i, which);
            const std::size_t perArc =
                arcs.empty() ? 0 : arcs.front().size();
            std::vector<Vec3> prevRow;
            for (std::size_t i = 0; i + 1 < N; ++i) {
                if (arcs[i].size() != arcs[i + 1].size()) break;
                std::vector<Vec3> row(perArc);
                for (std::size_t k = 0; k + 1 < arcs[i].size(); ++k) {
                    Vec3 n;
                    if (!quadOk(arcs[i][k], arcs[i][k + 1], arcs[i + 1][k + 1],
                                arcs[i + 1][k], n)) {
                        out.fallbackRecommended = true;
                        out.fallbackReason = "bottom sweep surface folds back on itself";
                        return out;
                    }
                    if (prevRow.size() == perArc && n.dot(prevRow[k]) <= 0.0) {
                        out.fallbackRecommended = true;
                        out.fallbackReason = "bottom sweep surface folds back on itself";
                        return out;
                    }
                    row[k] = n;
                    addQuad(arcs[i][k], arcs[i][k + 1], arcs[i + 1][k + 1],
                            arcs[i + 1][k]);
                }
                prevRow = std::move(row);
            }
            // cap 侧的整盘:两个半圆盘(一半接包络带,另一半接柱面 cap)。
            const std::size_t pi = back ? 0 : N - 1;
            addHalfDisk(arcPts(pi, 0));
            addHalfDisk(arcPts(pi, 1));
        }
    }

    if (out.mesh.vertices.empty() || out.mesh.triangles.empty()) {
        out.fallbackRecommended = true;
        out.fallbackReason = "swept volume mesh is empty";
        return out;
    }
    if (cfg_.capTop && topCapNeeded(poses)) {
        const Ring& topRing = rings.back();
        std::string capReason;
        if (!capOpenTopBoundary(out, poses, topRing.r, topRing.z, capReason)) {
            out.fallbackRecommended = true;
            out.fallbackReason = "top cap: " + capReason;
            return out;
        }
    }

    SurfaceMesh sm;
    sm.positions = out.mesh.vertices;
    sm.triangles = out.mesh.triangles;
    sm.updateBounds();
    const MeshValidationReport report = validateMesh(sm, GeometryTolerance{});
    if (report.degenerateTriangles > 0 || report.duplicateFaces > 0 ||
        report.nonManifoldEdges > 0) {
        out.fallbackRecommended = true;
        out.fallbackReason = "swept volume mesh is non-manifold or degenerate";
        return out;
    }

    std::map<std::uint64_t, int> edgeCount;
    for (const auto& t : out.mesh.triangles) {
        for (int e = 0; e < 3; ++e) {
            std::uint32_t a = t[e], b = t[(e + 1) % 3];
            if (a > b) std::swap(a, b);
            ++edgeCount[(static_cast<std::uint64_t>(a) << 32) | b];
        }
    }
    // 开放边界只允许出现在刀具顶部环(顶部面被有意省略,应高于毛坯)。
    const Ring& topRing = rings.back();
    auto onTopRing = [&](const Vec3& p) {
        for (const ToolPose& pose : poses) {
            const Vec3 l = pose.toolToWorld.inverseRigid().transformPoint(p);
            if (std::fabs(l.z - topRing.z) <= 1e-4 &&
                std::fabs(std::hypot(l.x, l.y) - topRing.r) <= 1e-4) {
                return true;
            }
        }
        return false;
    };
    std::size_t openNotTop = 0;
    for (const auto& kv : edgeCount) {
        if (kv.second != 1) continue;
        const std::uint32_t a = static_cast<std::uint32_t>(kv.first >> 32);
        const std::uint32_t b = static_cast<std::uint32_t>(kv.first & 0xffffffffu);
        if (!onTopRing(out.mesh.vertices[a]) || !onTopRing(out.mesh.vertices[b])) {
            ++openNotTop;
        }
    }
    out.closed = report.watertight;
    if (openNotTop > 0 || (cfg_.requireClosed && !out.closed)) {
        out.fallbackRecommended = true;
        out.fallbackReason = "swept volume mesh is open below its top";
        return out;
    }
    if (!out.closed) {
        out.warnings.push_back("swept volume is open at the top (allowed above stock)");
    }
    return out;
}

} // namespace camx::sim
