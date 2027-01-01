#include "Sim/Render/stock_display_mesh.h"
#include "Sim/Render/chunk_edge_stitch.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <unordered_map>
#include <utility>
#include <vector>

#if defined(CAMX_HAS_CGAL) && CAMX_HAS_CGAL
#include <CGAL/Constrained_Delaunay_triangulation_2.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#endif

namespace camx::sim {
namespace {

double component(const Vec3& v, int axis) {
    return axis == 0 ? v.x : (axis == 1 ? v.y : v.z);
}

std::vector<Vec3> clipToChunk(const std::vector<Vec3>& poly, const Aabb& box) {
    std::vector<Vec3> in = poly;
    std::vector<Vec3> out;
    const double eps = 1e-9;
    for (int axis = 0; axis < 3; ++axis) {
        const double lo = component(box.min, axis);
        const double hi = component(box.max, axis);
        for (int side = 0; side < 2; ++side) {
            const bool greater = side == 0;
            const double d = greater ? lo : hi;
            out.clear();
            if (in.empty()) break;
            for (std::size_t i = 0; i < in.size(); ++i) {
                const Vec3& a = in[i];
                const Vec3& b = in[(i + 1) % in.size()];
                const double va = component(a, axis);
                const double vb = component(b, axis);
                const bool ain = greater ? va >= d - eps : va <= d + eps;
                const bool bin = greater ? vb >= d - eps : vb <= d + eps;
                if (ain) out.push_back(a);
                if (ain != bin) {
                    const double denom = vb - va;
                    if (std::fabs(denom) > 1e-18) {
                        const double t = (d - va) / denom;
                        Vec3 p = a + (b - a) * t;
                        if (axis == 0) p.x = d;
                        if (axis == 1) p.y = d;
                        if (axis == 2) p.z = d;
                        out.push_back(p);
                    }
                }
            }
            in.swap(out);
        }
    }
    return in;
}

void addTri(ChunkMesh& mesh, const Vec3& a, const Vec3& b, const Vec3& c,
            const Vec3& n) {
    const std::uint32_t base = static_cast<std::uint32_t>(mesh.vertices.size());
    const float nx = static_cast<float>(n.x);
    const float ny = static_cast<float>(n.y);
    const float nz = static_cast<float>(n.z);
    mesh.vertices.push_back({static_cast<float>(a.x), static_cast<float>(a.y),
                             static_cast<float>(a.z), nx, ny, nz});
    mesh.vertices.push_back({static_cast<float>(b.x), static_cast<float>(b.y),
                             static_cast<float>(b.z), nx, ny, nz});
    mesh.vertices.push_back({static_cast<float>(c.x), static_cast<float>(c.y),
                             static_cast<float>(c.z), nx, ny, nz});
    mesh.indices.push_back(base);
    mesh.indices.push_back(base + 1);
    mesh.indices.push_back(base + 2);
}

// 判断 stockMesh 是否恰为 stockBounds 对应的轴对齐长方体表面（6 个面面积守恒）。
bool isAxisAlignedBoxSurface(const TriMesh& mesh, const Aabb& box) {
    if (mesh.vertices.empty() || mesh.triangles.empty() || box.empty()) return false;
    const Vec3 ext = box.max - box.min;
    if (!(ext.x > 0.0) || !(ext.y > 0.0) || !(ext.z > 0.0)) return false;
    const double scale = std::max({1.0, std::fabs(box.min.x), std::fabs(box.min.y),
                                   std::fabs(box.min.z), std::fabs(box.max.x),
                                   std::fabs(box.max.y), std::fabs(box.max.z)});
    const double eps = 1e-5 * scale;
    const auto on = [eps](double v, double plane) {
        return std::fabs(v - plane) <= eps;
    };
    const auto inBox = [&](const Vec3& p) {
        return p.x >= box.min.x - eps && p.x <= box.max.x + eps &&
               p.y >= box.min.y - eps && p.y <= box.max.y + eps &&
               p.z >= box.min.z - eps && p.z <= box.max.z + eps;
    };
    const auto onPlane = [&](double va, double vb, double vc, double plane) {
        return on(va, plane) && on(vb, plane) && on(vc, plane);
    };
    const std::size_t vCount = mesh.vertices.size();
    double areas[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}; // +X,-X,+Y,-Y,+Z,-Z
    for (const auto& t : mesh.triangles) {
        if (t[0] >= vCount || t[1] >= vCount || t[2] >= vCount) return false;
        const Vec3& a = mesh.vertices[t[0]];
        const Vec3& b = mesh.vertices[t[1]];
        const Vec3& c = mesh.vertices[t[2]];
        if (!inBox(a) || !inBox(b) || !inBox(c)) return false;
        const Vec3 n = (b - a).cross(c - a);
        const double len = n.length();
        if (!(len > 1e-12)) continue;
        const double area = 0.5 * len;
        const Vec3 u = n * (1.0 / len);
        int side = -1;
        if (std::fabs(u.x) > 0.999) {
            if (onPlane(a.x, b.x, c.x, box.max.x)) side = 0;
            else if (onPlane(a.x, b.x, c.x, box.min.x)) side = 1;
        } else if (std::fabs(u.y) > 0.999) {
            if (onPlane(a.y, b.y, c.y, box.max.y)) side = 2;
            else if (onPlane(a.y, b.y, c.y, box.min.y)) side = 3;
        } else if (std::fabs(u.z) > 0.999) {
            if (onPlane(a.z, b.z, c.z, box.max.z)) side = 4;
            else if (onPlane(a.z, b.z, c.z, box.min.z)) side = 5;
        }
        if (side < 0) return false;
        areas[side] += area;
    }
    const double targets[6] = {ext.y * ext.z, ext.y * ext.z, ext.x * ext.z,
                               ext.x * ext.z, ext.x * ext.y, ext.x * ext.y};
    for (int i = 0; i < 6; ++i) {
        if (std::fabs(areas[i] - targets[i]) > 1e-4 * targets[i] + 1e-9)
            return false;
    }
    return true;
}

// 轴对齐长方体毛坯直接按 tile 生成统一的两三角形面片（顶/底各 2 三角形，
// 仅毛坯外边界 tile 生成对应侧面），避免裁剪全局大三角形产生斜跨 tile 的杂乱剖分。
std::map<ChunkCoord, ChunkMesh> buildRegularBoxTileMeshes(const Aabb& box,
                                                         double chunkSize) {
    std::map<ChunkCoord, ChunkMesh> out;
    const double width = box.max.x - box.min.x;
    const double height = box.max.y - box.min.y;
    if (!(width > 0.0) || !(height > 0.0) || !(box.max.z > box.min.z) ||
        !(chunkSize > 0.0))
        return out;
    const int nx = std::max(
        1, static_cast<int>(std::ceil(width / chunkSize - 1e-9)));
    const int ny = std::max(
        1, static_cast<int>(std::ceil(height / chunkSize - 1e-9)));
    const auto quad = [](ChunkMesh& mesh, const Vec3& a, const Vec3& b,
                         const Vec3& c, const Vec3& d, const Vec3& n) {
        addTri(mesh, a, b, c, n);
        addTri(mesh, a, c, d, n);
    };
    for (int j = 0; j < ny; ++j) {
        const double y0 = box.min.y + static_cast<double>(j) * chunkSize;
        const double y1 = std::min(box.max.y, y0 + chunkSize);
        if (!(y1 > y0)) continue;
        for (int i = 0; i < nx; ++i) {
            const double x0 = box.min.x + static_cast<double>(i) * chunkSize;
            const double x1 = std::min(box.max.x, x0 + chunkSize);
            if (!(x1 > x0)) continue;
            ChunkMesh& mesh = out[ChunkCoord{i, j, 0}];
            mesh.bounds = box;
            mesh.stockTile = true;
            quad(mesh, {x0, y0, box.max.z}, {x1, y0, box.max.z},
                 {x1, y1, box.max.z}, {x0, y1, box.max.z}, {0.0, 0.0, 1.0});
            quad(mesh, {x0, y0, box.min.z}, {x0, y1, box.min.z},
                 {x1, y1, box.min.z}, {x1, y0, box.min.z}, {0.0, 0.0, -1.0});
            if (i == 0)
                quad(mesh, {x0, y0, box.min.z}, {x0, y0, box.max.z},
                     {x0, y1, box.max.z}, {x0, y1, box.min.z}, {-1.0, 0.0, 0.0});
            if (i == nx - 1)
                quad(mesh, {x1, y0, box.min.z}, {x1, y1, box.min.z},
                     {x1, y1, box.max.z}, {x1, y0, box.max.z}, {1.0, 0.0, 0.0});
            if (j == 0)
                quad(mesh, {x0, y0, box.min.z}, {x1, y0, box.min.z},
                     {x1, y0, box.max.z}, {x0, y0, box.max.z}, {0.0, -1.0, 0.0});
            if (j == ny - 1)
                quad(mesh, {x0, y1, box.min.z}, {x0, y1, box.max.z},
                     {x1, y1, box.max.z}, {x1, y1, box.min.z}, {0.0, 1.0, 0.0});
        }
    }
    return out;
}

} // namespace

TriMesh makeBoxStockMesh(const Aabb& box) {
    TriMesh m;
    const Vec3 p000{box.min.x, box.min.y, box.min.z};
    const Vec3 p100{box.max.x, box.min.y, box.min.z};
    const Vec3 p010{box.min.x, box.max.y, box.min.z};
    const Vec3 p110{box.max.x, box.max.y, box.min.z};
    const Vec3 p001{box.min.x, box.min.y, box.max.z};
    const Vec3 p101{box.max.x, box.min.y, box.max.z};
    const Vec3 p011{box.min.x, box.max.y, box.max.z};
    const Vec3 p111{box.max.x, box.max.y, box.max.z};
    const auto quad = [&m](const Vec3& a, const Vec3& b, const Vec3& c,
                           const Vec3& d) {
        const std::uint32_t i = static_cast<std::uint32_t>(m.vertices.size());
        m.vertices.insert(m.vertices.end(), {a, b, c, d});
        m.triangles.push_back({i, i + 1, i + 2});
        m.triangles.push_back({i, i + 2, i + 3});
    };
    quad(p000, p001, p011, p010); // -X
    quad(p100, p110, p111, p101); // +X
    quad(p000, p100, p101, p001); // -Y
    quad(p010, p011, p111, p110); // +Y
    quad(p000, p010, p110, p100); // -Z
    quad(p001, p101, p111, p011); // +Z
    return m;
}

namespace {

// 轴对齐长方体毛坯按 3D Chunk 直接生成表面面片：每个面在 Chunk 内统一 2 个三角形，
// 避免裁剪全局大三角形产生的斜跨 Chunk 碎面。边的 Chunk 键保持与原三角形包围盒
// 分块一致（零面积边界 patch 直接跳过）。
std::map<ChunkCoord, ChunkMesh> buildRegularBoxChunkMeshes(const Aabb& box,
                                                           const Vec3& origin,
                                                           double chunkSize) {
    std::map<ChunkCoord, ChunkMesh> out;
    if (chunkSize <= 0.0 || box.empty()) return out;
    const Vec3 ext = box.max - box.min;
    if (!(ext.x > 0.0) || !(ext.y > 0.0) || !(ext.z > 0.0)) return out;
    const double scale = std::max({1.0, std::fabs(box.min.x), std::fabs(box.min.y),
                                   std::fabs(box.min.z), std::fabs(box.max.x),
                                   std::fabs(box.max.y), std::fabs(box.max.z)});
    const double eps = 1e-9 * scale;

    const auto emitFace = [&](int axis, bool positive) {
        const double coord = positive ? box.max[axis] : box.min[axis];
        const int nKey = static_cast<int>(
            std::floor((coord - origin[axis]) / chunkSize));
        int uAxis = 0;
        int vAxis = 1;
        if (axis == 0) {
            uAxis = 1;
            vAxis = 2;
        } else if (axis == 1) {
            uAxis = 0;
            vAxis = 2;
        }
        const double uMin = box.min[uAxis];
        const double uMax = box.max[uAxis];
        const double vMin = box.min[vAxis];
        const double vMax = box.max[vAxis];
        const int u0 = static_cast<int>(
            std::floor((uMin - origin[uAxis]) / chunkSize));
        const int u1 = static_cast<int>(
            std::floor((uMax - origin[uAxis]) / chunkSize));
        const int v0 = static_cast<int>(
            std::floor((vMin - origin[vAxis]) / chunkSize));
        const int v1 = static_cast<int>(
            std::floor((vMax - origin[vAxis]) / chunkSize));
        Vec3 normal{0.0, 0.0, 0.0};
        normal[axis] = positive ? 1.0 : -1.0;
        for (int iv = v0; iv <= v1; ++iv) {
            const double cv0 = origin[vAxis] + static_cast<double>(iv) * chunkSize;
            const double va = std::max(vMin, cv0);
            const double vb = std::min(vMax, cv0 + chunkSize);
            if (!(vb - va > eps)) continue;
            for (int iu = u0; iu <= u1; ++iu) {
                const double cu0 = origin[uAxis] + static_cast<double>(iu) * chunkSize;
                const double ua = std::max(uMin, cu0);
                const double ub = std::min(uMax, cu0 + chunkSize);
                if (!(ub - ua > eps)) continue;
                int keys[3] = {0, 0, 0};
                keys[axis] = nKey;
                keys[uAxis] = iu;
                keys[vAxis] = iv;
                const ChunkCoord key{keys[0], keys[1], keys[2]};
                ChunkMesh& mesh = out[key];
                mesh.stockTile = true;
                const Vec3 cmin{origin.x + static_cast<double>(keys[0]) * chunkSize,
                                origin.y + static_cast<double>(keys[1]) * chunkSize,
                                origin.z + static_cast<double>(keys[2]) * chunkSize};
                mesh.bounds = Aabb{cmin, {cmin.x + chunkSize, cmin.y + chunkSize,
                                          cmin.z + chunkSize}};
                Vec3 a;
                Vec3 b;
                Vec3 c;
                Vec3 d;
                if (axis == 2) { // XY 面：u=x, v=y
                    const double x0 = ua, x1 = ub, y0 = va, y1 = vb, z = coord;
                    if (positive) {
                        a = {x0, y0, z}; b = {x1, y0, z};
                        c = {x1, y1, z}; d = {x0, y1, z};
                    } else {
                        a = {x0, y0, z}; b = {x0, y1, z};
                        c = {x1, y1, z}; d = {x1, y0, z};
                    }
                } else if (axis == 0) { // YZ 面：u=y, v=z
                    const double y0 = ua, y1 = ub, z0 = va, z1 = vb, x = coord;
                    if (positive) {
                        a = {x, y0, z0}; b = {x, y1, z0};
                        c = {x, y1, z1}; d = {x, y0, z1};
                    } else {
                        a = {x, y0, z0}; b = {x, y0, z1};
                        c = {x, y1, z1}; d = {x, y1, z0};
                    }
                } else { // XZ 面：u=x, v=z
                    const double x0 = ua, x1 = ub, z0 = va, z1 = vb, y = coord;
                    if (positive) {
                        a = {x0, y, z0}; b = {x0, y, z1};
                        c = {x1, y, z1}; d = {x1, y, z0};
                    } else {
                        a = {x0, y, z0}; b = {x1, y, z0};
                        c = {x1, y, z1}; d = {x0, y, z1};
                    }
                }
                addTri(mesh, a, b, c, normal);
                addTri(mesh, a, c, d, normal);
            }
        }
    };
    for (int axis = 0; axis < 3; ++axis) {
        emitFace(axis, false);
        emitFace(axis, true);
    }
    return out;
}

struct StockFragment {
    std::vector<Vec3> poly;
    Vec3 normal;
    bool unclipped = false; // 原三角形完全位于当前分块内（未被分块平面裁剪）
};

struct StockRegion {
    Aabb bounds;
    std::vector<StockFragment> fragments;
};

// 去掉连续重复点、共线中间点，让相邻三角形裁剪后共享的边端点一致，便于抵消内部边。
std::vector<Vec3> simplifyPolygon(const std::vector<Vec3>& in, double eps) {
    std::vector<Vec3> p;
    p.reserve(in.size());
    const double eps2 = eps * eps;
    for (const Vec3& v : in) {
        if (p.empty() || (v - p.back()).lengthSq() > eps2) p.push_back(v);
    }
    if (p.size() > 1 && (p.front() - p.back()).lengthSq() <= eps2) p.pop_back();
    if (p.size() < 3) return {};
    bool changed = true;
    while (changed && p.size() >= 3) {
        changed = false;
        for (std::size_t i = 0; i < p.size() && p.size() >= 3;) {
            const Vec3& a = p[(i + p.size() - 1) % p.size()];
            const Vec3& b = p[i];
            const Vec3& c = p[(i + 1) % p.size()];
            const Vec3 ac = c - a;
            const double acLen = ac.length();
            if (acLen <= eps) {
                p.erase(p.begin() + static_cast<std::ptrdiff_t>(i));
                changed = true;
                continue;
            }
            const bool between = (b - a).dot(c - b) >= -eps2;
            const double dist = (b - a).cross(ac).length() / acLen;
            if (between && dist <= eps) {
                p.erase(p.begin() + static_cast<std::ptrdiff_t>(i));
                changed = true;
                continue;
            }
            ++i;
        }
    }
    if (p.size() < 3) return {};
    return p;
}

double coordinateScale(const Aabb& box) {
    return std::max({1.0, std::fabs(box.min.x), std::fabs(box.min.y),
                     std::fabs(box.min.z), std::fabs(box.max.x),
                     std::fabs(box.max.y), std::fabs(box.max.z)});
}

// 扇出起点：近水平面按 (x,y) 取左下角，与长方体顶/底面统一对角线一致；
// 近竖直面按最低 Z 再水平坐标取点，使直壁对角线统一从下沿连到上沿。
bool canonicalStartLess(const Vec3& a, const Vec3& b, const Vec3& n) {
    const double ax = std::fabs(n.x);
    const double ay = std::fabs(n.y);
    const double az = std::fabs(n.z);
    if (az >= ax && az >= ay) {
        if (a.x != b.x) return a.x < b.x;
        if (a.y != b.y) return a.y < b.y;
        return a.z < b.z;
    }
    if (a.z != b.z) return a.z < b.z;
    if (a.x != b.x) return a.x < b.x;
    return a.y < b.y;
}

// 把同一块内共面的裁剪碎片合并：抵消内部共享边得到外边界环，再按统一规则重新剖分，
// 避免原始 STL 的任意三角剖分在分块内留下交叉的斜边。
void buildRegionMesh(const StockRegion& region, double chunkSize, double coordScale,
                     ChunkMesh& mesh) {
    mesh.bounds = region.bounds;
    const std::vector<StockFragment>& frags = region.fragments;
    if (frags.empty()) return;
    const double geomScale = std::max(chunkSize, coordScale);
    const double weldEps = std::max(1e-7, geomScale * 1e-6);
    // 仅当本块所有碎片都未被分块平面裁剪（整块都是原始完整三角形，如单块
    // 近平面毛坯）时才允许近共面合并；一旦存在跨块裁剪的碎片，分块边界上的
    // 简化/归组差异会在相邻块之间留下 T 型接缝/漏洞，此时只合并严格共面碎片。
    bool allUnclipped = true;
    for (const StockFragment& f : frags)
        if (!f.unclipped) { allUnclipped = false; break; }
    const double planeTol = allUnclipped ? std::max(0.1, chunkSize * 0.025)
                                         : std::max(1e-5, chunkSize * 1e-7);
    const double normalDotTol = allUnclipped ? 0.9995 : 0.999999;


    struct PlaneGroup {
        Vec3 n;
        double d;
        std::vector<int> frags;
    };
    struct BucketKey {
        long long nx, ny, nz;
        bool operator==(const BucketKey& o) const {
            return nx == o.nx && ny == o.ny && nz == o.nz;
        }
    };
    struct BucketKeyHash {
        std::size_t operator()(const BucketKey& k) const {
            std::uint64_t h = 1469598103934665603ull;
            const std::int64_t vals[3] = {k.nx, k.ny, k.nz};
            for (std::int64_t v : vals) {
                h ^= static_cast<std::uint64_t>(v);
                h *= 1099511628211ull;
            }
            return static_cast<std::size_t>(h);
        }
    };
    // 严格模式下法向容差仅 0.08°：使用细粒度法向分箱(±1 邻格即可覆盖数值误差)，
    // 避免每片碎片做 250 次哈希查询拖慢大毛坯初始化；近共面模式保持原粗分箱搜索。
    const double qN = allUnclipped ? 0.5 : 0.01;
    const int nRadius = allUnclipped ? 2 : 1;
    auto canonicalNormal = [](const Vec3& n) {
        if (n.x > 1e-9 || (std::fabs(n.x) <= 1e-9 && n.y > 1e-9) ||
            (std::fabs(n.x) <= 1e-9 && std::fabs(n.y) <= 1e-9 && n.z >= 0.0))
            return n;
        return n * -1.0;
    };
    auto bucketOf = [&](const Vec3& n, int ox, int oy, int oz) {
        const Vec3 c = canonicalNormal(n);
        return BucketKey{static_cast<long long>(std::llround(c.x / qN)) + ox,
                         static_cast<long long>(std::llround(c.y / qN)) + oy,
                         static_cast<long long>(std::llround(c.z / qN)) + oz};
    };
    std::unordered_map<BucketKey, std::vector<int>, BucketKeyHash> buckets;
    std::vector<PlaneGroup> groups;
    for (int fi = 0; fi < static_cast<int>(frags.size()); ++fi) {
        const StockFragment& f = frags[fi];
        const Vec3 n = f.normal;
        int match = -1;
        double best = 1e100;
        for (int ox = -nRadius; ox <= nRadius && match < 0; ++ox)
            for (int oy = -nRadius; oy <= nRadius && match < 0; ++oy)
                for (int oz = -nRadius; oz <= nRadius && match < 0; ++oz) {
                    const auto bit = buckets.find(bucketOf(n, ox, oy, oz));
                    if (bit == buckets.end()) continue;
                    for (int gi : bit->second) {
                        const PlaneGroup& g = groups[gi];
                        const double dot = n.dot(g.n);
                        if (std::fabs(dot) < normalDotTol) continue;
                        double maxResidual = 0.0;
                        for (const Vec3& v : f.poly) {
                            maxResidual = std::max(
                                maxResidual, std::fabs(g.n.dot(v) - g.d));
                            if (maxResidual > planeTol) break;
                        }
                        if (maxResidual > planeTol) continue;
                        const double score =
                            maxResidual / planeTol + (1.0 - std::fabs(dot));
                        if (score < best) {
                            best = score;
                            match = gi;
                        }
                    }
                }
        if (match < 0) {
            match = static_cast<int>(groups.size());
            const double d = n.dot(f.poly.front());
            groups.push_back(PlaneGroup{n, d, {}});
            buckets[bucketOf(n, 0, 0, 0)].push_back(match);
        }
        groups[match].frags.push_back(fi);
    }

    for (const PlaneGroup& g : groups) {
        const Vec3 n = g.n;
        int posCount = 0;
        int negCount = 0;
        bool firstPositive = true;
        for (std::size_t i = 0; i < g.frags.size(); ++i) {
            const bool pos = frags[g.frags[i]].normal.dot(n) >= 0.0;
            if (i == 0) firstPositive = pos;
            if (pos)
                ++posCount;
            else
                ++negCount;
        }
        const bool keepCanonical =
            posCount > negCount || (posCount == negCount && firstPositive);
        const Vec3 outN = keepCanonical ? n : n * -1.0;
        const Vec3 ref =
            std::fabs(n.x) < 0.9 ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 1.0, 0.0};
        Vec3 U = ref.cross(n);
        const double ul = U.length();
        if (!(ul > 1e-12)) continue;
        U = U * (1.0 / ul);
        const Vec3 V = n.cross(U);
        const auto project2 = [&](const Vec3& p) {
            return std::pair<double, double>{p.dot(U), p.dot(V)};
        };
        const auto signedArea2 = [&](const std::vector<std::pair<double, double>>& p) {
            double a = 0.0;
            for (std::size_t i = 0; i < p.size(); ++i) {
                const auto& q = p[(i + 1) % p.size()];
                a += p[i].first * q.second - q.first * p[i].second;
            }
            return a;
        };

        // 凸多边形按固定对角方向扇出：从固定基准顶点开始，与长方体分块一致。
        const auto emitConvexPolygon = [&](const std::vector<Vec3>& pts) {
            const std::size_t count = pts.size();
            if (count < 3) return;
            std::vector<std::pair<double, double>> p2;
            p2.reserve(count);
            for (const Vec3& p : pts) p2.push_back(project2(p));
            double area = signedArea2(p2);
            if (std::fabs(area) <= 1e-12) return;
            std::vector<Vec3> ccw = pts;
            if (area < 0.0) std::reverse(ccw.begin(), ccw.end());
            std::size_t start = 0;
            for (std::size_t i = 1; i < count; ++i) {
                if (canonicalStartLess(ccw[i], ccw[start], n)) start = i;
            }
            for (std::size_t k = 1; k + 1 < count; ++k) {
                const Vec3& a = ccw[start];
                const Vec3& b = ccw[(start + k) % count];
                const Vec3& c = ccw[(start + k + 1) % count];
                if ((b - a).cross(c - a).dot(outN) < 0.0)
                    addTri(mesh, a, c, b, outN);
                else
                    addTri(mesh, a, b, c, outN);
            }
        };

        const auto emitFallback = [&]() {
            for (int fi : g.frags) emitConvexPolygon(frags[fi].poly);
        };
        if (g.frags.size() == 1) {
            emitFallback();
            continue;
        }

        struct WVert {
            Vec3 p;
            double u;
            double v;
        };
        std::vector<WVert> verts;
        struct GridKey {
            long long x, y;
            bool operator==(const GridKey& o) const {
                return x == o.x && y == o.y;
            }
        };
        struct GridKeyHash {
            std::size_t operator()(const GridKey& k) const {
                return static_cast<std::size_t>(
                    static_cast<std::uint64_t>(k.x) * 0x9e3779b185ebca87ull ^
                    static_cast<std::uint64_t>(k.y));
            }
        };
        std::unordered_map<GridKey, std::vector<int>, GridKeyHash> grid;
        const double cell = std::max(weldEps, 1e-9);
        const double weld2 = weldEps * weldEps;
        const auto vertexId = [&](const Vec3& p, double u, double v) {
            const long long gx =
                static_cast<long long>(std::floor(u / cell));
            const long long gy =
                static_cast<long long>(std::floor(v / cell));
            for (int dx = -1; dx <= 1; ++dx)
                for (int dy = -1; dy <= 1; ++dy) {
                    const auto it =
                        grid.find(GridKey{gx + dx, gy + dy});
                    if (it == grid.end()) continue;
                    for (int id : it->second) {
                        const double du = verts[id].u - u;
                        const double dv = verts[id].v - v;
                        if (du * du + dv * dv <= weld2) return id;
                    }
                }
            const int id = static_cast<int>(verts.size());
            verts.push_back(WVert{p, u, v});
            grid[GridKey{gx, gy}].push_back(id);
            return id;
        };
        const auto simplifyIds = [&](std::vector<int>& ids, double tol) {
            const double tol2 = tol * tol;
            bool changed = true;
            while (changed && ids.size() >= 3) {
                changed = false;
                for (std::size_t i = 0; i < ids.size() && ids.size() >= 3;) {
                    const WVert& a = verts[ids[(i + ids.size() - 1) % ids.size()]];
                    const WVert& b = verts[ids[i]];
                    const WVert& c = verts[ids[(i + 1) % ids.size()]];
                    const double abx = b.u - a.u;
                    const double aby = b.v - a.v;
                    const double acx = c.u - a.u;
                    const double acy = c.v - a.v;
                    const double acLen = std::sqrt(acx * acx + acy * acy);
                    if (acLen <= tol) {
                        ids.erase(ids.begin() + static_cast<std::ptrdiff_t>(i));
                        changed = true;
                        continue;
                    }
                    const double bcx = c.u - b.u;
                    const double bcy = c.v - b.v;
                    const double between = abx * bcx + aby * bcy;
                    const double dist =
                        std::fabs(abx * acy - aby * acx) / acLen;
                    if (between >= -tol2 && dist <= tol) {
                        ids.erase(ids.begin() + static_cast<std::ptrdiff_t>(i));
                        changed = true;
                        continue;
                    }
                    ++i;
                }
            }
        };

        std::map<std::pair<int, int>, int> net;
        for (int fi : g.frags) {
            const std::vector<Vec3>& poly = frags[fi].poly;
            if (poly.size() < 3) continue;
            std::vector<std::pair<double, double>> p2;
            p2.reserve(poly.size());
            for (const Vec3& p : poly) p2.push_back(project2(p));
            double area = signedArea2(p2);
            if (std::fabs(area) <= 1e-12) continue;
            std::vector<Vec3> pts = poly;
            if (area < 0.0) {
                std::reverse(pts.begin(), pts.end());
                std::reverse(p2.begin(), p2.end());
            }
            std::vector<int> ids;
            ids.reserve(pts.size());
            for (std::size_t i = 0; i < pts.size(); ++i) {
                const int id = vertexId(pts[i], p2[i].first, p2[i].second);
                if (ids.empty() || ids.back() != id) ids.push_back(id);
            }
            if (ids.size() > 1 && ids.front() == ids.back()) ids.pop_back();
            simplifyIds(ids, weldEps);
            if (ids.size() < 3) continue;
            for (std::size_t i = 0; i < ids.size(); ++i) {
                const int u = ids[i];
                const int v = ids[(i + 1) % ids.size()];
                if (u == v) continue;
                const std::pair<int, int> key{
                    std::min(u, v), std::max(u, v)};
                net[key] += (u < v ? 1 : -1);
            }
        }

        bool valid = true;
        std::vector<std::pair<int, int>> directed;
        for (const auto& kv : net) {
            if (kv.second == 0) continue;
            if (std::abs(kv.second) != 1) {
                valid = false;
                break;
            }
            const int a = kv.first.first;
            const int b = kv.first.second;
            if (kv.second > 0)
                directed.push_back({a, b});
            else
                directed.push_back({b, a});
        }

        std::vector<std::vector<int>> loops;
        if (valid) {
            std::map<int, std::vector<int>> outEdges;
            for (int e = 0; e < static_cast<int>(directed.size()); ++e)
                outEdges[directed[e].first].push_back(e);
            constexpr double kTwoPi = 6.28318530717958647692;
            std::vector<int> nextEdge(directed.size(), -1);
            for (int e = 0; e < static_cast<int>(directed.size()); ++e) {
                const int u = directed[e].first;
                const int v = directed[e].second;
                const auto it = outEdges.find(v);
                if (it == outEdges.end() || it->second.empty()) {
                    valid = false;
                    break;
                }
                const double revAng =
                    std::atan2(verts[u].v - verts[v].v,
                               verts[u].u - verts[v].u);
                int best = -1;
                double bestDelta = 1e100;
                for (int f : it->second) {
                    const int w = directed[f].second;
                    const double ang =
                        std::atan2(verts[w].v - verts[v].v,
                                   verts[w].u - verts[v].u);
                    double delta = revAng - ang;
                    while (delta <= 1e-12) delta += kTwoPi;
                    if (delta < bestDelta) {
                        bestDelta = delta;
                        best = f;
                    }
                }
                nextEdge[e] = best;
            }
            std::vector<char> used(directed.size(), 0);
            for (int s = 0; valid && s < static_cast<int>(directed.size());
                 ++s) {
                if (used[s]) continue;
                std::vector<int> loop;
                int e = s;
                bool closed = false;
                while (e >= 0 && !used[e]) {
                    used[e] = 1;
                    loop.push_back(directed[e].first);
                    e = nextEdge[e];
                    if (e == s) {
                        closed = true;
                        break;
                    }
                }
                if (!closed || loop.size() < 3) {
                    valid = false;
                    break;
                }
                const std::vector<int> rawLoop = loop;
                // 分块边界简化：位于同一 Chunk 盒面上的连续边链只保留链首尾端点
                // (端点位于 Chunk 盒棱/相邻面处，相邻 Chunk 共用同一端点)，避免各块
                // 独立做折线简化时在分块边界产生 T 型接缝/漏洞；盒面内部的孔环或
                // 悬空边界保留全部顶点。
                {
                    const double faceEps = std::max(1e-5, coordScale * 1e-6);
                    const int n = static_cast<int>(loop.size());
                    std::vector<int> edgeLabel(static_cast<std::size_t>(n), -1);
                    for (int i = 0; i < n; ++i) {
                        const Vec3& a = verts[static_cast<std::size_t>(loop[static_cast<std::size_t>(i)])].p;
                        const Vec3& b = verts[static_cast<std::size_t>(loop[static_cast<std::size_t>((i + 1) % n)])].p;
                        int label = -1;
                        for (int axis = 0; axis < 3 && label < 0; ++axis) {
                            const double av = component(a, axis);
                            const double bv = component(b, axis);
                            const double lo = component(region.bounds.min, axis);
                            const double hi = component(region.bounds.max, axis);
                            if (std::fabs(av - lo) <= faceEps &&
                                std::fabs(bv - lo) <= faceEps)
                                label = axis * 2;
                            else if (std::fabs(av - hi) <= faceEps &&
                                     std::fabs(bv - hi) <= faceEps)
                                label = axis * 2 + 1;
                        }
                        edgeLabel[static_cast<std::size_t>(i)] = label;
                    }
                    bool anyFace = false;
                    bool allSameFace = true;
                    const int firstLabel = edgeLabel[0];
                    for (int label : edgeLabel) {
                        if (label >= 0) anyFace = true;
                        if (label != firstLabel) allSameFace = false;
                    }
                    // 若整个环都位于某一张 Chunk 盒面上(例如与分块平面重合的平顶/
                    // 平底)，不能把各盒面边链归并成角点，否则会吞掉内部凹角/孔边。
                    bool allOnSingleChunkFace = false;
                    for (int axis = 0; axis < 3 && !allOnSingleChunkFace; ++axis) {
                        for (int side = 0; side < 2 && !allOnSingleChunkFace; ++side) {
                            const double plane = side == 0
                                ? component(region.bounds.min, axis)
                                : component(region.bounds.max, axis);
                            bool ok = true;
                            for (int id : loop) {
                                if (std::fabs(component(verts[static_cast<std::size_t>(id)].p, axis) -
                                              plane) > faceEps) {
                                    ok = false;
                                    break;
                                }
                            }
                            if (ok) allOnSingleChunkFace = true;
                        }
                    }
                    if (!allUnclipped && anyFace && !allSameFace && !allOnSingleChunkFace) {
                        std::vector<int> kept;
                        kept.reserve(loop.size());
                        for (int i = 0; i < n; ++i) {
                            const int prev = edgeLabel[static_cast<std::size_t>((i + n - 1) % n)];
                            const int next = edgeLabel[static_cast<std::size_t>(i)];
                            if (prev < 0 || next < 0 || prev != next)
                                kept.push_back(loop[static_cast<std::size_t>(i)]);
                        }
                        if (kept.size() >= 3u) loop = std::move(kept);
                    }
                }
                simplifyIds(loop, weldEps);
                if (loop.size() < 3) loop = rawLoop;
                if (loop.size() < 3) {
                    valid = false;
                    break;
                }
                std::vector<std::pair<double, double>> lp;
                lp.reserve(loop.size());
                for (int id : loop) lp.push_back({verts[id].u, verts[id].v});
                if (std::fabs(signedArea2(lp)) <= 1e-12) {
                    valid = false;
                    break;
                }
                loops.push_back(std::move(loop));
            }
        }

        bool hasHole = false;
        for (const auto& loop : loops) {
            std::vector<std::pair<double, double>> lp;
            for (int id : loop) lp.push_back({verts[id].u, verts[id].v});
            if (signedArea2(lp) < 0.0) hasHole = true;
        }
        if (!valid || loops.empty()) {
            emitFallback();
            continue;
        }
        // 平面轮廓采用约束 Delaunay，避免从同一角点向圆弧边界扇出窄长三角形。
        // 规则四边形保留已有统一对角线方向。
        bool useCdt = hasHole;
#if defined(CAMX_HAS_CGAL) && CAMX_HAS_CGAL
        for (const auto& loop : loops) useCdt |= loop.size() > 4;
#endif
        if (useCdt) {
            bool cgalOk = false;
            std::vector<std::array<int, 3>> holeTris;
#if defined(CAMX_HAS_CGAL) && CAMX_HAS_CGAL
            using CgalKernel =
                CGAL::Exact_predicates_inexact_constructions_kernel;
            using CgalPoint = CgalKernel::Point_2;
            using CgalCdt = CGAL::Constrained_Delaunay_triangulation_2<
                CgalKernel, CGAL::Default, CGAL::Exact_predicates_tag>;
            CgalCdt cdt;
            for (const auto& loop : loops) {
                for (std::size_t i = 0; i < loop.size(); ++i) {
                    const int a = loop[i];
                    const int b = loop[(i + 1) % loop.size()];
                    cdt.insert_constraint(
                        CgalPoint(verts[a].u, verts[a].v),
                        CgalPoint(verts[b].u, verts[b].v));
                }
            }
            std::map<std::pair<long long, long long>, int> pointId;
            for (std::size_t i = 0; i < verts.size(); ++i)
                pointId[{std::llround(verts[i].u * 1e6),
                         std::llround(verts[i].v * 1e6)}] =
                    static_cast<int>(i);
            std::vector<std::vector<std::pair<double, double>>> loopPts;
            loopPts.reserve(loops.size());
            for (const auto& loop : loops) {
                std::vector<std::pair<double, double>> lp;
                lp.reserve(loop.size());
                for (int id : loop) lp.push_back({verts[id].u, verts[id].v});
                loopPts.push_back(std::move(lp));
            }
            const auto insideAny = [&](double x, double y) {
                bool inside = false;
                for (const auto& lp : loopPts) {
                    bool hit = false;
                    for (std::size_t i = 0, j = lp.size() - 1; i < lp.size();
                         j = i++) {
                        const double xi = lp[i].first, yi = lp[i].second;
                        const double xj = lp[j].first, yj = lp[j].second;
                        if (((yi > y) != (yj > y)) &&
                            (x < (xj - xi) * (y - yi) / (yj - yi) + xi))
                            hit = !hit;
                    }
                    if (hit) inside = !inside;
                }
                return inside;
            };
            cgalOk = true;
            for (auto fit = cdt.finite_faces_begin();
                 fit != cdt.finite_faces_end(); ++fit) {
                const CgalCdt::Face& face = *fit;
                const CgalPoint& pa = face.vertex(0)->point();
                const CgalPoint& pb = face.vertex(1)->point();
                const CgalPoint& pc = face.vertex(2)->point();
                const double cx =
                    (CGAL::to_double(pa.x()) + CGAL::to_double(pb.x()) +
                     CGAL::to_double(pc.x())) /
                    3.0;
                const double cy =
                    (CGAL::to_double(pa.y()) + CGAL::to_double(pb.y()) +
                     CGAL::to_double(pc.y())) /
                    3.0;
                if (!insideAny(cx, cy)) continue;
                const auto idOf = [&](const CgalPoint& p) {
                    const auto it = pointId.find(
                        {std::llround(CGAL::to_double(p.x()) * 1e6),
                         std::llround(CGAL::to_double(p.y()) * 1e6)});
                    return it == pointId.end() ? -1 : it->second;
                };
                const int ia = idOf(pa), ib = idOf(pb), ic = idOf(pc);
                if (ia < 0 || ib < 0 || ic < 0) {
                    cgalOk = false;
                    break;
                }
                const Vec3& a3 = verts[ia].p;
                const Vec3& b3 = verts[ib].p;
                const Vec3& c3 = verts[ic].p;
                if ((b3 - a3).cross(c3 - a3).lengthSq() <= 1e-20) continue;
                holeTris.push_back({ia, ib, ic});
            }
#endif
            if (!cgalOk) {
                emitFallback();
                continue;
            }
            for (const auto& t : holeTris) {
                const Vec3& a = verts[t[0]].p;
                const Vec3& b = verts[t[1]].p;
                const Vec3& c = verts[t[2]].p;
                if ((b - a).cross(c - a).dot(outN) < 0.0)
                    addTri(mesh, a, c, b, outN);
                else
                    addTri(mesh, a, b, c, outN);
            }
            continue;
        }

        std::vector<std::array<int, 3>> tris;
        bool triangulated = true;
        for (const auto& loop : loops) {
            std::vector<std::pair<double, double>> lp;
            lp.reserve(loop.size());
            for (int id : loop) lp.push_back({verts[id].u, verts[id].v});
            bool convex = true;
            for (std::size_t i = 0; i < loop.size(); ++i) {
                const auto& a = lp[(i + loop.size() - 1) % loop.size()];
                const auto& b = lp[i];
                const auto& c = lp[(i + 1) % loop.size()];
                const double cross =
                    (b.first - a.first) * (c.second - b.second) -
                    (b.second - a.second) * (c.first - b.first);
                if (cross < -1e-12) {
                    convex = false;
                    break;
                }
            }
            if (convex) {
                std::size_t start = 0;
                for (std::size_t i = 1; i < loop.size(); ++i) {
                    if (canonicalStartLess(verts[loop[i]].p,
                                           verts[loop[start]].p, n))
                        start = i;
                }
                // 梯形优先短对角线，等长时仍用统一方向。
                if (loop.size() == 4) {
                    auto diagonal = [&](std::size_t i) {
                        return (verts[loop[i % 4]].p - verts[loop[(i + 2) % 4]].p).lengthSq();
                    };
                    if (diagonal(start + 1) < 0.99999 * diagonal(start))
                        start = (start + 1) % 4;
                }
                for (std::size_t k = 1; k + 1 < loop.size(); ++k) {
                    tris.push_back({loop[start], loop[(start + k) % loop.size()],
                                    loop[(start + k + 1) % loop.size()]});
                }
                continue;
            }
            // 凹多边形：耳切。
            std::vector<int> rem = loop;
            auto cross2 = [](const std::pair<double, double>& a,
                             const std::pair<double, double>& b,
                             const std::pair<double, double>& c) {
                return (b.first - a.first) * (c.second - a.second) -
                       (b.second - a.second) * (c.first - a.first);
            };
            while (rem.size() > 3) {
                bool earFound = false;
                for (std::size_t i = 0; i < rem.size(); ++i) {
                    const int ia = rem[(i + rem.size() - 1) % rem.size()];
                    const int ib = rem[i];
                    const int ic = rem[(i + 1) % rem.size()];
                    const auto pa = std::make_pair(verts[ia].u, verts[ia].v);
                    const auto pb = std::make_pair(verts[ib].u, verts[ib].v);
                    const auto pc = std::make_pair(verts[ic].u, verts[ic].v);
                    if (cross2(pa, pb, pc) <= 1e-14) continue;
                    bool contains = false;
                    for (int iq : rem) {
                        if (iq == ia || iq == ib || iq == ic) continue;
                        const auto pq =
                            std::make_pair(verts[iq].u, verts[iq].v);
                        if (cross2(pa, pb, pq) >= -1e-12 &&
                            cross2(pb, pc, pq) >= -1e-12 &&
                            cross2(pc, pa, pq) >= -1e-12) {
                            contains = true;
                            break;
                        }
                    }
                    if (contains) continue;
                    tris.push_back({ia, ib, ic});
                    rem.erase(rem.begin() + static_cast<std::ptrdiff_t>(i));
                    earFound = true;
                    break;
                }
                if (!earFound) {
                    triangulated = false;
                    break;
                }
            }
            if (!triangulated) break;
            if (rem.size() == 3) {
                const auto pa = std::make_pair(verts[rem[0]].u, verts[rem[0]].v);
                const auto pb = std::make_pair(verts[rem[1]].u, verts[rem[1]].v);
                const auto pc = std::make_pair(verts[rem[2]].u, verts[rem[2]].v);
                if (std::fabs(cross2(pa, pb, pc)) > 1e-14)
                    tris.push_back({rem[0], rem[1], rem[2]});
            }
        }
        if (!triangulated) {
            emitFallback();
            continue;
        }
        for (const auto& t : tris) {
            const Vec3& a = verts[t[0]].p;
            const Vec3& b = verts[t[1]].p;
            const Vec3& c = verts[t[2]].p;
            if ((b - a).cross(c - a).dot(outN) < 0.0)
                addTri(mesh, a, c, b, outN);
            else
                addTri(mesh, a, b, c, outN);
        }
    }
}

std::map<ChunkCoord, ChunkMesh> buildRegionMeshes(
    std::map<ChunkCoord, StockRegion>& regions, double chunkSize, double coordScale) {
    std::map<ChunkCoord, ChunkMesh> out;
    for (auto& kv : regions) {
        ChunkMesh mesh;
        buildRegionMesh(kv.second, chunkSize, coordScale, mesh);
        mesh.stockTile = true;
        if (!mesh.vertices.empty() && !mesh.indices.empty())
            out[kv.first] = std::move(mesh);
    }
    return out;
}

} // namespace

std::map<ChunkCoord, ChunkMesh> buildStockChunkMeshes(const TriMesh& stockMesh,
                                                      const Vec3& origin,
                                                      double chunkSize) {
    if (chunkSize <= 0.0 || stockMesh.triangles.empty()) return {};
    Aabb stockBox;
    bool hasBox = false;
    if (!stockMesh.vertices.empty()) {
        stockBox.min = stockMesh.vertices.front();
        stockBox.max = stockMesh.vertices.front();
        for (const Vec3& v : stockMesh.vertices) {
            stockBox.min.x = std::min(stockBox.min.x, v.x);
            stockBox.min.y = std::min(stockBox.min.y, v.y);
            stockBox.min.z = std::min(stockBox.min.z, v.z);
            stockBox.max.x = std::max(stockBox.max.x, v.x);
            stockBox.max.y = std::max(stockBox.max.y, v.y);
            stockBox.max.z = std::max(stockBox.max.z, v.z);
        }
        hasBox = true;
        if (isAxisAlignedBoxSurface(stockMesh, stockBox)) {
            return buildRegularBoxChunkMeshes(stockBox, origin, chunkSize);
        }
    }
    const double coordScale = hasBox ? coordinateScale(stockBox) : 1.0;
    const double geomEps =
        std::max(1e-7, std::max(chunkSize, coordScale) * 1e-6);
    std::map<ChunkCoord, StockRegion> regions;

    for (const auto& tri : stockMesh.triangles) {
        const Vec3& a = stockMesh.vertices[tri[0]];
        const Vec3& b = stockMesh.vertices[tri[1]];
        const Vec3& c = stockMesh.vertices[tri[2]];
        const Vec3 n = (b - a).cross(c - a);
        if (n.lengthSq() <= 1e-24) continue;
        const Vec3 unitN = n.normalized();
        const Vec3 lo{std::min({a.x, b.x, c.x}), std::min({a.y, b.y, c.y}),
                      std::min({a.z, b.z, c.z})};
        const Vec3 hi{std::max({a.x, b.x, c.x}), std::max({a.y, b.y, c.y}),
                      std::max({a.z, b.z, c.z})};
        const int x0 = static_cast<int>(std::floor((lo.x - origin.x) / chunkSize));
        const int x1 = static_cast<int>(std::floor((hi.x - origin.x) / chunkSize));
        const int y0 = static_cast<int>(std::floor((lo.y - origin.y) / chunkSize));
        const int y1 = static_cast<int>(std::floor((hi.y - origin.y) / chunkSize));
        const int z0 = static_cast<int>(std::floor((lo.z - origin.z) / chunkSize));
        const int z1 = static_cast<int>(std::floor((hi.z - origin.z) / chunkSize));

        for (int z = z0; z <= z1; ++z) {
            for (int y = y0; y <= y1; ++y) {
                for (int x = x0; x <= x1; ++x) {
                    const Vec3 cmin{origin.x + x * chunkSize,
                                    origin.y + y * chunkSize,
                                    origin.z + z * chunkSize};
                    const Vec3 cmax{cmin.x + chunkSize, cmin.y + chunkSize,
                                    cmin.z + chunkSize};
                    const Aabb cbox{cmin, cmax};
                    const double insideEps = 1e-6 * std::max(1.0, chunkSize);
                    const auto insideBox = [&](const Vec3& p) {
                        return p.x >= cbox.min.x - insideEps && p.x <= cbox.max.x + insideEps &&
                               p.y >= cbox.min.y - insideEps && p.y <= cbox.max.y + insideEps &&
                               p.z >= cbox.min.z - insideEps && p.z <= cbox.max.z + insideEps;
                    };
                    const bool unclipped = insideBox(a) && insideBox(b) && insideBox(c);
                    std::vector<Vec3> poly =
                        clipToChunk({a, b, c}, cbox);
                    poly = simplifyPolygon(poly, geomEps);
                    if (poly.size() < 3) continue;
                    Vec3 areaVec;
                    for (std::size_t k = 1; k + 1 < poly.size(); ++k)
                        areaVec +=
                            (poly[k] - poly[0]).cross(poly[k + 1] - poly[0]);
                    if (areaVec.lengthSq() <= 1e-24) continue;
                    StockRegion& region = regions[ChunkCoord{x, y, z}];
                    region.bounds = cbox;
                    region.fragments.push_back(
                        StockFragment{std::move(poly), unitN, unclipped});
                }
            }
        }
    }
    auto out = buildRegionMeshes(regions, chunkSize, coordScale);
    // 分块内合并共面碎片可能只在一侧消除共线点，首帧前统一两侧边界。
    stitchAllChunkBoundaries(out, origin, chunkSize);
    return out;
}

std::map<ChunkCoord, ChunkMesh> buildStockTileMeshes(const TriMesh& stockMesh,
                                                     const Aabb& stockBounds,
                                                     double chunkSize) {
    if (chunkSize <= 0.0 || stockMesh.triangles.empty() || stockBounds.empty())
        return {};
    if (isAxisAlignedBoxSurface(stockMesh, stockBounds)) {
        return buildRegularBoxTileMeshes(stockBounds, chunkSize);
    }
    const double coordScale = coordinateScale(stockBounds);
    const double geomEps =
        std::max(1e-7, std::max(chunkSize, coordScale) * 1e-6);
    std::map<ChunkCoord, StockRegion> regions;
    for (const auto& tri : stockMesh.triangles) {
        const Vec3& a = stockMesh.vertices[tri[0]];
        const Vec3& b = stockMesh.vertices[tri[1]];
        const Vec3& c = stockMesh.vertices[tri[2]];
        const Vec3 n = (b - a).cross(c - a);
        if (n.lengthSq() <= 1e-24) continue;
        const Vec3 unitN = n.normalized();
        const double loX = std::min({a.x, b.x, c.x});
        const double hiX = std::max({a.x, b.x, c.x});
        const double loY = std::min({a.y, b.y, c.y});
        const double hiY = std::max({a.y, b.y, c.y});
        // 半开 tile 归属：恰好落在 tile 最大边界上的三角形归到左侧 tile，
        // 避免在毛坯外多出一个只含退化面的 tile。
        const double eps = 1e-9;
        auto tileIndex = [&](double v, double minV) {
            return std::max(0, static_cast<int>(
                                   std::floor((v - minV) / chunkSize - eps)));
        };
        const int x0 = tileIndex(loX, stockBounds.min.x);
        const int x1 = tileIndex(hiX, stockBounds.min.x);
        const int y0 = tileIndex(loY, stockBounds.min.y);
        const int y1 = tileIndex(hiY, stockBounds.min.y);
        for (int y = y0; y <= y1; ++y) {
            for (int x = x0; x <= x1; ++x) {
                const Vec3 cmin{stockBounds.min.x + x * chunkSize,
                                stockBounds.min.y + y * chunkSize,
                                stockBounds.min.z};
                const Vec3 cmax{cmin.x + chunkSize, cmin.y + chunkSize,
                                stockBounds.max.z};
                const Aabb cbox{cmin, cmax};
                const double insideEps = 1e-6 * std::max(1.0, chunkSize);
                const auto insideBox = [&](const Vec3& p) {
                    return p.x >= cbox.min.x - insideEps && p.x <= cbox.max.x + insideEps &&
                           p.y >= cbox.min.y - insideEps && p.y <= cbox.max.y + insideEps &&
                           p.z >= cbox.min.z - insideEps && p.z <= cbox.max.z + insideEps;
                };
                const bool unclipped = insideBox(a) && insideBox(b) && insideBox(c);
                std::vector<Vec3> poly =
                    clipToChunk({a, b, c}, cbox);
                poly = simplifyPolygon(poly, geomEps);
                if (poly.size() < 3) continue;
                Vec3 areaVec;
                for (std::size_t k = 1; k + 1 < poly.size(); ++k) {
                    areaVec += (poly[k] - poly[0]).cross(poly[k + 1] - poly[0]);
                }
                if (areaVec.lengthSq() <= 1e-24) continue; // 边界相切/退化
                StockRegion& region = regions[ChunkCoord{x, y, 0}];
                region.bounds = cbox;
                region.fragments.push_back(
                    StockFragment{std::move(poly), unitN, unclipped});
            }
        }
    }
    return buildRegionMeshes(regions, chunkSize, coordScale);
}

} // namespace camx::sim
