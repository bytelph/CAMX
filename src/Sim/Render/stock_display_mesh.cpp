#include "Sim/Render/stock_display_mesh.h"

#include <algorithm>
#include <cmath>
#include <vector>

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

} // namespace

std::map<ChunkCoord, ChunkMesh> buildStockChunkMeshes(const TriMesh& stockMesh,
                                                      const Vec3& origin,
                                                      double chunkSize) {
    std::map<ChunkCoord, ChunkMesh> out;
    if (chunkSize <= 0.0 || stockMesh.triangles.empty()) return out;
    if (!stockMesh.vertices.empty()) {
        Aabb stockBox;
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
        if (isAxisAlignedBoxSurface(stockMesh, stockBox)) {
            return buildRegularBoxChunkMeshes(stockBox, origin, chunkSize);
        }
    }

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
                    const std::vector<Vec3> poly =
                        clipToChunk({a, b, c}, Aabb{cmin, cmax});
                    if (poly.size() < 3) continue;
                    ChunkMesh& mesh = out[ChunkCoord{x, y, z}];
                    mesh.bounds = Aabb{cmin, cmax};
                    for (std::size_t k = 1; k + 1 < poly.size(); ++k)
                        addTri(mesh, poly[0], poly[k], poly[k + 1], unitN);
                }
            }
        }
    }

    for (auto it = out.begin(); it != out.end();) {
        if (it->second.vertices.empty() || it->second.indices.empty())
            it = out.erase(it);
        else
            ++it;
    }
    return out;
}

std::map<ChunkCoord, ChunkMesh> buildStockTileMeshes(const TriMesh& stockMesh,
                                                     const Aabb& stockBounds,
                                                     double chunkSize) {
    std::map<ChunkCoord, ChunkMesh> out;
    if (chunkSize <= 0.0 || stockMesh.triangles.empty() || stockBounds.empty())
        return out;
    if (isAxisAlignedBoxSurface(stockMesh, stockBounds)) {
        return buildRegularBoxTileMeshes(stockBounds, chunkSize);
    }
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
                const std::vector<Vec3> poly = clipToChunk({a, b, c}, Aabb{cmin, cmax});
                if (poly.size() < 3) continue;
                Vec3 areaVec;
                for (std::size_t k = 1; k + 1 < poly.size(); ++k) {
                    areaVec += (poly[k] - poly[0]).cross(poly[k + 1] - poly[0]);
                }
                if (areaVec.lengthSq() <= 1e-24) continue; // 边界相切/退化
                ChunkMesh& mesh = out[ChunkCoord{x, y, 0}];
                mesh.bounds = stockBounds;
                for (std::size_t k = 1; k + 1 < poly.size(); ++k)
                    addTri(mesh, poly[0], poly[k], poly[k + 1], unitN);
            }
        }
    }
    for (auto it = out.begin(); it != out.end();) {
        if (it->second.vertices.empty() || it->second.indices.empty())
            it = out.erase(it);
        else
            ++it;
    }
    return out;
}

} // namespace camx::sim
