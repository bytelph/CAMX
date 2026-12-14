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

std::map<ChunkCoord, ChunkMesh> buildStockChunkMeshes(const TriMesh& stockMesh,
                                                      const Vec3& origin,
                                                      double chunkSize) {
    std::map<ChunkCoord, ChunkMesh> out;
    if (chunkSize <= 0.0 || stockMesh.triangles.empty()) return out;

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

} // namespace camx::sim
