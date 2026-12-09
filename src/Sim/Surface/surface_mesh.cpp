#include "Sim/Surface/surface_mesh.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>

namespace camx::sim {

void SurfaceMesh::updateBounds() {
    bounds = Aabb{};
    if (positions.empty()) {
        bounds.min = bounds.max = Vec3{};
        return;
    }
    bounds.min = bounds.max = positions.front();
    for (const Vec3& p : positions) {
        bounds.min.x = std::min(bounds.min.x, p.x);
        bounds.min.y = std::min(bounds.min.y, p.y);
        bounds.min.z = std::min(bounds.min.z, p.z);
        bounds.max.x = std::max(bounds.max.x, p.x);
        bounds.max.y = std::max(bounds.max.y, p.y);
        bounds.max.z = std::max(bounds.max.z, p.z);
    }
}

MeshValidationReport validateMesh(const SurfaceMesh& mesh, const GeometryTolerance& tol) {
    MeshValidationReport r;
    const std::size_t n = mesh.positions.size();

    for (const Vec3& p : mesh.positions) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
            r.finiteCoords = false;
        }
    }

    std::set<std::array<std::uint32_t, 3>> seenFaces;
    std::map<std::array<std::uint32_t, 2>, std::size_t> edgeUse;
    double vol6 = 0.0;

    for (const auto& t : mesh.triangles) {
        if (t[0] >= n || t[1] >= n || t[2] >= n) {
            r.indicesInRange = false;
            continue;
        }
        const Vec3& a = mesh.positions[t[0]];
        const Vec3& b = mesh.positions[t[1]];
        const Vec3& c = mesh.positions[t[2]];

        const double crossLen = (b - a).cross(c - a).length();
        if (crossLen <= tol.degenerateTriangleArea * 2.0) ++r.degenerateTriangles;

        vol6 += a.dot(b.cross(c));

        std::array<std::uint32_t, 3> canon = t;
        std::sort(canon.begin(), canon.end());
        if (!seenFaces.insert(canon).second) ++r.duplicateFaces;

        auto addEdge = [&edgeUse](std::uint32_t x, std::uint32_t y) {
            std::array<std::uint32_t, 2> e = {std::min(x, y), std::max(x, y)};
            ++edgeUse[e];
        };
        addEdge(t[0], t[1]);
        addEdge(t[1], t[2]);
        addEdge(t[2], t[0]);
    }

    r.signedVolume = vol6 / 6.0;
    for (const auto& kv : edgeUse) {
        if (kv.second == 1) ++r.openEdges;
        else if (kv.second > 2) ++r.nonManifoldEdges;
    }
    r.watertight = r.openEdges == 0 && r.nonManifoldEdges == 0 && n > 0;
    return r;
}

} // namespace camx::sim
