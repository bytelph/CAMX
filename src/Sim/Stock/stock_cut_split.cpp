#include "Sim/Stock/stock_cut_split.h"

#include <algorithm>
#include <cmath>

namespace camx::sim {

StockCutSplit splitStockAndCutTris(const TriMesh& mesh, const Aabb& stockBox, double eps,
                                   const StockSurfaceIndex* surfaceIndex)
{
    StockCutSplit out;
    auto isNear = [eps](double a, double b) { return std::abs(a - b) <= eps; };
    auto onStockAabb = [&stockBox, &isNear](const Vec3& p) {
        return isNear(p.x, stockBox.min.x) || isNear(p.x, stockBox.max.x) ||
               isNear(p.y, stockBox.min.y) || isNear(p.y, stockBox.max.y) ||
               isNear(p.z, stockBox.min.z) || isNear(p.z, stockBox.max.z);
    };

    out.stock.reserve(mesh.triangles.size());
    if (mesh.sources.size() == mesh.triangles.size()) {
        for (std::size_t i = 0; i < mesh.sources.size(); ++i) {
            auto& faces = mesh.sources[i] == SurfaceSource::Machined ? out.cut : out.stock;
            faces.push_back(mesh.triangles[i]);
        }
        return out;
    }
    for (const auto& tri : mesh.triangles) {
        const Vec3& a = mesh.vertices[tri[0]];
        const Vec3& b = mesh.vertices[tri[1]];
        const Vec3& c = mesh.vertices[tri[2]];
        bool onStock = onStockAabb(a) && onStockAabb(b) && onStockAabb(c);
        if (!onStock && surfaceIndex != nullptr) {
            const Vec3 ab{b.x - a.x, b.y - a.y, b.z - a.z};
            const Vec3 ac{c.x - a.x, c.y - a.y, c.z - a.z};
            const Vec3 n{ab.y * ac.z - ab.z * ac.y, ab.z * ac.x - ab.x * ac.z,
                         ab.x * ac.y - ab.y * ac.x};
            // 三个顶点都落在原始毛坯曲面上才判毛坯面：切削面在边界附近即使质心
            // 贴近毛坯面，也至少有一个顶点落在切削后的新表面上，避免把槽壁染成毛坯色。
            onStock = surfaceIndex->onSurface(a, n) && surfaceIndex->onSurface(b, n) &&
                      surfaceIndex->onSurface(c, n);
        }
        if (onStock) out.stock.push_back(tri);
        else out.cut.push_back(tri);
    }
    return out;
}

} // namespace camx::sim
