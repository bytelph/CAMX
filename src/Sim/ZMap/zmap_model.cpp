#include "Sim/ZMap/zmap_model.h"

#include "Sim/Stock/mesh_stock.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace camx::sim {

namespace {

bool intersectRayTriangleZ(const Vec3& origin, const Vec3& dir, const Vec3& a,
                           const Vec3& b, const Vec3& c, double& t) {
    const Vec3 e1 = b - a;
    const Vec3 e2 = c - a;
    const Vec3 p = dir.cross(e2);
    const double det = e1.dot(p);
    if (std::fabs(det) < 1e-14) return false;
    const double inv = 1.0 / det;
    const Vec3 s = origin - a;
    const double u = inv * s.dot(p);
    if (u < -1e-9 || u > 1.0 + 1e-9) return false;
    const Vec3 q = s.cross(e1);
    const double v = inv * dir.dot(q);
    if (v < -1e-9 || u + v > 1.0 + 1e-9) return false;
    t = inv * e2.dot(q);
    return t >= -1e-9;
}

} // namespace

bool ZMapModel::nearestNode(double x, double y, int& u, int& v) const {
    if (!valid()) return false;
    u = static_cast<int>(std::lround((x - xMin) / dx));
    v = static_cast<int>(std::lround((y - yMin) / dy));
    return inRange(u, v);
}

bool ZMapModel::sampleHeight(double x, double y, double& h) const {
    int u = 0, v = 0;
    if (!nearestNode(x, y, u, v)) return false;
    h = heightAt(u, v);
    return true;
}

Aabb ZMapModel::bounds() const {
    if (!valid()) {
        Aabb e;
        e.min = Vec3{0.0, 0.0, 0.0};
        e.max = Vec3{-1.0, -1.0, -1.0};
        return e;
    }
    Aabb b;
    b.min = Vec3{xMin, yMin, zBase};
    b.max = Vec3{xMin + static_cast<double>(nx - 1) * dx,
                 yMin + static_cast<double>(ny - 1) * dy, stockTop};
    return b;
}

std::size_t ZMapModel::memoryBytes() const {
    return sizeof(ZMapModel) + height.size() * sizeof(double);
}

ZMapModel ZMapModel::copySubGrid(int u0, int v0, int uEnd, int vEnd) const {
    ZMapModel out;
    if (!valid()) return out;
    u0 = std::clamp(u0, 0, nx);
    uEnd = std::clamp(uEnd, 0, nx);
    v0 = std::clamp(v0, 0, ny);
    vEnd = std::clamp(vEnd, 0, ny);
    const int w = std::max(0, uEnd - u0);
    const int h = std::max(0, vEnd - v0);
    if (w <= 0 || h <= 0) return out;
    out.nx = w;
    out.ny = h;
    out.xMin = xMin + static_cast<double>(u0) * dx;
    out.yMin = yMin + static_cast<double>(v0) * dy;
    out.dx = dx;
    out.dy = dy;
    out.zBase = zBase;
    out.stockTop = stockTop;
    out.height.resize(static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
    for (int j = 0; j < h; ++j) {
        for (int i = 0; i < w; ++i) {
            out.height[static_cast<std::size_t>(j) * w + i] =
                height[cellIndex(u0 + i, v0 + j)];
        }
    }
    out.version = version;
    return out;
}

void ZMapModel::configureBox(const Aabb& box, double step) {
    if (!(step > 0.0) || !std::isfinite(step)) return;
    const double sx = box.max.x - box.min.x;
    const double sy = box.max.y - box.min.y;
    if (sx < 0.0 || sy < 0.0 || box.max.z <= box.min.z) return;
    nx = sx > 0.0 ? static_cast<int>(std::ceil(sx / step)) + 1 : 1;
    ny = sy > 0.0 ? static_cast<int>(std::ceil(sy / step)) + 1 : 1;
    nx = std::max(1, nx);
    ny = std::max(1, ny);
    xMin = box.min.x;
    yMin = box.min.y;
    dx = nx > 1 ? sx / static_cast<double>(nx - 1) : step;
    dy = ny > 1 ? sy / static_cast<double>(ny - 1) : step;
    zBase = box.min.z;
    stockTop = box.max.z;
    height.assign(static_cast<std::size_t>(nx) * static_cast<std::size_t>(ny), stockTop);
    version = 0;
}

ZMapModel makeBoxZMapStock(const Aabb& box, double step) {
    ZMapModel m;
    m.configureBox(box, step);
    return m;
}

ZMapModel makeBoxZMapStock(double xMax, double yMax, double zMax, double step) {
    return makeBoxZMapStock(Aabb{{0.0, 0.0, 0.0}, {xMax, yMax, zMax}}, step);
}

ZMapStockResult makeZMapStockFromMesh(const TriMesh& mesh, double step) {
    ZMapStockResult result;
    if (mesh.vertices.empty() || mesh.triangles.empty()) {
        result.error = "STL 网格为空";
        return result;
    }
    if (!(step > 0.0) || !std::isfinite(step)) {
        result.error = "Dexel 步长必须为正数";
        return result;
    }
    const Aabb box = mesh.boundingBox();
    result.axisAlignedBox = isAxisAlignedBox(mesh);
    if (result.axisAlignedBox) {
        result.model.configureBox(box, step);
        if (!result.model.valid()) {
            result.error = "STL 包围盒退化";
            return result;
        }
        result.ok = true;
        return result;
    }

    // 一般闭合网格：每个 XY 节点沿 +Z 求交，取最上方材料区间的顶端作为高度。
    ZMapModel m;
    m.configureBox(box, step);
    if (!m.valid()) {
        result.error = "STL 包围盒退化";
        return result;
    }
    // 默认无材料：高度等于底面。
    std::fill(m.height.begin(), m.height.end(), m.zBase);
    const Vec3 originBase{0.0, 0.0, box.min.z - 1.0};
    const Vec3 dir{0.0, 0.0, 1.0};
    const double topZ = box.max.z + 1.0;
    const double len = topZ - originBase.z;
    std::size_t validColumns = 0;
    std::vector<double> hits;
    hits.reserve(32);
    for (int v = 0; v < m.ny; ++v) {
        const double y = m.yMin + static_cast<double>(v) * m.dy;
        for (int u = 0; u < m.nx; ++u) {
            const double x = m.xMin + static_cast<double>(u) * m.dx;
            const Vec3 origin{x, y, originBase.z};
            hits.clear();
            for (const auto& tri : mesh.triangles) {
                double t = 0.0;
                if (!intersectRayTriangleZ(origin, dir, mesh.vertices[tri[0]],
                                           mesh.vertices[tri[1]],
                                           mesh.vertices[tri[2]], t)) {
                    continue;
                }
                if (t > 0.0 && t < len) hits.push_back(originBase.z + t);
            }
            if (hits.empty()) continue;
            std::sort(hits.begin(), hits.end());
            // 合并极近交点，偶数配对后取最上区间顶端。
            std::vector<double> uniq;
            uniq.reserve(hits.size());
            for (double z : hits) {
                if (uniq.empty() || z - uniq.back() > 1e-7) uniq.push_back(z);
            }
            if (uniq.size() % 2 != 0) uniq.pop_back();
            if (uniq.empty()) continue;
            m.mutableHeight(u, v) = uniq.back();
            ++validColumns;
        }
    }
    if (validColumns == 0) {
        result.error = "STL 未形成可表示的 Z-MAP 高度场";
        return result;
    }
    result.model = std::move(m);
    result.ok = true;
    return result;
}

} // namespace camx::sim
