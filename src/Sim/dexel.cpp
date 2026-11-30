#include "Sim/dexel.h"

#include "Sim/distance_field.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace camx::sim {

void DexelGrid::build(const TriMesh& mesh, const Aabb& box, int n) {
    n_ = n;
    box_ = box;
    cols_.assign(std::size_t(n) * std::size_t(n), {});
    if (n < 2 || mesh.triangles.empty()) return;

    const double sx = box.max.x - box.min.x;
    const double sy = box.max.y - box.min.y;
    if (sx <= 0.0 || sy <= 0.0) return;

    const Vec3 dir{0.0, 0.0, 1.0};
    // 从 z 略下方发射,避免射线恰好在 zmin 处与底面/顶点相切而漏判。
    const double scale = std::max({sx, sy, box.max.z - box.min.z});
    const double eps = 1e-9 * (scale > 0.0 ? scale : 1.0);
    const double dedup = eps * 16.0;  // 共享边/顶点被相邻三角形重复计数的容差

    for (int b = 0; b < n; ++b) {
        for (int a = 0; a < n; ++a) {
            const double x = box.min.x + sx * double(a) / double(n - 1);
            const double y = box.min.y + sy * double(b) / double(n - 1);
            const Vec3 o{x, y, box.min.z - eps};
            std::vector<double>& zs = cols_[std::size_t(b) * std::size_t(n) + a];

            for (const auto& tri : mesh.triangles) {
                double t = 0.0;
                if (rayTriangleIntersect(o, dir, mesh.vertices[tri[0]],
                                         mesh.vertices[tri[1]],
                                         mesh.vertices[tri[2]], &t)) {
                    zs.push_back(o.z + t);
                }
            }
            std::sort(zs.begin(), zs.end());

            // 去重(射线沿网格棱/顶点时,相邻三角形给出同一交点)。
            std::size_t m = 0;
            for (std::size_t i = 0; i < zs.size(); ++i) {
                if (m == 0 || zs[i] - zs[m - 1] > dedup) zs[m++] = zs[i];
            }
            zs.resize(m);
        }
    }
}

bool DexelGrid::isInside(int a, int b, double z) const {
    if (a < 0 || b < 0 || a >= n_ || b >= n_) return false;
    const auto& zs = cols_[std::size_t(b) * std::size_t(n_) + a];
    // 偶数个 z,区间 [z0,z1]、[z2,z3]... 为内部。
    for (std::size_t i = 0; i + 1 < zs.size(); i += 2) {
        if (z >= zs[i] && z <= zs[i + 1]) return true;
    }
    return false;
}

} // namespace camx::sim
