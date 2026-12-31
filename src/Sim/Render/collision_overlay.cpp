#include "Sim/Render/collision_overlay.h"
#include <algorithm>
#include <array>

namespace camx::sim {
void appendCollisionOverlay(TriMesh& out, const TriMesh& mesh, std::vector<Vec3> points, double r) {
    if (points.empty() || r <= 0) return;
    std::sort(points.begin(), points.end(), [](auto a, auto b) { return a.x < b.x; });
    const Vec3 pad{r, r, r};
    for (const auto& f : mesh.triangles) {
        const Vec3 a = mesh.vertices[f[0]], b = mesh.vertices[f[1]], c = mesh.vertices[f[2]];
        Aabb box;
        for (int k = 0; k < 3; ++k) {
            box.min[k] = std::min({a[k], b[k], c[k]}) - r;
            box.max[k] = std::max({a[k], b[k], c[k]}) + r;
        }
        auto it = std::lower_bound(points.begin(), points.end(), box.min.x,
                                   [](Vec3 p, double x) { return p.x < x; });
        for (; it != points.end() && it->x <= box.max.x; ++it) {
            if (!box.contains(*it)) continue;
            std::array<Vec3, 12> poly{a, b, c}, next;
            int n = 3;
            bool clipped = false;
            for (int k = 0; k < 3 && n >= 3; ++k)
                for (double sign : {-1., 1.}) {
                    const double plane = (*it)[k] + sign * pad[k];
                    int count = 0;
                    for (int i = 0; i < n; ++i) {
                        Vec3 x = poly[i], y = poly[(i + 1) % n];
                        const bool in = (x[k] - plane) * sign <= 0;
                        if (in)
                            next[count++] = x;
                        else
                            clipped = true;
                        if (in != ((y[k] - plane) * sign <= 0))
                            next[count++] = x + (y - x) * ((plane - x[k]) / (y[k] - x[k]));
                    }
                    poly = next;
                    n = count;
                }
            if (n < 3) continue;
            const auto base = static_cast<std::uint32_t>(out.vertices.size());
            const Vec3 bias = (b - a).cross(c - a).normalized() * std::min(.01, .02 * r);
            for (int i = 0; i < n; ++i)
                out.vertices.push_back(poly[i] + bias);
            for (int i = 2; i < n; ++i)
                out.triangles.push_back({base, base + i - 1, base + i});
            if (!clipped) break;
        }
    }
}
} // namespace camx::sim
