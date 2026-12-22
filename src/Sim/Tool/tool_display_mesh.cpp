#include "Sim/Tool/tool_display_mesh.h"

#include "Sim/Common/mat4.h" // kPi

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace camx::sim {

namespace {

// 向 mesh 追加圆柱/圆台侧面（无端盖）。z0 → z1，半径 r0 → r1，外法线朝外。
void appendFrustumSide(TriMesh& mesh, double r0, double z0, double r1, double z1, int seg) {
    const int n = std::max(3, seg);
    const std::uint32_t base = static_cast<std::uint32_t>(mesh.vertices.size());
    for (int i = 0; i < n; ++i) {
        const double a = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(n);
        mesh.vertices.push_back({r0 * std::cos(a), r0 * std::sin(a), z0});
    }
    for (int i = 0; i < n; ++i) {
        const double a = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(n);
        mesh.vertices.push_back({r1 * std::cos(a), r1 * std::sin(a), z1});
    }
    for (int i = 0; i < n; ++i) {
        const int i1 = (i + 1) % n;
        const std::uint32_t b0 = base + static_cast<std::uint32_t>(i);
        const std::uint32_t b1 = base + static_cast<std::uint32_t>(i1);
        const std::uint32_t t0 = base + static_cast<std::uint32_t>(n + i);
        const std::uint32_t t1 = base + static_cast<std::uint32_t>(n + i1);
        mesh.triangles.push_back({b0, b1, t1});
        mesh.triangles.push_back({b0, t1, t0});
    }
}

// 向 mesh 追加端盖圆盘：z 平面、半径 r、法线方向 dirZ(+1 顶面 / -1 底面)。
void appendCap(TriMesh& mesh, double r, double z, int seg, int dirZ) {
    const int n = std::max(3, seg);
    const std::uint32_t base = static_cast<std::uint32_t>(mesh.vertices.size());
    for (int i = 0; i < n; ++i) {
        const double a = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(n);
        mesh.vertices.push_back({r * std::cos(a), r * std::sin(a), z});
    }
    const std::uint32_t center = static_cast<std::uint32_t>(mesh.vertices.size());
    mesh.vertices.push_back({0.0, 0.0, z});
    for (int i = 0; i < n; ++i) {
        const std::uint32_t a = base + static_cast<std::uint32_t>(i);
        const std::uint32_t b = base + static_cast<std::uint32_t>((i + 1) % n);
        if (dirZ > 0)
            mesh.triangles.push_back({center, a, b});
        else
            mesh.triangles.push_back({center, b, a});
    }
}

} // namespace

TriMesh buildToolDisplayMesh(const TriMesh& cuttingMesh, double shankLength,
                             double holderLength, double holderRadiusScale,
                             double holderRadiusMargin, double holderOverlap) {
    TriMesh out = cuttingMesh;
    if (cuttingMesh.vertices.empty() || cuttingMesh.triangles.empty()) return out;

    // 由切削部分包围盒求最大半径与最高点（刀尖 z=0，顶部 z=zTop）。
    double rCut = 0.0;
    double zTop = 0.0;
    for (const Vec3& v : cuttingMesh.vertices) {
        rCut = std::max(rCut, std::hypot(v.x, v.y));
        zTop = std::max(zTop, v.z);
    }
    if (!(rCut > 1e-9)) return out;
    if (!(zTop > 1e-9)) return out;

    const double shankLen =
        shankLength >= 0.0 ? shankLength : std::clamp(0.8 * zTop, 20.0, 60.0);
    const double holderLen = holderLength > 0.0 ? holderLength : 35.0;
    const double holderR =
        std::max(holderRadiusScale * rCut, rCut + holderRadiusMargin);
    const int seg = 32;

    // 刀杆：略细于切削部分的非切削圆柱，从切削顶面延伸到刀柄底部。
    const double rShank = rCut * 0.85;
    double zHolderBottom = zTop;
    if (shankLen > 1e-9) {
        appendFrustumSide(out, rShank, zTop, rShank, zTop + shankLen, seg);
        zHolderBottom = zTop + shankLen;
    }
    if (holderOverlap > 0.0) {
        zHolderBottom = std::max(zTop, zHolderBottom - holderOverlap);
    }

    // 刀柄：更大直径的圆柱，位于刀杆上方（可向下覆盖一段；带上下端盖）。
    appendCap(out, holderR, zHolderBottom, seg, -1);
    appendFrustumSide(out, holderR, zHolderBottom, holderR, zHolderBottom + holderLen, seg);
    appendCap(out, holderR, zHolderBottom + holderLen, seg, +1);
    return out;
}

} // namespace camx::sim
