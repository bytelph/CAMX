// GPU 精确距离场后端验证(论文 §3.3.2.1 计算着色器)。
// 1) 正确性:长方体网格 + 规则采样点,GPU 计算着色器与 CPU BVH 的「点到三角网格最短无向距离」
//    在 float 精度容差内一致(符号/方向由 Dexel 叠加,见 octree_stock::initCorners 式 3-14)。
// 2) 计时:约 2 万三角面片 + 2 万采样点,对比 GPU vs CPU,验证论文「23:1」加速的量级。
// 无 GPU / 驱动不支持 4.3 计算着色器时 graceful skip(不判失败,CPU 路径仍是生产路径)。

#include "Sim/bvh.h"
#include "Sim/gpu/sdf_compute.h"
#include "Sim/sim_types.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

namespace {

using namespace camx::sim;
using namespace camx::sim::gpu;

double ms(std::chrono::high_resolution_clock::time_point a,
          std::chrono::high_resolution_clock::time_point b) {
    return std::chrono::duration<double, std::milli>(b - a).count();
}

TriMesh makeBox(const Vec3& mn, const Vec3& mx) {
    TriMesh m;
    for (int i = 0; i < 8; ++i)
        m.vertices.push_back({(i & 1) ? mx.x : mn.x, (i & 2) ? mx.y : mn.y,
                              (i & 4) ? mx.z : mn.z});
    auto face = [&](int a, int b, int c, int d) {
        m.triangles.push_back({uint32_t(a), uint32_t(b), uint32_t(c)});
        m.triangles.push_back({uint32_t(a), uint32_t(c), uint32_t(d)});
    };
    face(0, 1, 3, 2);
    face(4, 6, 7, 5);
    face(0, 4, 5, 1);
    face(2, 3, 7, 6);
    face(0, 2, 6, 4);
    face(1, 5, 7, 3);
    return m;
}

// 把长方体每面细分成 m×m 个 quad → 12*m*m 三角形(约 2 万面片,对齐论文 saddle 规模)。
TriMesh makeSubdividedBox(const Vec3& mn, const Vec3& mx, int m) {
    TriMesh out;
    // 六面:每面由两条完整边向量 e1×e2 张成,细分 (m+1)*(m+1) 顶点网格 + 2*m*m 三角形。
    auto addFace = [&](const Vec3& o, const Vec3& e1, const Vec3& e2) {
        for (int j = 0; j <= m; ++j)
            for (int i = 0; i <= m; ++i)
                out.vertices.push_back(o + e1 * (double(i) / m) + e2 * (double(j) / m));
        const uint32_t base = uint32_t(out.vertices.size()) - uint32_t((m + 1) * (m + 1));
        for (int j = 0; j < m; ++j)
            for (int i = 0; i < m; ++i) {
                const uint32_t a = base + uint32_t(j * (m + 1) + i);
                const uint32_t b = base + uint32_t(j * (m + 1) + i + 1);
                const uint32_t c = base + uint32_t((j + 1) * (m + 1) + i + 1);
                const uint32_t d = base + uint32_t((j + 1) * (m + 1) + i);
                out.triangles.push_back({a, b, c});
                out.triangles.push_back({a, c, d});
            }
    };
    const Vec3 ex{mx.x - mn.x, 0, 0}, ey{0, mx.y - mn.y, 0}, ez{0, 0, mx.z - mn.z};
    // 六个面(无向距离不依赖绕序;Dexel 负责内外符号)。
    addFace({mn.x, mn.y, mn.z}, ex, ey);  // z=mn
    addFace({mn.x, mn.y, mx.z}, ex, ey);  // z=mx
    addFace({mn.x, mn.y, mn.z}, ex, ez);  // y=mn
    addFace({mn.x, mx.y, mn.z}, ex, ez);  // y=mx
    addFace({mn.x, mn.y, mn.z}, ey, ez);  // x=mn
    addFace({mx.x, mn.y, mn.z}, ey, ez);  // x=mx
    return out;
}

// 展开 TriMesh 的三角顶点为 vec3 平面数组(每三角形 3 个顶点)。
std::vector<Vec3> flattenTris(const TriMesh& mesh) {
    std::vector<Vec3> out;
    out.reserve(mesh.triangles.size() * 3);
    for (const auto& t : mesh.triangles)
        for (int k = 0; k < 3; ++k)
            out.push_back(mesh.vertices[t[std::size_t(k)]]);
    return out;
}

} // namespace

int main() {
    int failures = 0;

    // ---- 1) 正确性:长方体 + 采样点,GPU vs CPU BVH ----
    const TriMesh box = makeBox({0, 0, 0}, {10, 10, 10});
    const TriangleBvh bvh(box);

    std::vector<Vec3> pts;
    for (int k = -2; k <= 12; ++k)
        for (int j = -2; j <= 12; ++j)
            for (int i = -2; i <= 12; ++i)
                pts.push_back({double(i), double(j), double(k)});

    SdfComputeBackend gpu;
    std::printf("GPU compute backend available: %s\n", gpu.available() ? "YES" : "NO");
    if (!gpu.available()) {
        std::printf("  (no GL context / no compute shader support -> skip, CPU BVH remains production path)\n");
        std::printf("0 checks, 0 failures (SKIPPED)\n");
        return 0;
    }

    const std::vector<float> gd = gpu.computeDistances(pts, flattenTris(box));
    if (gd.size() != pts.size()) {
        std::printf("FAIL: gpu returned %zu distances, expected %zu\n", gd.size(), pts.size());
        return 1;
    }

    double maxErr = 0.0;
    for (std::size_t i = 0; i < pts.size(); ++i) {
        const double cpu = bvh.nearestDistance(pts[i]);
        const double g = double(gd[i]);
        const double tol = 5e-4 * std::max(1.0, std::fabs(cpu));
        const double err = std::fabs(g - cpu);
        if (err > maxErr) maxErr = err;
        if (err > tol) {
            ++failures;
            std::printf("FAIL pt(%g,%g,%g): gpu=%.6f cpu=%.6f err=%.6g\n",
                        pts[i].x, pts[i].y, pts[i].z, g, cpu, err);
        }
    }
    std::printf("correctness: %zu points, max |gpu-cpu| = %.6g\n", pts.size(), maxErr);

    // ---- 2) 计时:约 2 万面片 + 2 万采样点,GPU vs CPU ----
    const TriMesh big = makeSubdividedBox({0, 0, 0}, {10, 10, 10}, 40);  // 12*40*40=19200 三角形
    const TriangleBvh bigBvh(big);

    std::vector<Vec3> bigPts;
    const int n = 27;  // 27^3 ≈ 19683 采样点
    for (int k = 0; k < n; ++k)
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i)
                bigPts.push_back({-1.0 + 12.0 * double(i) / (n - 1),
                                  -1.0 + 12.0 * double(j) / (n - 1),
                                  -1.0 + 12.0 * double(k) / (n - 1)});

    const auto c0 = std::chrono::high_resolution_clock::now();
    double cpuSum = 0.0;
    for (const Vec3& p : bigPts) cpuSum += bigBvh.nearestDistance(p);
    const auto c1 = std::chrono::high_resolution_clock::now();

    const auto g0 = std::chrono::high_resolution_clock::now();
    const std::vector<float> bigGpu = gpu.computeDistances(bigPts, flattenTris(big));
    const auto g1 = std::chrono::high_resolution_clock::now();

    std::printf("timing: %zu tris, %zu points | CPU(BVH) %.1f ms | GPU %.1f ms | speedup %.1fx (cpuSum=%.1f)\n",
                big.triangles.size(), bigPts.size(), ms(c0, c1),
                bigGpu.empty() ? 0.0 : ms(g0, g1),
                bigGpu.empty() ? 0.0 : ms(c0, c1) / std::max(ms(g0, g1), 1e-9), cpuSum);

    std::printf("%d failures\n", failures);
    return failures == 0 ? 0 : 1;
}
