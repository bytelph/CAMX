// GPU marching cubes 后端验证(论文 §2.4.2 / §5,P4)。
// 1) 正确性:球体 SDF 规则网格(含 n=1 的 2×2×2 Face 叶子路径),GPU 计算着色器与
//    CPU marchingCubes 对比——三角面片数(拓扑)逐位一致,包围盒(几何)在 float 插值
//    容差内一致。顶点按原子计数器顺序写回,顺序不确定,故不逐顶点对齐比较。
// 2) 计时:较大网格(96³ 体素)对比 GPU vs CPU,验证 GPU 批量 MC 的量级。
// 无 GPU / 不支持 4.3 计算着色器 → graceful skip(CPU 仍是生产路径)。

#include "Sim/gpu/mc_compute.h"
#include "Sim/marching_cubes.h"
#include "Sim/sim_types.h"

#include <algorithm>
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

// 规则网格 → 展平 SDF(float) + 每体素描述符,与 OctreeStock::reconstructSurfaceGpu 的
// Bricks 路径逐位一致:i/j/k 体素序,索引 ((i*np+j)*np+k)。
void buildDescriptors(const std::vector<double>& sdf, int n, const Vec3& origin, double cell,
                      std::vector<float>& sdfFlat, std::vector<McVoxelDesc>& descs) {
    const int np = n + 1;
    sdfFlat.clear();
    sdfFlat.reserve(sdf.size());
    for (double v : sdf) sdfFlat.push_back(float(v));
    descs.clear();
    descs.reserve(std::size_t(n) * std::size_t(n) * std::size_t(n));
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j)
            for (int k = 0; k < n; ++k) {
                McVoxelDesc d;
                d.sdfBase = (i * np + j) * np + k;
                d.np = np;
                d.ox = float(origin.x + double(i) * cell);
                d.oy = float(origin.y + double(j) * cell);
                d.oz = float(origin.z + double(k) * cell);
                d.cell = float(cell);
                descs.push_back(d);
            }
}

} // namespace

int main() {
    int failures = 0;

    McComputeBackend gpu;
    std::printf("GPU MC backend available: %s\n", gpu.available() ? "YES" : "NO");
    if (!gpu.available()) {
        std::printf("  (no GL context / no compute shader support -> skip, CPU MC remains production path)\n");
        std::printf("0 checks, 0 failures (SKIPPED)\n");
        return 0;
    }

    // 球体 SDF:[-1,1]^3,中心原点,半径 0.6。
    auto sphereSdf = [](const Vec3& p) {
        return std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z) - 0.6;
    };

    for (int n : {24, 48}) {
        const Vec3 origin{-1.0, -1.0, -1.0};
        const double cell = 2.0 / double(n);
        const int np = n + 1;
        std::vector<double> sdf(std::size_t(np) * std::size_t(np) * std::size_t(np));
        for (int i = 0; i < np; ++i)
            for (int j = 0; j < np; ++j)
                for (int k = 0; k < np; ++k)
                    sdf[(std::size_t(i) * np + j) * np + k] =
                        sphereSdf(origin + Vec3(double(i) * cell, double(j) * cell,
                                                double(k) * cell));

        const TriMesh cpu = marchingCubes(sdf, n, origin, cell, 0.0);

        std::vector<float> sdfFlat;
        std::vector<McVoxelDesc> descs;
        buildDescriptors(sdf, n, origin, cell, sdfFlat, descs);
        TriMesh g;
        if (!gpu.extract(g, sdfFlat, sdf, descs, 0.0)) {
            std::printf("FAIL n=%d: extract returned false\n", n);
            return 1;
        }

        // 拓扑逐位一致(三角面片数,顶点数 = 3×三角数)。
        if (g.triangles.size() != cpu.triangles.size() ||
            g.vertices.size() != cpu.vertices.size()) {
            ++failures;
            std::printf("FAIL n=%d: gpu tris=%zu verts=%zu vs cpu tris=%zu verts=%zu\n",
                        n, g.triangles.size(), g.vertices.size(),
                        cpu.triangles.size(), cpu.vertices.size());
            continue;
        }

        // 几何:包围盒在 float 插值容差内一致。
        const Aabb cb = cpu.boundingBox();
        const Aabb gb = g.boundingBox();
        const double tol = 1e-3;
        double maxErr = std::max({
            std::fabs(cb.min.x - gb.min.x), std::fabs(cb.min.y - gb.min.y),
            std::fabs(cb.min.z - gb.min.z), std::fabs(cb.max.x - gb.max.x),
            std::fabs(cb.max.y - gb.max.y), std::fabs(cb.max.z - gb.max.z)});
        if (maxErr > tol) {
            ++failures;
            std::printf("FAIL n=%d: bbox gpu[min(%g,%g,%g) max(%g,%g,%g)] "
                        "cpu[min(%g,%g,%g) max(%g,%g,%g)] err=%g\n",
                        n, gb.min.x, gb.min.y, gb.min.z, gb.max.x, gb.max.y, gb.max.z,
                        cb.min.x, cb.min.y, cb.min.z, cb.max.x, cb.max.y, cb.max.z, maxErr);
        }
        std::printf("correctness n=%d: %zu tris, %zu verts, bbox err=%.3g\n",
                    n, cpu.triangles.size(), cpu.vertices.size(), maxErr);
    }

    // Face 叶子路径(n=1,2×2×2):对角平面 x+y+z=0.5,仅 1 顶点在内 → 1 三角形。
    {
        const Vec3 origin{0.0, 0.0, 0.0};
        const double cell = 1.0;
        std::vector<double> sdf(8);
        for (int x = 0; x < 2; ++x)
            for (int y = 0; y < 2; ++y)
                for (int z = 0; z < 2; ++z)
                    sdf[x * 4 + y * 2 + z] = double(x + y + z) - 0.5;

        const TriMesh cpu = marchingCubes(sdf, 1, origin, cell, 0.0);
        std::vector<float> sdfFlat;
        std::vector<McVoxelDesc> descs;
        buildDescriptors(sdf, 1, origin, cell, sdfFlat, descs);
        TriMesh g;
        if (!gpu.extract(g, sdfFlat, sdf, descs, 0.0) ||
            g.triangles.size() != cpu.triangles.size()) {
            ++failures;
            std::printf("FAIL n=1 (face leaf): gpu tris=%zu vs cpu tris=%zu\n",
                        g.triangles.size(), cpu.triangles.size());
        } else {
            std::printf("correctness n=1 (face leaf): %zu tris\n", cpu.triangles.size());
        }
    }

    // ── 精确顶点比对:含毛坯底边界 (-0) 的钻孔叶子(复现 cubeIndex 144)───────
    // 底叶子(z=0 处为毛坯面,SDF=-0)与顶叶子(z 不变)顶点序各异;GPU vs CPU 逐位比对。
    {
        const double cell = 0.625;
        // 底叶子 [(2.5,4.375,0)-(3.125,5,0.625)],含 z=0 边界 -0。
        const double bottom[8] = {-0.0, -0.576941016011, -0.0, -0.5,
                                  -0.0, 0.0235764623948, -0.0, 0.125};
        // 顶叶子 [(2.5,4.375,18.125)-(3.125,5,18.75)],z 不变。
        const double top[8] = {-0.576941016011, -0.576941016011, -0.5, -0.5,
                               0.0235764623948, 0.0235764623948, 0.125, 0.125};

        std::vector<float> sdfFlat;
        std::vector<double> sdfDbl;
        std::vector<McVoxelDesc> descs;
        TriMesh cpu;
        auto addLeaf = [&](const double* s, const Vec3& origin) {
            const int32_t base = int32_t(sdfFlat.size());
            for (int i = 0; i < 8; ++i) {
                sdfFlat.push_back(float(s[i]));
                sdfDbl.push_back(s[i]);
            }
            McVoxelDesc d;
            d.sdfBase = base; d.np = 2;
            d.ox = float(origin.x); d.oy = float(origin.y); d.oz = float(origin.z);
            d.cell = float(cell);
            descs.push_back(d);
            marchingCubesAppend(cpu, s, 1, origin, cell, 0.0);
        };
        addLeaf(bottom, {2.5, 4.375, 0.0});
        addLeaf(top,    {2.5, 4.375, 18.125});

        TriMesh g;
        const bool ok = gpu.extract(g, sdfFlat, sdfDbl, descs, 0.0);
        bool match = ok && g.triangles.size() == cpu.triangles.size() &&
                     g.vertices.size() == cpu.vertices.size();
        double vMax = 0.0;
        if (match) {
            auto vl = [](const Vec3& a, const Vec3& b) {
                if (a.x != b.x) return a.x < b.x;
                if (a.y != b.y) return a.y < b.y;
                return a.z < b.z;
            };
            std::vector<Vec3> vg = g.vertices, vc = cpu.vertices;
            std::sort(vg.begin(), vg.end(), vl);
            std::sort(vc.begin(), vc.end(), vl);
            for (std::size_t i = 0; i < vg.size(); ++i) {
                vMax = std::max(vMax, std::max({
                    std::fabs(vg[i].x - vc[i].x), std::fabs(vg[i].y - vc[i].y),
                    std::fabs(vg[i].z - vc[i].z)}));
                if (vMax > 1e-3) {
                    std::printf("  boundary vtx[%zu] gpu=(%.6f,%.6f,%.6f) cpu=(%.6f,%.6f,%.6f)\n",
                                i, vg[i].x, vg[i].y, vg[i].z, vc[i].x, vc[i].y, vc[i].z);
                    break;
                }
            }
            match = vMax <= 1e-3;
        }
        if (!match) {
            ++failures;
            std::printf("FAIL boundary leaves: gpu tris=%zu verts=%zu vs cpu tris=%zu "
                        "verts=%zu, vertex-maxdiff=%.6g\n",
                        g.triangles.size(), g.vertices.size(), cpu.triangles.size(),
                        cpu.vertices.size(), vMax);
        } else {
            std::printf("correctness boundary leaves: %zu tris, vertex-maxdiff=%.3g\n",
                        cpu.triangles.size(), vMax);
        }
    }

    // ── 精确顶点比对:圆柱侧壁 SDF(复现钻孔布尔后的几何错位)────────────────
    // 沿 z 摆放多个 2×2×2 Face 叶子(各不同原点),GPU 批量 vs CPU 逐叶子,顶点排序
    // 多重集逐位比对(拓扑一致但位置错位的 bug 会被捕获)。
    {
        auto cylSdf = [](const Vec3& p) {
            const double dx = p.x - 5.0, dy = p.y - 5.0;
            return 2.0 - std::sqrt(dx * dx + dy * dy);
        };
        const double cell = 0.625;
        const int nLeaves = 8;  // z 从 0 到 4.375(>2 片,避免单叶子的对称掩盖)
        std::vector<float> sdfFlat;
        std::vector<double> sdfDbl;
        std::vector<McVoxelDesc> descs;
        sdfFlat.reserve(std::size_t(nLeaves) * 8);
        sdfDbl.reserve(std::size_t(nLeaves) * 8);
        descs.reserve(nLeaves);
        TriMesh cpu;
        for (int zl = 0; zl < nLeaves; ++zl) {
            const Vec3 origin{2.5, 4.375, double(zl) * cell};
            double s[8];
            for (int x = 0; x < 2; ++x)
                for (int y = 0; y < 2; ++y)
                    for (int z = 0; z < 2; ++z) {
                        const Vec3 p = origin + Vec3(double(x) * cell, double(y) * cell,
                                                     double(z) * cell);
                        const double v = cylSdf(p);
                        s[x * 4 + y * 2 + z] = v;
                        sdfFlat.push_back(float(v));
                        sdfDbl.push_back(v);
                    }
            McVoxelDesc d;
            d.sdfBase = int32_t(zl * 8);
            d.np = 2;
            d.ox = float(origin.x);
            d.oy = float(origin.y);
            d.oz = float(origin.z);
            d.cell = float(cell);
            descs.push_back(d);
            marchingCubesAppend(cpu, s, 1, origin, cell, 0.0);
        }
        TriMesh g;
        const bool ok = gpu.extract(g, sdfFlat, sdfDbl, descs, 0.0);
        bool match = ok && g.triangles.size() == cpu.triangles.size() &&
                     g.vertices.size() == cpu.vertices.size();
        double vMax = 0.0;
        if (match) {
            auto vl = [](const Vec3& a, const Vec3& b) {
                if (a.x != b.x) return a.x < b.x;
                if (a.y != b.y) return a.y < b.y;
                return a.z < b.z;
            };
            std::vector<Vec3> vg = g.vertices, vc = cpu.vertices;
            std::sort(vg.begin(), vg.end(), vl);
            std::sort(vc.begin(), vc.end(), vl);
            for (std::size_t i = 0; i < vg.size(); ++i) {
                vMax = std::max(vMax, std::max({
                    std::fabs(vg[i].x - vc[i].x), std::fabs(vg[i].y - vc[i].y),
                    std::fabs(vg[i].z - vc[i].z)}));
                if (vMax > 1e-3) {
                    std::printf("  cyl vtx[%zu] gpu=(%.6f,%.6f,%.6f) cpu=(%.6f,%.6f,%.6f)\n",
                                i, vg[i].x, vg[i].y, vg[i].z, vc[i].x, vc[i].y, vc[i].z);
                    break;
                }
            }
            match = vMax <= 1e-3;
        }
        if (!match) {
            ++failures;
            std::printf("FAIL cylinder face-leaves: gpu tris=%zu verts=%zu vs cpu tris=%zu "
                        "verts=%zu, vertex-maxdiff=%.6g\n",
                        g.triangles.size(), g.vertices.size(), cpu.triangles.size(),
                        cpu.vertices.size(), vMax);
        } else {
            std::printf("correctness cylinder face-leaves: %zu tris, vertex-maxdiff=%.3g\n",
                        cpu.triangles.size(), vMax);
        }
    }

    // 计时:96³ 体素,GPU vs CPU。
    {
        const int n = 96;
        const Vec3 origin{-1.0, -1.0, -1.0};
        const double cell = 2.0 / double(n);
        const int np = n + 1;
        std::vector<double> sdf(std::size_t(np) * std::size_t(np) * std::size_t(np));
        for (int i = 0; i < np; ++i)
            for (int j = 0; j < np; ++j)
                for (int k = 0; k < np; ++k)
                    sdf[(std::size_t(i) * np + j) * np + k] =
                        sphereSdf(origin + Vec3(double(i) * cell, double(j) * cell,
                                                double(k) * cell));

        const auto c0 = std::chrono::high_resolution_clock::now();
        const TriMesh cpu = marchingCubes(sdf, n, origin, cell, 0.0);
        const auto c1 = std::chrono::high_resolution_clock::now();

        std::vector<float> sdfFlat;
        std::vector<McVoxelDesc> descs;
        buildDescriptors(sdf, n, origin, cell, sdfFlat, descs);
        TriMesh g;
        const auto g0 = std::chrono::high_resolution_clock::now();
        const bool ok = gpu.extract(g, sdfFlat, sdf, descs, 0.0);
        const auto g1 = std::chrono::high_resolution_clock::now();

        if (!ok || g.triangles.size() != cpu.triangles.size())
            std::printf("timing n=%d: gpu failed/diverged (tris gpu=%zu cpu=%zu)\n",
                        n, g.triangles.size(), cpu.triangles.size());
        else
            std::printf("timing n=%d: %zu tris | CPU %.1f ms | GPU %.1f ms | speedup %.1fx\n",
                        n, cpu.triangles.size(), ms(c0, c1), ms(g0, g1),
                        ms(c0, c1) / std::max(ms(g0, g1), 1e-9));
    }

    std::printf("%d failures\n", failures);
    return failures == 0 ? 0 : 1;
}
