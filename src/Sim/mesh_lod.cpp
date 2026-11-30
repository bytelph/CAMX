#include "Sim/mesh_lod.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace camx::sim {

TriMesh decimateMesh(const TriMesh& mesh, double clusterSize) {
    TriMesh out;
    const std::size_t n = mesh.vertices.size();
    if (clusterSize <= 0.0 || n == 0 || mesh.triangles.empty())
        return out;

    const double inv = 1.0 / clusterSize;

    // 顶点量化到 clusterSize 正交格点(整数坐标)。工件网格坐标范围有限,格点数很小,
    // 故用「稠密网格」做 O(n) 聚类,避免 Debug 下 std::sort 13 万顶点近 80ms 的开销。
    std::vector<int64_t> qx(n), qy(n), qz(n);
    int64_t minx = 0, miny = 0, minz = 0, maxx = 0, maxy = 0, maxz = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const Vec3& v = mesh.vertices[i];
        qx[i] = int64_t(std::llround(v.x * inv));
        qy[i] = int64_t(std::llround(v.y * inv));
        qz[i] = int64_t(std::llround(v.z * inv));
        if (i == 0) {
            minx = maxx = qx[i];
            miny = maxy = qy[i];
            minz = maxz = qz[i];
        } else {
            if (qx[i] < minx) minx = qx[i]; else if (qx[i] > maxx) maxx = qx[i];
            if (qy[i] < miny) miny = qy[i]; else if (qy[i] > maxy) maxy = qy[i];
            if (qz[i] < minz) minz = qz[i]; else if (qz[i] > maxz) maxz = qz[i];
        }
    }

    const int64_t nx = maxx - minx + 1;
    const int64_t ny = maxy - miny + 1;
    const int64_t nz = maxz - minz + 1;
    const int64_t nxy = nx * ny;
    const int64_t total = nxy * nz;

    // 溢出或格点数异常大(工件网格不会出现)→ 安全降级:原样返回,不抽稀。
    const bool bad = nx <= 0 || ny <= 0 || nz <= 0 ||
                     nxy / nx != ny || total / nz != nxy || total > (int64_t(1) << 24);
    if (bad)
        return mesh;

    // 稠密网格累加:每格累加顶点坐标和 + 计数(按输入顶点顺序累加,形心确定)。
    std::vector<double> sx(std::size_t(total), 0.0);
    std::vector<double> sy(std::size_t(total), 0.0);
    std::vector<double> sz(std::size_t(total), 0.0);
    std::vector<uint32_t> cnt(std::size_t(total), 0);
    std::vector<uint32_t> cellOf(n);
    for (std::size_t i = 0; i < n; ++i) {
        const int64_t ix = qx[i] - minx;
        const int64_t iy = qy[i] - miny;
        const int64_t iz = qz[i] - minz;
        const uint32_t c = uint32_t(iz * nxy + iy * nx + ix);
        cellOf[i] = c;
        sx[c] += mesh.vertices[i].x;
        sy[c] += mesh.vertices[i].y;
        sz[c] += mesh.vertices[i].z;
        ++cnt[c];
    }

    // 按线性扫序给非空格分配紧凑索引,并输出形心顶点(顺序确定)。
    const uint32_t kSentinel = 0xFFFFFFFFu;
    std::vector<uint32_t> cellIndex(std::size_t(total), kSentinel);
    out.vertices.reserve(n);
    for (int64_t c = 0; c < total; ++c) {
        if (cnt[c] == 0)
            continue;
        const uint32_t idx = uint32_t(out.vertices.size());
        const double k = 1.0 / double(cnt[c]);
        out.vertices.push_back({sx[c] * k, sy[c] * k, sz[c] * k});
        cellIndex[c] = idx;
    }

    // 重映射三角形,退化(≥2 顶点同格)丢弃。
    out.triangles.reserve(mesh.triangles.size());
    for (const auto& t : mesh.triangles) {
        const uint32_t a = cellIndex[cellOf[t[0]]];
        const uint32_t b = cellIndex[cellOf[t[1]]];
        const uint32_t c = cellIndex[cellOf[t[2]]];
        if (a == b || b == c || a == c)
            continue;
        out.triangles.push_back({a, b, c});
    }
    return out;
}

} // namespace camx::sim
