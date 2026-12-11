// Phase 6 单元测试:Chunk 网格 LOD(顶点聚类抽稀,技术方案 §11.4 可选)。
// 纯 CPU,无 GL。验证:抽稀后三角形数减少、无退化三角形、顶点仍在原包围盒内、
// 非法参数原样返回。

#include "Sim/Chunk/chunk.h"
#include "Sim/Render/mesh_lod.h"
#include "test_runner.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace {

using camx::sim::ChunkMesh;
using camx::sim::MeshVertex;

// 平面 z=0,范围 [0,1]×[0,1],n×n 四边形细分,flat shading(法线 +Z)。
ChunkMesh makePlane(int n) {
    ChunkMesh m;
    m.bounds.min = {0.0, 0.0, 0.0};
    m.bounds.max = {1.0, 1.0, 0.0};
    const double cell = 1.0 / static_cast<double>(n);
    auto addTri = [&](double ax, double ay, double bx, double by, double cx, double cy) {
        const std::uint32_t base = static_cast<std::uint32_t>(m.vertices.size());
        m.vertices.push_back({static_cast<float>(ax), static_cast<float>(ay), 0.0f, 0.0f, 0.0f,
                              1.0f});
        m.vertices.push_back({static_cast<float>(bx), static_cast<float>(by), 0.0f, 0.0f, 0.0f,
                              1.0f});
        m.vertices.push_back({static_cast<float>(cx), static_cast<float>(cy), 0.0f, 0.0f, 0.0f,
                              1.0f});
        m.indices.push_back(base);
        m.indices.push_back(base + 1u);
        m.indices.push_back(base + 2u);
    };
    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            const double x0 = i * cell, y0 = j * cell;
            const double x1 = (i + 1) * cell, y1 = (j + 1) * cell;
            addTri(x0, y0, x1, y0, x0, y1);
            addTri(x1, y0, x1, y1, x0, y1);
        }
    }
    return m;
}

// 平面 z 上的网格,范围 [x0,x1]×[y0,y1],nx×ny 细分。
ChunkMesh makePlaneRange(double x0, double x1, double y0, double y1, double z, int nx,
                         int ny) {
    ChunkMesh m;
    m.bounds.min = {x0, y0, z};
    m.bounds.max = {x1, y1, z};
    const double cx = (x1 - x0) / static_cast<double>(nx);
    const double cy = (y1 - y0) / static_cast<double>(ny);
    auto addTri = [&](double ax, double ay, double bx, double by, double cx_, double cy_) {
        const std::uint32_t base = static_cast<std::uint32_t>(m.vertices.size());
        m.vertices.push_back({static_cast<float>(ax), static_cast<float>(ay),
                              static_cast<float>(z), 0.0f, 0.0f, 1.0f});
        m.vertices.push_back({static_cast<float>(bx), static_cast<float>(by),
                              static_cast<float>(z), 0.0f, 0.0f, 1.0f});
        m.vertices.push_back({static_cast<float>(cx_), static_cast<float>(cy_),
                              static_cast<float>(z), 0.0f, 0.0f, 1.0f});
        m.indices.push_back(base);
        m.indices.push_back(base + 1u);
        m.indices.push_back(base + 2u);
    };
    for (int j = 0; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) {
            const double ax = x0 + i * cx, ay = y0 + j * cy;
            const double bx = x0 + (i + 1) * cx, by = y0 + (j + 1) * cy;
            addTri(ax, ay, bx, ay, ax, by);
            addTri(bx, ay, bx, by, ax, by);
        }
    }
    return m;
}

} // namespace

int main() {
    using namespace camx::sim;

    // 非法参数 / 空网格:原样返回。
    {
        const ChunkMesh plane = makePlane(4);
        const ChunkMesh same = decimateChunkMesh(plane, 0.0);
        CHECK(same.indices.size() == plane.indices.size());
        ChunkMesh empty;
        const ChunkMesh e2 = decimateChunkMesh(empty, 1.0);
        CHECK(e2.empty());
    }

    // 抽稀:n=16 平面(512 三角形),cellSize=0.25 → 三角形数显著减少。
    {
        const ChunkMesh plane = makePlane(16);
        CHECK(plane.indices.size() == 512 * 3);
        const ChunkMesh lod = decimateChunkMesh(plane, 0.25);
        CHECK(lod.indices.size() % 3 == 0);
        CHECK(lod.indices.size() < plane.indices.size());
        // LOD 也按 (位置, 法线) 去重:平面区域顶点数远小于 3×三角形数。
        CHECK(lod.vertices.size() < lod.indices.size());

        // 无退化三角形:每个输出三角形三点不同且面积 > 0。
        for (std::size_t t = 0; t + 2 < lod.indices.size(); t += 3) {
            const MeshVertex& a = lod.vertices[lod.indices[t]];
            const MeshVertex& b = lod.vertices[lod.indices[t + 1]];
            const MeshVertex& c = lod.vertices[lod.indices[t + 2]];
            const double ux = b.px - a.px, uy = b.py - a.py;
            const double vx = c.px - a.px, vy = c.py - a.py;
            const double area = ux * vy - uy * vx;
            CHECK(std::fabs(area) > 1e-12);
        }

        // 输出顶点仍在原包围盒内(聚类平均不越界)。
        for (const MeshVertex& v : lod.vertices) {
            CHECK(v.px >= -1e-6f && v.px <= 1.0f + 1e-6f);
            CHECK(v.py >= -1e-6f && v.py <= 1.0f + 1e-6f);
            CHECK(v.pz >= -1e-6f && v.pz <= 1e-6f);
        }
    }

    // cellSize 越大,抽稀越狠。
    {
        const ChunkMesh plane = makePlane(16);
        const ChunkMesh coarse = decimateChunkMesh(plane, 0.5);
        const ChunkMesh finer = decimateChunkMesh(plane, 0.125);
        CHECK(coarse.indices.size() < finer.indices.size());
    }

    // 相邻 chunk 用同一 cellSize 抽稀后,公共边界必须重合(不能出现块间裂缝)。
    // 两个 chunk 各自独立抽稀,旧的「chunk 局部原点 + 聚类平均」会让边界顶点分别
    // 向各自内部收缩,显示成一格一格的独立方块。
    {
        const ChunkMesh a = makePlaneRange(0.0, 10.0, 0.0, 10.0, 0.0, 40, 40);
        const ChunkMesh b = makePlaneRange(10.0, 20.0, 0.0, 10.0, 0.0, 40, 40);
        const ChunkMesh la = decimateChunkMesh(a, 3.0);
        const ChunkMesh lb = decimateChunkMesh(b, 3.0);
        CHECK(!la.empty() && !lb.empty());
        double maxAx = -1e30;
        double minBx = 1e30;
        for (const MeshVertex& v : la.vertices) maxAx = std::max(maxAx, (double)v.px);
        for (const MeshVertex& v : lb.vertices) minBx = std::min(minBx, (double)v.px);
        CHECK_NEAR(maxAx, minBx, 1e-6);
    }

    return camx::test::reportAndExit();
}
