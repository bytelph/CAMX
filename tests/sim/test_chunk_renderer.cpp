// Phase 5 单元测试:Chunk Mesh GPU 上传与双缓冲(技术方案 §11.2 / §11.3)。
//
// 覆盖:
//   - VAO/VBO/EBO 创建与顶点布局(位置 + 法线)
//   - 容量足够时 glBufferSubData 局部更新(不重配,复用缓冲)
//   - 容量不足时 glBufferData 重配
//   - front/back 双缓冲:重建期间旧 front 保持,发布后交换
//
// 无 GL 3.3 可用时优雅跳过(返回 0)。绘制/着色器留给 GUI 集成(Phase 6)。

#include "Sim/Chunk/chunk.h"
#include "Sim/Render/chunk_renderer.h"
#include "Sim/Render/gpu_mesh.h"
#include "Sim/Sweep/gl_wgl.h"
#include "test_runner.h"

#include <cstdint>
#include <cstdio>
#include <utility>

namespace {

using camx::sim::ChunkMesh;
using camx::sim::ChunkRenderer;
using camx::sim::GpuMeshHandle;
using camx::sim::MeshVertex;
using camx::sim::WglContext;

ChunkMesh makeMesh(std::size_t nTri) {
    ChunkMesh m;
    m.vertices.reserve(nTri * 3);
    m.indices.reserve(nTri * 3);
    for (std::size_t t = 0; t < nTri; ++t) {
        const float x = static_cast<float>(t);
        const std::uint32_t b = static_cast<std::uint32_t>(t * 3);
        m.vertices.push_back({x, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f});
        m.vertices.push_back({x + 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f});
        m.vertices.push_back({x, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f});
        m.indices.push_back(b);
        m.indices.push_back(b + 1u);
        m.indices.push_back(b + 2u);
    }
    return m;
}

} // namespace

int main() {
    using namespace camx::sim;

    WglContext ctx;
    if (!ctx.valid()) {
        std::printf("SKIP: GPU 不可用(%s)\n", ctx.error().c_str());
        return 0;
    }
    if (!ctx.makeCurrent()) {
        std::printf("SKIP: 无法绑定 GL 上下文(%s)\n", ctx.error().c_str());
        return 0;
    }

    ChunkRenderer renderer(ctx);

    // ================= 上传 + 容量策略 + 双缓冲 =================
    GpuMeshHandle front, back;

    // 首次上传(2 三角形 → 6 顶点 / 6 索引)→ 重配。
    {
        const ChunkMesh meshSmall = makeMesh(2);
        bool realloc = false;
        const bool ok = renderer.upload(back, meshSmall, &realloc);
        CHECK(ok);
        CHECK(realloc);
        CHECK(back.indexCount == 6);
        CHECK(back.vertexCapacityBytes == 6 * sizeof(MeshVertex));
        CHECK(back.indexCapacityBytes == 6 * sizeof(std::uint32_t));
    }

    // 更小网格(1 三角形)→ 容量足够,glBufferSubData 局部更新,不重配。
    {
        const ChunkMesh meshSmaller = makeMesh(1);
        bool realloc = true;
        const bool ok = renderer.upload(back, meshSmaller, &realloc);
        CHECK(ok);
        CHECK(!realloc);
        CHECK(back.indexCount == 3);
        CHECK(back.vertexCapacityBytes == 6 * sizeof(MeshVertex)); // 容量保留不缩小
    }

    // 发布到 front,再在 back 上传更大网格 → 重建期间 front 保持不变(§11.3)。
    std::swap(front, back); // front 持有当前稳定网格
    {
        const ChunkMesh bigger = makeMesh(10); // 30 顶点 / 30 索引
        bool realloc = false;
        const bool ok = renderer.upload(back, bigger, &realloc);
        CHECK(ok);
        CHECK(realloc);
        CHECK(front.indexCount == 3); // 重建期间旧 front 未被破坏
        std::swap(front, back);
        CHECK(front.indexCount == 30); // 发布后 front 换为新网格
    }

    // 复用旧 front 缓冲:back 现持有上一代句柄(容量 6 顶点),上传同尺寸走 subdata。
    {
        const ChunkMesh same = makeMesh(2); // 6 顶点 ≤ 容量 6,不应重配
        bool realloc = true;
        const bool ok = renderer.upload(back, same, &realloc);
        CHECK(ok);
        CHECK(!realloc); // 复用容量,不重配
        CHECK(back.indexCount == 6);
    }

    // ================= 释放 =================
    renderer.release(front);
    renderer.release(back);
    CHECK(front.vao == 0 && front.vbo == 0 && front.ebo == 0);
    CHECK(back.vao == 0 && back.vbo == 0 && back.ebo == 0);

    ctx.doneCurrent();
    return camx::test::reportAndExit();
}
