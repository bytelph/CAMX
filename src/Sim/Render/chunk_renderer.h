#pragma once

// Chunk 网格 GPU 上传(技术方案 §11.2)。为每个 Chunk 维护 VAO/VBO/EBO:容量足够时用
// glBufferSubData 局部更新,不足时 glBufferData 重配(§11.2「不要每次切削创建/销毁
// VAO/VBO/EBO」)。front/back 双缓冲由 Chunk 持有、由调用方配合交换(§11.3)。
// Qt-free;绘制/着色器留给 GUI 集成(Phase 6),本阶段只负责上传。

#include "Sim/Chunk/chunk.h"
#include "Sim/Render/gpu_mesh.h"
#include "Sim/Sweep/gl_wgl.h"

#include <string>

namespace camx::sim {

class ChunkRenderer {
public:
    explicit ChunkRenderer(WglContext& ctx) : ctx_(ctx) {}

    bool available() const { return ctx_.valid(); }
    const std::string& error() const { return ctx_.error(); }

    // 上传 mesh 到 handle 对应的 VAO/VBO/EBO。返回是否成功;outReallocated 表示是否发生
    // 容量重配(超过旧容量)。调用前须保证上下文 current。
    bool upload(GpuMeshHandle& h, const ChunkMesh& mesh, bool* outReallocated = nullptr);

    // 释放 handle 持有的 GPU 资源。
    void release(GpuMeshHandle& h);

private:
    WglContext& ctx_;
};

} // namespace camx::sim
