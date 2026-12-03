#pragma once

// GPU 网格句柄(技术方案 §11.2)。每个 Chunk 一套 VAO/VBO/EBO;容量足够时用
// glBufferSubData 局部更新,不足时重配。front/back 双缓冲由 Chunk 持有(§11.3)。

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <GL/gl.h>

#include <cstddef>

namespace camx::sim {

struct GpuMeshHandle {
    GLuint vao = 0;
    GLuint vbo = 0;
    GLuint ebo = 0;
    GLsizei indexCount = 0;
    std::size_t vertexCapacityBytes = 0;
    std::size_t indexCapacityBytes = 0;
};

// 前向声明释放函数(定义在 chunk_renderer.cpp,避免本头引入 GlProc 依赖)。
struct GlProc;
void releaseGpuMesh(GpuMeshHandle& h, const GlProc& gl);

} // namespace camx::sim
