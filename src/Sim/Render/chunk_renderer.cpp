#include "Sim/Render/chunk_renderer.h"

#include <cstddef>
#include <cstdint>

namespace camx::sim {

void releaseGpuMesh(GpuMeshHandle& h, const GlProc& gl) {
    if (h.vbo != 0) {
        gl.deleteBuffers(1, &h.vbo);
        h.vbo = 0;
    }
    if (h.ebo != 0) {
        gl.deleteBuffers(1, &h.ebo);
        h.ebo = 0;
    }
    if (h.vao != 0) {
        gl.deleteVertexArrays(1, &h.vao);
        h.vao = 0;
    }
    h.indexCount = 0;
    h.vertexCapacityBytes = 0;
    h.indexCapacityBytes = 0;
}

bool ChunkRenderer::upload(GpuMeshHandle& h, const ChunkMesh& mesh, bool* outReallocated) {
    GlProc& gl = ctx_.gl;
    bool reallocated = false;

    if (h.vao == 0) {
        gl.genVertexArrays(1, &h.vao);
        gl.genBuffers(1, &h.vbo);
        gl.genBuffers(1, &h.ebo);
        gl.bindVertexArray(h.vao);

        // 顶点布局:location 0 = 位置(3×float),location 1 = 法线(3×float)。
        gl.bindBuffer(GL_ARRAY_BUFFER, h.vbo);
        gl.enableVertexAttribArray(0);
        gl.vertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(MeshVertex),
                               reinterpret_cast<const void*>(0));
        gl.enableVertexAttribArray(1);
        gl.vertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(MeshVertex),
                               reinterpret_cast<const void*>(offsetof(MeshVertex, nx)));
        gl.bindBuffer(GL_ELEMENT_ARRAY_BUFFER, h.ebo);
        gl.bindVertexArray(0);
    }

    const std::size_t vBytes = mesh.vertices.size() * sizeof(MeshVertex);
    const std::size_t iBytes = mesh.indices.size() * sizeof(std::uint32_t);

    gl.bindVertexArray(h.vao);
    gl.bindBuffer(GL_ARRAY_BUFFER, h.vbo);
    if (mesh.vertices.empty()) {
        gl.bufferData(GL_ARRAY_BUFFER, 0, nullptr, GL_STATIC_DRAW);
        h.vertexCapacityBytes = 0;
    } else if (vBytes <= h.vertexCapacityBytes) {
        gl.bufferSubData(GL_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(vBytes),
                         mesh.vertices.data());
    } else {
        gl.bufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(vBytes), mesh.vertices.data(),
                      GL_STATIC_DRAW);
        h.vertexCapacityBytes = vBytes;
        reallocated = true;
    }

    gl.bindBuffer(GL_ELEMENT_ARRAY_BUFFER, h.ebo);
    if (mesh.indices.empty()) {
        gl.bufferData(GL_ELEMENT_ARRAY_BUFFER, 0, nullptr, GL_STATIC_DRAW);
        h.indexCapacityBytes = 0;
    } else if (iBytes <= h.indexCapacityBytes) {
        gl.bufferSubData(GL_ELEMENT_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(iBytes),
                         mesh.indices.data());
    } else {
        gl.bufferData(GL_ELEMENT_ARRAY_BUFFER, static_cast<GLsizeiptr>(iBytes),
                      mesh.indices.data(), GL_STATIC_DRAW);
        h.indexCapacityBytes = iBytes;
        reallocated = true;
    }
    gl.bindVertexArray(0);

    h.indexCount = static_cast<GLsizei>(mesh.indices.size());
    if (outReallocated) *outReallocated = reallocated;
    return true;
}

void ChunkRenderer::release(GpuMeshHandle& h) {
    if (h.vao != 0 || h.vbo != 0 || h.ebo != 0) releaseGpuMesh(h, ctx_.gl);
}

} // namespace camx::sim
