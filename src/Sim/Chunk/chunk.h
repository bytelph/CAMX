#pragma once

// Chunk 数据结构(技术方案 §10.2 / §11.2 / §13.1)。

#include "Sim/Chunk/chunk_coord.h"
#include "Sim/Common/sim_types.h"
#include "Sim/Render/gpu_mesh.h"

#include <cstdint>
#include <vector>

namespace camx::sim {

// Chunk 生命周期状态(§10.2)。
enum class ChunkState : std::uint8_t {
    Clean,          // uploadedVersion == requestedVersion,稳定显示
    Dirty,          // 需要重建
    Building,       // 后台正在重建
    ReadyToUpload,  // CPU 网格已发布,等待 GPU 上传
    Uploading,      // GPU 正在上传
    Failed          // 重建失败,保留旧 front,待重试
};

// 渲染顶点:位置 + 法线(§10.2)。
struct MeshVertex {
    float px = 0.0f, py = 0.0f, pz = 0.0f;
    float nx = 0.0f, ny = 0.0f, nz = 0.0f;
};

// Chunk 三角网格(§10.2)。
struct ChunkMesh {
    std::vector<MeshVertex> vertices;
    std::vector<std::uint32_t> indices;
    Aabb bounds;
    std::uint64_t sourceTriDexelVersion = 0; // 来源 Tri-Dexel 版本(§13.1)
    std::uint64_t meshVersion = 0;           // 本网格构建代数
    // 初始毛坯直显块(未切削区域的大面片，每块面 2 三角形)；与相邻重建密网格
    // 共享块边界时需要在毛坯块边中插入邻块顶点，避免 T 型接缝/锯齿/漏洞。
    bool stockTile = false;
    std::vector<SurfaceSource> sources;

    bool empty() const { return vertices.empty() || indices.empty(); }
};

// Chunk 状态与前后台双缓冲(§10.2 / §11.3)。
struct Chunk {
    ChunkCoord coord;
    Aabb localBounds;
    ChunkState state = ChunkState::Clean;
    ChunkMesh frontCpuMesh; // 当前稳定显示网格
    ChunkMesh backCpuMesh;  // 后台生成的新网格
    GpuMeshHandle frontGpuMesh;
    GpuMeshHandle backGpuMesh;
    std::uint64_t requestedVersion = 0; // 该 Chunk 需要的最新 Tri-Dexel 版本
    std::uint64_t uploadedVersion = 0;  // GPU 已上传版本(§13.1)
};

// 一次待重建任务。
struct ChunkRebuildRequest {
    ChunkCoord coord;
    std::uint64_t requestedVersion = 0;
};

// 发布结果(§15.2)。
enum class PublishResult : std::uint8_t {
    Accepted, // 校验通过,已交换 front/back
    Stale,    // 版本过期,丢弃并重排
    Failed    // 状态异常(如未处于 Building)
};

} // namespace camx::sim
