#pragma once

// GPU Marching Cubes 后端(论文 §2.4.2 / §5,P4)—— host 端。
// 仅 Windows + MSVC:隐藏窗口 + WGL 无头上下文 + wglGetProcAddress 加载 GL 4.3 核心函数,
// 编译计算着色器(marching_cubes_shader.h),把一批规则 SDF 网格(八叉树叶子:Face 叶子 n=1
// 的 2×2×2 / Bricks 叶子 n=nBrick 的高模)展平后一次性批量提取等值面。
// 顶点不焊接(每三角形 3 新顶点),与 CPU marchingCubesAppend 语义一致;查找表经 SSBO 上传,
// 与 CPU 共用同一份 → 拓扑(三角面片数/连通)逐位一致,仅交点 float 插值有 ~1e-6 差异。
// 任何一步失败(无 GPU / 不支持 4.3 / 编译失败 / 读回不完整)→ available()==false 或
// extract()==false,调用方回退 CPU marchingCubesAppend(生产路径不变)。
// Qt-free / 无 OCCT;仅链接系统 OpenGL 1.1(opengl32)+ 窗口/设备上下文(user32/gdi32)。

#include "Sim/sim_types.h"

#include <cstdint>
#include <memory>
#include <vector>

namespace camx::sim::gpu {

// 每体素描述符(std430 与 GLSL McVoxelDesc 逐字段对齐,24 字节紧凑,无 padding)。
struct McVoxelDesc {
    int32_t sdfBase;   // 体素角点(0,0,0)在展平 SDF 缓冲的索引
    int32_t np;        // (n+1):每维网格点数(用于体素内 8 角点跨网格步长)
    float ox, oy, oz;  // 体素角点(0,0,0)世界坐标
    float cell;        // 体素边长
};

class McComputeBackend {
public:
    McComputeBackend();
    ~McComputeBackend();
    McComputeBackend(const McComputeBackend&) = delete;
    McComputeBackend& operator=(const McComputeBackend&) = delete;
    McComputeBackend(McComputeBackend&&) noexcept;
    McComputeBackend& operator=(McComputeBackend&&) noexcept;

    bool available() const;

    // 批量提取等值面:sdfFlat 为所有网格的展平 SDF(连续,float,供着色器交点插值);
    // sdfDbl 为同一布局的 double SDF(供 host 端分类 cubeIndex,与 CPU 增量重建同一精度);
    // descs 每体素一条;非焊接三角形追加到 out(顶点基准 = 进入时 out.vertices.size())。
    // 失败 / 不可用返回 false(out 不变);descs 为空时直接返回 true(out 不变,空网格)。
    bool extract(TriMesh& out, const std::vector<float>& sdfFlat,
                 const std::vector<double>& sdfDbl,
                 const std::vector<McVoxelDesc>& descs, double isoLevel = 0.0);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace camx::sim::gpu
