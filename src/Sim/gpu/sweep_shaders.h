#pragma once

// TriDexel GPU 路线 —— OpenGL 实例化渲染采样着色器(论文 4.2.1)。
// 本文件以 GLSL 源字符串内嵌(参考/作者来源),供 gpu/sweep_gpu.cpp 编译使用;
// 在无 GL 上下文的 headless 构建中不参与链接(见 src/Sim/CMakeLists.txt 的 CAMX_WITH_GL 门控)。
//
// 管线要点(式 4-3 / 4-5):
//   - SSBO ModelMatrixSet[InstanceID]:实例位移旋转变换矩阵集合;
//   - 顶点着色器:WorldVertex = ModelMatrixSet[InstanceID] * CutterVertex;
//   - 分量置换 uSwap 使采样轴对齐深度方向(Z);
//   - 屏幕空间变换 uScreenTransform(式 4-5)对齐 Dexel 网格中心;
//   - 深度测试取 min;取 max 时顶点末段 z 取反、片元再取反还原;
//   - 写入 GL_RG32F DepthTexture,回传 CPU。

namespace camx::sim::gpu {

// 顶点着色器(取最小深度 BottomDepth):采样轴对齐 +Z 后按常规深度测试(min)。
inline const char* kSweepVertexShaderMin = R"GLSL(
#version 430 core
layout(location = 0) in vec3 aCutterVertex;
layout(location = 1) in float aSegmentID;

layout(std430, binding = 0) readonly buffer ModelMatrixSet {
    mat4 matrices[];
};

uniform mat4 uScreenTransform;  // 式 4-5 世界 → NDC 仿射变换
uniform ivec3 uSwap;            // 采样轴分量置换(采样轴 → z)

flat out float vSegmentID;
out vec3 vWorldVertex;          // 置换后的世界坐标(vWorldVertex.z = 采样轴世界深度)

void main() {
    vSegmentID = aSegmentID;
    vec4 world = matrices[gl_InstanceID] * vec4(aCutterVertex, 1.0);   // 式 4-3
    vec3 sw = vec3(world[uSwap.x], world[uSwap.y], world[uSwap.z]);    // 采样轴对齐 z
    vWorldVertex = sw;
    gl_Position = uScreenTransform * vec4(sw, 1.0);                    // 式 4-5
}
)GLSL";

// 顶点着色器(取最大深度 TopDepth):z 取反后参与深度测试,片元再取反还原(图 4-6)。
inline const char* kSweepVertexShaderMax = R"GLSL(
#version 430 core
layout(location = 0) in vec3 aCutterVertex;
layout(location = 1) in float aSegmentID;

layout(std430, binding = 0) readonly buffer ModelMatrixSet {
    mat4 matrices[];
};

uniform mat4 uScreenTransform;
uniform ivec3 uSwap;

flat out float vSegmentID;
out vec3 vWorldVertex;          // 已取反的采样轴深度(片元再取反还原)

void main() {
    vSegmentID = aSegmentID;
    vec4 world = matrices[gl_InstanceID] * vec4(aCutterVertex, 1.0);
    vec3 sw = vec3(world[uSwap.x], world[uSwap.y], world[uSwap.z]);
    sw.z = -sw.z;                                                // 末段取反 → 最大深度通过深度测试
    vWorldVertex = sw;
    gl_Position = uScreenTransform * vec4(sw, 1.0);
}
)GLSL";

// 片元着色器:输出采样方向世界深度(写 GL_RG32F DepthTexture 的 R 通道)。
inline const char* kSweepFragmentShader = R"GLSL(
#version 430 core
flat in float vSegmentID;
in vec3 vWorldVertex;
out vec2 outDepth;

void main() {
    outDepth = vec2(vWorldVertex.z, 0.0);  // 采样轴世界深度;max 通路经顶点取反、此处即还原值
}
)GLSL";

} // namespace camx::sim::gpu
