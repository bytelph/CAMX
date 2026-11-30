#pragma once

// GPU 精确距离场初始化 —— OpenGL 计算着色器(论文 §3.3.2.1 步骤 3/4)。
// 论文 5.1 用计算着色器并行求「点到 STL 所有三角面片的最短无向距离」(式 3-9~3-13),
// 得到 23:1 加速;本文件内嵌等价 GLSL 核,供 gpu/sdf_compute.cpp 编译执行。
//
// 管线要点(论文 §3.3.2.1):
//   - SSBO:OctreePoints(points) / TriangleVertex+TriangleIndex(triVerts) / PointDistances(distances);
//   - 每个工作单元(线程)按 gl_GlobalInvocationID 取一个待计算顶点 LeafPoint;
//   - 在该工作单元遍历 STL 每个面片,求点到面片最短距离(内 → 式 3-12 面距离;外 → 式 3-13 边距离);
//   - 取全局最短无向距离写入 PointDistances,经 glMemoryBarrier 同步后回传 CPU;
//   - 内外符号由 Dexel 判定(式 3-7/3-8),最终 SDF = sign * distance(式 3-14)——符号在 CPU 侧叠加。

namespace camx::sim::gpu {

// 计算着色器:每线程算一个点到全部三角面片的最短距离平方,开方写回(SSBO 布局见 sdf_compute.cpp)。
inline const char* kSdfComputeShader = R"GLSL(
#version 430 core
layout(local_size_x = 256) in;

layout(std430, binding = 0) readonly buffer PointsBuf { vec4 points[]; };   // xyz + w(0)
layout(std430, binding = 1) buffer DistBuf        { float distances[]; };
layout(std430, binding = 2) readonly buffer TriBuf { vec4 triVerts[]; };   // 每三角形 3 个 vec4

// 点到三角面片最短距离平方(式 3-9~3-13):Ericson 点-三角形距离,顶点区/边区/面区三判。
float pointTriDistSq(vec3 p, vec3 a, vec3 b, vec3 c) {
    vec3 ab = b - a;
    vec3 ac = c - a;
    vec3 ap = p - a;
    float d1 = dot(ab, ap);
    float d2 = dot(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) return dot(ap, ap);            // 最近点在顶点 a

    vec3 bp = p - b;
    float d3 = dot(ab, bp);
    float d4 = dot(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) return dot(bp, bp);             // 顶点 b

    float vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {                 // 边 ab
        float v = d1 / (d1 - d3);
        vec3 q = ap - ab * v;
        return dot(q, q);
    }

    vec3 cp = p - c;
    float d5 = dot(ab, cp);
    float d6 = dot(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) return dot(cp, cp);             // 顶点 c

    float vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {                 // 边 ac
        float w = d2 / (d2 - d6);
        vec3 q = ap - ac * w;
        return dot(q, q);
    }

    float va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {   // 边 bc
        float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        vec3 q = bp - (c - b) * w;
        return dot(q, q);
    }

    // 垂点在面片内部:点到平面距离(式 3-12)平方
    vec3 n = cross(ab, ac);
    float d = dot(n, ap);
    return d * d / dot(n, n);
}

void main() {
    uint i = gl_GlobalInvocationID.x;
    if (i >= uint(points.length())) return;
    vec3 p = points[i].xyz;
    float bestSq = 1e30;
    uint nt = uint(triVerts.length()) / 3u;
    for (uint t = 0u; t < nt; ++t) {
        vec3 a = triVerts[3u * t + 0u].xyz;
        vec3 b = triVerts[3u * t + 1u].xyz;
        vec3 c = triVerts[3u * t + 2u].xyz;
        float d = pointTriDistSq(p, a, b, c);
        if (d < bestSq) bestSq = d;
    }
    distances[i] = sqrt(bestSq);
}
)GLSL";

} // namespace camx::sim::gpu
