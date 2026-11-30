#pragma once

// GPU Marching Cubes 计算着色器(论文 §2.4.2 / §5,P4)—— host 端见 gpu/mc_compute.cpp。
// 每个工作项处理一个体素:
//   1) 读 host 以 double 分类好的 cubeIndex(CubeBuf)—— 不在着色器内按 float sign 重算,
//      因为 float 会把钻墙/毛坯边界附近 -0/±ε 的 double 归零,导致 sign 翻转;
//   2) 查 edgeTable(cubeIndex) 得被切边掩码,查 triTable 得三角形(边索引)连通表;
//   3) 沿被切边线性插值交点(iso=0 时 t=|v0|/(|v0|+|v1|),与 CPU interpolate 一致;
//      交点用 float SDF 插值,位置有 ~1e-6 差异,在测试容差 1e-4 内);
//   4) 按 host 端预计算的前缀和偏移(vbase[])在输出 SSBO 紧凑写回(顶点不焊接,每三角形
//      3 个新顶点,索引连续;偏移由 CPU 用同一份查找表算得,与着色器逐位一致)。
// kEdgeTable / kTriTable 由 CPU 经 SSBO 上传(与 marching_cubes.cpp 共用同一份表,拓扑逐位一致);
// kVertDx/Dy/Dz 与 kEdgeVertices 内嵌(量小且不随上传);每体素的写回偏移(vbase[])与分类
// (cubeIndex[])均由 CPU 算好上传(替代 GPU 原子计数器 + float sign 分类)。
//
// 注意:triTable 的 -1 哨兵在 GLSL 里为 -1(有符号 int)。

namespace camx::sim::gpu {

inline const char* kMcComputeShader = R"GLSL(
#version 430 core
layout(local_size_x = 256) in;

// 每体素描述符(与 C++ McVoxelDesc 逐字段对齐,std430 紧凑 24 字节):
//   sdfBase:该体素角点(0,0,0)在 SdfBuf 的起始索引;np:(n+1) 每维网格点数(步长);
//   ox,oy,oz:该体素角点(0,0,0)世界坐标;cell:体素边长。
struct McVoxelDesc {
    int sdfBase;
    int np;
    float ox, oy, oz, cell;
};

layout(std430, binding = 0) readonly buffer DescBuf { McVoxelDesc descs[]; };
layout(std430, binding = 1) readonly buffer SdfBuf  { float sdf[]; };
layout(std430, binding = 2) readonly buffer EdgeBuf { int edgeTable[]; };  // 256 项
layout(std430, binding = 3) readonly buffer TriBuf  { int triTable[]; };  // 256*16 行主序
layout(std430, binding = 4) buffer        OutBuf   { float verts[]; };    // 每顶点 3 float
layout(std430, binding = 5) readonly buffer BaseBuf { uint vbase[]; };    // 每体素顶点写回偏移(前缀和)
layout(std430, binding = 6) readonly buffer CubeBuf { int cubeIdx[]; };   // 每体素 cubeIndex(host 以 double 分类)

uniform float uIsoLevel;

// Bourke 顶点序 → 体素角点偏移(与 marching_cubes.cpp 的 kVertDx/Dy/Dz 逐位一致)。
const int kVdx[8] = int[8](0, 1, 1, 0, 0, 1, 1, 0);
const int kVdy[8] = int[8](0, 0, 1, 1, 0, 0, 1, 1);
const int kVdz[8] = int[8](0, 0, 0, 0, 1, 1, 1, 1);
// 边 → 顶点对(12 条边,展平;kEdgeVertices)。
const int kEdgeV[24] = int[24](0,1, 1,2, 2,3, 3,0, 4,5, 5,6, 6,7, 7,4, 0,4, 1,5, 2,6, 3,7);

vec3 corner(McVoxelDesc d, int c) {
    return vec3(d.ox + float(kVdx[c]) * d.cell,
                d.oy + float(kVdy[c]) * d.cell,
                d.oz + float(kVdz[c]) * d.cell);
}

vec3 interpolate(vec3 p0, vec3 p1, float v0, float v1) {
    float d = v1 - v0;
    if (abs(d) < 1e-6) return p0;
    float t = (uIsoLevel - v0) / d;
    return p0 + (p1 - p0) * t;
}

void main() {
    uint v = gl_GlobalInvocationID.x;
    if (v >= uint(descs.length())) return;
    McVoxelDesc d = descs[v];

    // cubeIndex 由 host 以 double SDF 分类(与 CPU 增量重建逐位一致),经 CubeBuf 传入。
    // 着色器不再按 float sign 重算 —— float 会把钻墙附近 -0/±ε 的 double 归零导致 sign 翻转。
    int cubeIndex = cubeIdx[v];

    int edges = edgeTable[cubeIndex];
    if (edges == 0) return;

    int tbase = cubeIndex * 16;
    int triCount = 0;
    for (int i = tbase; i < tbase + 16 && triTable[i] != -1; i += 3)
        ++triCount;
    if (triCount == 0) return;

    uint slot = vbase[gl_GlobalInvocationID.x];

    float s[8];
    for (int c = 0; c < 8; ++c) {
        int idx = d.sdfBase + kVdx[c] * d.np * d.np + kVdy[c] * d.np + kVdz[c];
        s[c] = sdf[idx];
    }

    vec3 vert[12];
    for (int e = 0; e < 12; ++e) {
        if ((edges & (1 << e)) != 0) {
            int a = kEdgeV[e * 2];
            int b = kEdgeV[e * 2 + 1];
            vert[e] = interpolate(corner(d, a), corner(d, b), s[a], s[b]);
        }
    }

    int t = tbase;
    while (triTable[t] != -1) {
        vec3 va = vert[triTable[t]];
        vec3 vb = vert[triTable[t + 1]];
        vec3 vc = vert[triTable[t + 2]];
        verts[slot * 3 + 0] = va.x; verts[slot * 3 + 1] = va.y; verts[slot * 3 + 2] = va.z;
        verts[slot * 3 + 3] = vb.x; verts[slot * 3 + 4] = vb.y; verts[slot * 3 + 5] = vb.z;
        verts[slot * 3 + 6] = vc.x; verts[slot * 3 + 7] = vc.y; verts[slot * 3 + 8] = vc.z;
        slot += 3;
        t += 3;
    }
}
)GLSL";

} // namespace camx::sim::gpu
