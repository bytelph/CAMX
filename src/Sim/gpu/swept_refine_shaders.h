#pragma once

// 八叉树布尔细化 GPU 路线 —— 计算着色器(论文 §4.3.2.1 式 4-26,P2)。
// 把 OctreeStock::refineSdf 的 O(cuts) 扫掠体全历史回放搬到 GPU:每个工作项对应一个
// 八叉树角顶点,从毛坯 SDF(CPU 双精度 initCorners 已算好,作为 float 传入)出发,回放
// 全部已上传扫掠体的密集 float 距离场,SDF = max(毛坯SDF, max_i(-SV_SDF_i)),并输出
// 最终改写该顶点的扫掠体索引 attr(论文 ID_Swept)。
//
// 与 CPU refineSdf 语义逐点一致:同一空间剪枝(轴对齐预剪枝免 sqrt)、同一 max 累积、
// 同一「角点恰对齐 VDB 节点」的事实——八叉树角顶点 stock.min + k*voxelSize 恰落在每个
// 扫掠体网格节点 nodeMin + (i,j,k)*voxelSize 上,故 GPU 用 round((p-nodeMin)*invVoxel)
// 取整数索引做**点采样**(texel 级、无三线性插值),与 CPU BoxSampler 在整数索引处的取值
// 一致。GPU 用 float,CPU 用 double,量值存在 ~1e-6 相对误差,不保证逐位一致(符号安全:
// 论文 8 探针 |sdf|>=1,float 舍入不会翻号)。
//
// 缓冲布局(std430):
//   binding 0  Points:  vec4[](每点 (x,y,z,毛坯SDF),4 float);
//   binding 1  CutMetas: CutMeta[](每条扫掠体的采样/剪枝元数据,64 byte);
//   binding 2  Dense:    float[](全部扫掠体密集距离场拼接,背景=wide);
//   binding 3  Results:  Result[](输出 (sdf, attr),8 byte)。
// 本文件仅内嵌 GLSL 源字符串,不参与无 GL 上下文的 headless 构建链接。

namespace camx::sim::gpu {

// 计算着色器:每线程一个角顶点,回放全部 cuts 求最终 SDF + 扫掠属性。
inline const char* kSweptRefineComputeShader = R"GLSL(
#version 430 core

layout(local_size_x = 256) in;

// 一条扫掠体的采样/剪枝元数据(与宿主 CutMetaGpu 布局逐位一致,64 byte)。
//   dimsOffset   = (nx, ny, nz, offset)        网格尺寸 + 在 Dense 缓冲中的起始下标(浮点数单位)
//   nodeMinInvVox= (nodeMin.x, nodeMin.y, nodeMin.z, invVoxel)  网格 (0,0,0) 节点世界坐标 + 1/体素
//   boundsMin/Max= 该扫掠体宽松 AABB(1-Lipschitz 空间剪枝界)
struct CutMeta {
    ivec4 dimsOffset;
    vec4 nodeMinInvVox;
    vec4 boundsMin;
    vec4 boundsMax;
};

struct Result {
    float sdf;
    float attr;   // attr 以 float 存储(小整数精确),宿主读回后 int32_t 截断还原
};

layout(std430, binding = 0) readonly buffer Points { vec4 points[]; };
layout(std430, binding = 1) readonly buffer CutMetas { CutMeta metas[]; };
layout(std430, binding = 2) readonly buffer Dense { float dense[]; };
layout(std430, binding = 3) writeonly buffer Results { Result results[]; };

uniform int uNumCuts;
uniform int uNumPoints;

void main() {
    uint gid = gl_GlobalInvocationID.x;
    if (gid >= uint(uNumPoints)) return;

    vec4 pt = points[gid];
    vec3 p = pt.xyz;
    float d = pt.w;        // 毛坯 SDF(CPU initCorners 双精度算好,内负外正)
    int attr = -1;

    // 空/表面外侧(d>=0):切削只减材料,max 不可能更负,直接返回(与 CPU 早退一致)。
    if (d < 0.0) {
        for (int c = 0; c < uNumCuts; ++c) {
            CutMeta m = metas[c];
            vec3 bmin = m.boundsMin.xyz;
            vec3 bmax = m.boundsMax.xyz;

            // 轴对齐预剪枝:任一轴间距 >= -d 即跳过(与 CPU 逐位同款,免 sqrt)。
            float dx = max(0.0, max(bmin.x - p.x, p.x - bmax.x));
            if (dx >= -d) continue;
            float dy = max(0.0, max(bmin.y - p.y, p.y - bmax.y));
            if (dy >= -d) continue;
            float dz = max(0.0, max(bmin.z - p.z, p.z - bmax.z));
            if (dz >= -d) continue;
            if (sqrt(dx * dx + dy * dy + dz * dz) >= -d) continue;

            // 角点恰对齐 VDB 节点:取整数索引做点采样(等价 CPU sv.bounds().contains + sampleSdf)。
            vec3 idxf = (p - m.nodeMinInvVox.xyz) * m.nodeMinInvVox.w;
            ivec3 idx = ivec3(round(idxf));
            ivec3 dims = m.dimsOffset.xyz;
            if (idx.x < 0 || idx.y < 0 || idx.z < 0 ||
                idx.x >= dims.x || idx.y >= dims.y || idx.z >= dims.z)
                continue;  // 网格(对齐 SVboundBox)之外 → 该段不切此处

            int di = m.dimsOffset.w + idx.x + idx.y * dims.x + idx.z * dims.x * dims.y;
            float sv = dense[di];
            float cut = -sv;
            if (cut > d) { d = cut; attr = c; }
        }
    }

    results[gid].sdf = d;
    results[gid].attr = float(attr);
}
)GLSL";

} // namespace camx::sim::gpu
