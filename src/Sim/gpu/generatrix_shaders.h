#pragma once

// TriDexel GPU 路线 —— 回转母线参数解析矫正的计算着色器(论文 4.2.2,M5.2)。
// 把 generatrix_correct.cpp 的 CPU 串行算法并行化到 GPU:每个工作项对应一条 Dexel
// 采样射线,把射线逆变换到各姿态刀具局部系(式 4-6/4-7),再对回转母线(直线/圆弧)
// 的回转体做解析求交(直线段→一元二次 式 4-8~4-11;圆弧段→球面二次 / 圆环黄金分割
// 采样+二分 式 4-13~4-16),取所有姿态的最近/最远深度,得到理想深度(克服面片采样
// 的离散精度损失)。
//
// 与 CPU 参考 sampleSweptDepthAnalytic 语义逐点一致(同一 prepareSweepSample 位姿集 +
// 同一 intersectLineRevolute/intersectArcRevolute 解析式);GPU 用 float,CPU 用 double,
// 故结果在 float 容差内一致(测试以 CPU 解析为基准,容差见 test_generatrix_gpu.cpp)。
//
// 缓冲布局(std430):
//   binding 0  InvMatrices:mat4[](世界→刀具局部逆矩阵,列主序,与 Mat4 内存布局一致);
//   binding 1  Segments:   Segment[](回转母线线段,12 float/段);
//   binding 2  Depths:     vec2[](输出 (hbot, htop);(1e30,-1e30) 表示该射线无覆盖)。
// 本文件仅内嵌 GLSL 源字符串,不参与无 GL 上下文的 headless 构建链接。

namespace camx::sim::gpu {

// 计算着色器:每线程一条 Dexel 射线,解析求交 + 全姿态最近/最远深度。
inline const char* kGeneratrixComputeShader = R"GLSL(
#version 430 core

layout(local_size_x = 8, local_size_y = 8, local_size_z = 1) in;

const float PI = 3.141592653589793;

// 回转母线一段(直线 Line / 圆弧 Arc)。
//   p     = (r0, z0, r1, z1)         起点/终点 (r,z)
//   a     = (cr, ch, ar, ccw)        圆弧圆心 (r,z)/圆弧半径/扫掠方向(1.0=逆时针)
//   flags = (type, 0, 0, 0)          type:0=直线,1=圆弧
struct Segment {
    vec4 p;
    vec4 a;
    vec4 flags;
};

layout(std430, binding = 0) readonly buffer InvMatrices { mat4 m[]; };
layout(std430, binding = 1) readonly buffer Segments { Segment segs[]; };
layout(std430, binding = 2) writeonly buffer Depths { vec2 depths[]; };

uniform int uNumPostures;
uniform int uNumSegments;
uniform int uW;
uniform int uH;
uniform int uMinA;
uniform int uMinB;
uniform int uDepthAxis;
uniform int uAxisA;
uniform int uAxisB;
uniform vec3 uOrigin;      // 模型 AABB 最小角(rayOrigin 基准)
uniform float uUnitLength;

// 一元二次求根(稳定形式),返回是否有实根,x0 <= x1。
bool solveQuadratic(float a, float b, float c, inout float x0, inout float x1) {
    if (abs(a) <= 1e-30) {
        if (abs(b) <= 1e-30) return false;
        x0 = -c / b;
        x1 = x0;
        return true;
    }
    float disc = b * b - 4.0 * a * c;
    if (disc < -1e-12) return false;
    if (disc < 0.0) disc = 0.0;
    float sq = sqrt(disc);
    float q = -0.5 * (b + (b >= 0.0 ? sq : -sq));
    x0 = q / a;
    x1 = (abs(q) > 1e-30) ? c / q : x0;
    if (x0 > x1) { float tmp = x0; x0 = x1; x1 = tmp; }
    return true;
}

// 命中累加:记录该射线与回转体的最近/最远 t。
void addHit(float t, inout float tNear, inout float tFar, inout bool hit) {
    hit = true;
    tNear = min(tNear, t);
    tFar = max(tFar, t);
}

// 直线线段回转体(圆盘/圆环、圆柱、圆台/圆锥)与射线求交(式 4-8~4-11)。
void intersectLine(Segment seg, vec3 o, vec3 d,
                   inout float tNear, inout float tFar, inout bool hit) {
    float r0 = seg.p.x, z0 = seg.p.y, r1 = seg.p.z, z1 = seg.p.w;
    float rmin = min(r0, r1), rmax = max(r0, r1);
    float zmin = min(z0, z1), zmax = max(z0, z1);
    float dz = z1 - z0;
    float dr = r1 - r0;
    float eps = 1e-12;

    if (abs(dz) <= eps) {
        // 水平线段 → 圆盘/圆环平面(z = z0),单交点。
        if (abs(d.z) <= 1e-15) return;
        float t = (z0 - o.z) / d.z;
        if (t < 0.0) return;
        float x = o.x + d.x * t;
        float y = o.y + d.y * t;
        float R = sqrt(x * x + y * y);
        if (R >= rmin - eps && R <= rmax + eps) addHit(t, tNear, tFar, hit);
        return;
    }

    if (abs(dr) <= eps) {
        // 竖直线段 → 圆柱侧面(r = r0)。
        float A = d.x * d.x + d.y * d.y;
        if (A <= 1e-30) return;   // 平行于圆柱轴
        float B = 2.0 * (o.x * d.x + o.y * d.y);
        float C = o.x * o.x + o.y * o.y - r0 * r0;
        float t0, t1;
        if (!solveQuadratic(A, B, C, t0, t1)) return;
        for (int i = 0; i < 2; i++) {
            float t = (i == 0) ? t0 : t1;
            if (t < 0.0) continue;
            float z = o.z + d.z * t;
            if (z >= zmin - eps && z <= zmax + eps) addHit(t, tNear, tFar, hit);
        }
        return;
    }

    // 斜线段 → 圆台/圆锥侧面(式 4-8~4-11)。
    float slope = dr / dz;
    float k = slope * d.z;                     // 式 4-11 上半
    float mm = slope * (o.z - z0) + r0;        // 式 4-11 下半
    float A = d.x * d.x + d.y * d.y - k * k;   // 式 4-10 a
    float B = 2.0 * (o.x * d.x + o.y * d.y - k * mm);  // 式 4-10 b
    float C = o.x * o.x + o.y * o.y - mm * mm;         // 式 4-10 c
    float t0, t1;
    if (!solveQuadratic(A, B, C, t0, t1)) return;
    for (int i = 0; i < 2; i++) {
        float t = (i == 0) ? t0 : t1;
        if (t < 0.0) continue;
        float z = o.z + d.z * t;
        if (z < zmin - eps || z > zmax + eps) continue;
        float Rlin = k * t + mm;   // 相似三角形给出的 R(须非负,因平方去掉了符号)
        if (Rlin < -eps) continue;
        if (Rlin < rmin - eps || Rlin > rmax + eps) continue;
        addHit(t, tNear, tFar, hit);
    }
}

// 圆环隐式 g(t) = (z-ch)^2 + (R-cr)^2 - ar^2(式 4-13)。
float gval(float t, vec3 o, vec3 d, float cr, float ch, float ar) {
    float x = o.x + d.x * t;
    float y = o.y + d.y * t;
    float z = o.z + d.z * t;
    float R = sqrt(x * x + y * y);
    float dzc = z - ch;
    float drc = R - cr;
    return dzc * dzc + drc * drc - ar * ar;
}

// 圆弧母线段的扫掠角是否包含角 phi(与 generateToolSurfaceMesh 同一约定)。
bool arcAngleContains(Segment seg, float phi) {
    float a0 = atan(seg.p.y - seg.a.y, seg.p.x - seg.a.x);
    float a1 = atan(seg.p.w - seg.a.y, seg.p.z - seg.a.x);
    float sweep = a1 - a0;
    bool ccw = seg.a.w > 0.5;
    if (ccw) { if (sweep < 0.0) sweep += 2.0 * PI; }
    else { if (sweep > 0.0) sweep -= 2.0 * PI; }
    float rel = phi - a0;
    if (sweep >= 0.0) {
        while (rel < 0.0) rel += 2.0 * PI;
        while (rel >= 2.0 * PI) rel -= 2.0 * PI;
        return rel <= sweep + 1e-12;
    } else {
        while (rel > 0.0) rel -= 2.0 * PI;
        while (rel <= -2.0 * PI) rel += 2.0 * PI;
        return rel >= sweep - 1e-12;
    }
}

// 交点 t 处是否落在圆弧扫掠角内(isSphere:球面特例用 atan2(z-ch,R);圆环用 atan2(z-ch,R-cr))。
bool rootInArc(Segment seg, vec3 o, vec3 d, float t, bool isSphere) {
    float x = o.x + d.x * t;
    float y = o.y + d.y * t;
    float z = o.z + d.z * t;
    float R = sqrt(x * x + y * y);
    float phi = isSphere ? atan(z - seg.a.y, R) : atan(z - seg.a.y, R - seg.a.x);
    return arcAngleContains(seg, phi);
}

// 圆弧线段回转体(球/圆环)与射线求交(式 4-13~4-16;圆环用采样 + 二分逼近,图 4-17)。
void intersectArc(Segment seg, vec3 o, vec3 d,
                  inout float tNear, inout float tFar, inout bool hit) {
    float cr = seg.a.x, ch = seg.a.y, ar = seg.a.z;
    float eps = 1e-12;

    // 球面特例(圆心在旋转轴上,cr = 0)。
    if (cr <= eps) {
        vec3 oc = vec3(o.x, o.y, o.z - ch);   // 球心 (0,0,ch)
        float A = dot(d, d);
        float B = 2.0 * dot(oc, d);
        float C = dot(oc, oc) - ar * ar;
        float t0, t1;
        if (!solveQuadratic(A, B, C, t0, t1)) return;
        for (int i = 0; i < 2; i++) {
            float t = (i == 0) ? t0 : t1;
            if (t < 0.0) continue;
            if (rootInArc(seg, o, d, t, true)) addHit(t, tNear, tFar, hit);
        }
        return;
    }

    // 一般圆环:g(t)=0 采样 + 二分求根(一元四次数值不稳定,论文结论,见图 4-17)。
    float maxR = cr + ar;
    vec3 center = vec3(0.0, 0.0, ch);
    float distOC = length(o - center);
    float Tmax = maxR + distOC + 1e-6;   // 射线穿过圆环包围球的最远距离
    int M = 512;
    float dt = Tmax / float(M);
    float tPrev = 0.0;
    float gPrev = gval(0.0, o, d, cr, ch, ar);

    float roots[8];   // 一元四次至多 4 个实根,留裕量
    int nRoots = 0;

    for (int i = 1; i <= M; i++) {
        float t = float(i) * dt;
        float gt = gval(t, o, d, cr, ch, ar);
        if (abs(gt) < 1e-9) {
            if (nRoots < 8) { roots[nRoots] = t; nRoots++; }   // 切触点直接记根
        } else if (gPrev * gt < 0.0) {
            float lo = tPrev, hi = t;
            float glo = gPrev, ghi = gt;
            if (glo * ghi < 0.0) {
                for (int it = 0; it < 80; it++) {              // 二分精化
                    float mid = 0.5 * (lo + hi);
                    float gm = gval(mid, o, d, cr, ch, ar);
                    if (glo * gm <= 0.0) { hi = mid; ghi = gm; }
                    else { lo = mid; glo = gm; }
                }
                if (nRoots < 8) { roots[nRoots] = 0.5 * (lo + hi); nRoots++; }
            }
        }
        tPrev = t;
        gPrev = gt;
    }

    for (int k = 0; k < nRoots; k++) {
        float t = roots[k];
        if (t < 0.0) continue;
        if (rootInArc(seg, o, d, t, false)) addHit(t, tNear, tFar, hit);
    }
}

// 分量访问:按 uniform 轴号取 vec3 分量(动态索引需展开为分支)。
float comp3(vec3 v, int i) {
    if (i == 0) return v.x;
    if (i == 1) return v.y;
    return v.z;
}

void main() {
    ivec2 cell = ivec2(gl_GlobalInvocationID.xy);
    if (cell.x >= uW || cell.y >= uH) return;

    int gi = uMinA + cell.x;
    int gj = uMinB + cell.y;

    // 世界系射线起点(与 DexelArray::rayOrigin 一致:晶格角点)。
    vec3 worldO = uOrigin;
    if (uAxisA == 0) worldO.x += float(gi) * uUnitLength;
    else if (uAxisA == 1) worldO.y += float(gi) * uUnitLength;
    else worldO.z += float(gi) * uUnitLength;
    if (uAxisB == 0) worldO.x += float(gj) * uUnitLength;
    else if (uAxisB == 1) worldO.y += float(gj) * uUnitLength;
    else worldO.z += float(gj) * uUnitLength;

    // 世界系射线方向(沿深度轴正方向)。
    vec3 worldD = vec3(0.0);
    if (uDepthAxis == 0) worldD.x = 1.0;
    else if (uDepthAxis == 1) worldD.y = 1.0;
    else worldD.z = 1.0;

    float worldO_depth = comp3(worldO, uDepthAxis);   // = uOrigin[depthAxis](深度轴非网格轴)

    float tMin = 1e30;
    float tMax = -1e30;

    for (int p = 0; p < uNumPostures; p++) {
        mat4 inv = m[p];
        vec3 localO = (inv * vec4(worldO, 1.0)).xyz;           // 式 4-6
        vec3 localD = normalize((inv * vec4(worldD, 0.0)).xyz); // 式 4-7

        float pNear = 1e30, pFar = -1e30;
        bool pHit = false;
        for (int s = 0; s < uNumSegments; s++) {
            Segment seg = segs[s];
            if (seg.flags.x < 0.5) intersectLine(seg, localO, localD, pNear, pFar, pHit);
            else intersectArc(seg, localO, localD, pNear, pFar, pHit);
        }
        // 仅当存在真正的进入/离开区间(而非单点切触)时贡献深度(同 CPU tFar > tNear)。
        if (pHit && pFar > pNear) {
            tMin = min(tMin, pNear);
            tMax = max(tMax, pFar);
        }
    }

    int idx = cell.y * uW + cell.x;
    if (tMax >= tMin) {
        depths[idx] = vec2(worldO_depth + tMin, worldO_depth + tMax);
    } else {
        depths[idx] = vec2(1e30, -1e30);
    }
}
)GLSL";

} // namespace camx::sim::gpu
