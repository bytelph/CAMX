#pragma once

// GPU 扫掠体建场 —— 计算着色器(论文 §4.3.1.2 图 4-28,P5)。
// 把 VdbSweptVolume::build 的逐体素 sweptToolSdf(粗扫描 + 黄金分割)搬到 GPU:每个工作项
// 对应一个体素中心(世界坐标点),独立求 SV_SDF = min_{t∈[0,1]} Tool_SDF(p, pose(t))。
// 与 CPU sweep.cpp 的 sweptToolSdf 语义一致:同一「粗扫描 nCoarse(8..32)+ 局部极小黄金分割
// (tol=1e-6)」、同一 LERP/SLERP 位姿插值、同一解析 toolSdf(母线距离 + 轮廓多边形内外判)。
// GPU 用 float、CPU 用 double,量值 ~1e-6 相对误差,不保证逐位一致(符号安全:窄带半宽 wide
// 远大于 float 舍入,|sdf|>=1 的体素不会翻号;接近表面 |sdf|<1e-6 的体素由窄带分类兜底)。
//
// 缓冲布局(std430):
//   binding 0  Points:  vec4[](每点 (x,y,z,0),4 float);
//   binding 1  Segs:    Seg[](回转母线各段,48 byte);
//   binding 2  Poly:    vec2[](闭合母线折线,用于内外判,8 byte/点);
//   binding 3  Results: float[](输出每点 SV_SDF)。
// 本文件仅内嵌 GLSL 源字符串,不参与无 GL 上下文的 headless 构建链接。

namespace camx::sim::gpu {

inline const char* kSweptBuildComputeShader = R"GLSL(
#version 430 core
layout(local_size_x = 256) in;

// 回转母线一段(与宿主 GpuToolSeg 逐位一致,3×vec4 = 48 byte)。
//   a = (p0r, p0z, type, ccw)   type:0=Line,1=Arc; ccw:0/1
//   b = (p1r, p1z, cr, cz)       圆心(Arc 用)
//   c = (radius, 0, 0, 0)
struct Seg {
    vec4 a;
    vec4 b;
    vec4 c;
};

layout(std430, binding = 0) readonly buffer Points { vec4 points[]; };
layout(std430, binding = 1) readonly buffer Segs   { Seg  segs[]; };
layout(std430, binding = 2) readonly buffer Poly   { vec2 poly[]; };
layout(std430, binding = 3) writeonly buffer Results { float sdf[]; };

uniform vec3 uFromPos;
uniform vec3 uFromDir;
uniform vec3 uToPos;
uniform vec3 uToDir;
uniform int  uNSeg;
uniform int  uNPoly;
uniform int  uNCoarse;
uniform int  uNumPoints;
uniform int  uSlerp;   // 0=LERP, 1=SLERP

const float PI = 3.14159265358979323846;
const float GOLDEN_PHI = 0.6180339887498949;   // (sqrt(5)-1)/2

float normAngle(float a) {
    float tpi = 2.0 * PI;
    a = mod(a, tpi);
    if (a < 0.0) a += tpi;
    return a;
}

vec3 slerpDir(vec3 a, vec3 b, float t) {
    a = normalize(a);
    b = normalize(b);
    float d = clamp(dot(a, b), -1.0, 1.0);
    float angle = acos(d);
    if (angle < 1e-12) return a;
    vec3 axis = cross(a, b);
    if (dot(axis, axis) < 1e-24) {
        // 反平行:任取与 a 正交的轴(取 a 最小分量轴叉乘,保证叉乘模长最大)。
        vec3 ax = (abs(a.x) <= abs(a.y) && abs(a.x) <= abs(a.z)) ? vec3(1.0, 0.0, 0.0)
                : (abs(a.y) <= abs(a.z) ? vec3(0.0, 1.0, 0.0) : vec3(0.0, 0.0, 1.0));
        axis = normalize(cross(a, ax));
    } else {
        axis = normalize(axis);
    }
    float theta = angle * t;
    return a * cos(theta) + cross(axis, a) * sin(theta);
}

void poseInterp(float t, out vec3 pos, out vec3 dir) {
    pos = mix(uFromPos, uToPos, t);
    if (uSlerp != 0) {
        dir = slerpDir(uFromDir, uToDir, t);
    } else {
        vec3 d = mix(uFromDir, uToDir, t);
        dir = (dot(d, d) > 1e-30) ? normalize(d) : uFromDir;
    }
}

float distSeg(vec2 q, vec2 a, vec2 b) {
    vec2 ab = b - a;
    vec2 aq = q - a;
    float lenSq = dot(ab, ab);
    if (lenSq < 1e-30) return length(aq);
    float t = clamp(dot(ab, aq) / lenSq, 0.0, 1.0);
    return length(q - (a + ab * t));
}

float distArc(vec2 q, vec2 c, float radius, vec2 p0, vec2 p1, float ccw) {
    vec2 d = q - c;
    float dist = length(d);
    if (dist < 1e-12) return radius;
    float aq = atan(d.y, d.x);
    float a0 = atan(p0.y - c.y, p0.x - c.x);
    float a1 = atan(p1.y - c.y, p1.x - c.x);
    float sweep = ccw > 0.5 ? normAngle(a1 - a0) : normAngle(a0 - a1);
    float rel   = ccw > 0.5 ? normAngle(aq - a0) : normAngle(a0 - aq);
    if (rel <= sweep) return abs(dist - radius);
    return min(length(q - p0), length(q - p1));
}

bool pointInside(vec2 q) {
    for (int i = 0; i < uNPoly; ++i) {
        vec2 a = poly[i];
        vec2 b = poly[(i + 1) % uNPoly];
        vec2 e = b - a;
        vec2 qv = q - a;
        float cr = e.x * qv.y - e.y * qv.x;
        if (cr < 0.0) return false;
    }
    return true;
}

float toolSdfLocal(float rho, float z) {
    float dmin = 1e30;
    for (int i = 0; i < uNSeg; ++i) {
        Seg s = segs[i];
        vec2 p0 = s.a.xy;
        vec2 p1 = s.b.xy;
        vec2 c  = s.b.zw;
        float radius = s.c.x;
        float d = (s.a.z < 0.5) ? distSeg(vec2(rho, z), p0, p1)
                                : distArc(vec2(rho, z), c, radius, p0, p1, s.a.w);
        dmin = min(dmin, d);
    }
    return pointInside(vec2(rho, z)) ? -dmin : dmin;
}

float toolSdfAtPose(float t, vec3 p) {
    vec3 pos, dir;
    poseInterp(t, pos, dir);
    vec3 d = p - pos;
    float zLocal = dot(d, dir);
    vec3 radial = d - dir * zLocal;
    float rho = length(radial);
    return toolSdfLocal(rho, zLocal);
}

// 黄金分割求 f 在 [a,b] 上的最小点 t*(与 CPU goldenSectionMin 同语义)。
float goldenMinT(float a, float b, float tol, vec3 p) {
    float x1 = b - GOLDEN_PHI * (b - a);
    float x2 = a + GOLDEN_PHI * (b - a);
    float f1 = toolSdfAtPose(x1, p);
    float f2 = toolSdfAtPose(x2, p);
    for (int it = 0; it < 64; ++it) {
        if (b - a <= tol) break;
        if (f1 < f2) {
            b = x2; x2 = x1; f2 = f1;
            x1 = b - GOLDEN_PHI * (b - a);
            f1 = toolSdfAtPose(x1, p);
        } else {
            a = x1; x1 = x2; f1 = f2;
            x2 = a + GOLDEN_PHI * (b - a);
            f2 = toolSdfAtPose(x2, p);
        }
    }
    return 0.5 * (a + b);
}

void main() {
    uint gid = gl_GlobalInvocationID.x;
    if (gid >= uint(uNumPoints)) return;
    vec3 p = points[gid].xyz;

    // 粗扫描:定位 Tool_SDF(t) 各局部极小(与 CPU 同款 nCoarse 采样密度)。
    float fv[33];
    int n = uNCoarse;
    for (int i = 0; i <= n; ++i)
        fv[i] = toolSdfAtPose(float(i) / float(n), p);

    float dmin = 1e30;
    int prevMin = -2;
    for (int i = 0; i <= n; ++i) {
        float fl = (i > 0) ? fv[i - 1] : 1e30;
        float fr = (i < n) ? fv[i + 1] : 1e30;
        if (fv[i] > fl || fv[i] > fr) continue;   // 非局部极小
        if (i == prevMin + 1) continue;           // 平坦谷相邻重复极小
        prevMin = i;
        float a = (i > 0) ? float(i - 1) / float(n) : 0.0;
        float b = (i < n) ? float(i + 1) / float(n) : 1.0;
        float tmin = goldenMinT(a, b, 1e-6, p);
        dmin = min(dmin, toolSdfAtPose(tmin, p));
    }
    dmin = min(dmin, min(toolSdfAtPose(0.0, p), toolSdfAtPose(1.0, p)));

    sdf[gid] = dmin;
}
)GLSL";

} // namespace camx::sim::gpu
