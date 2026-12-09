#pragma once

// Phase 3 回转母线解析修正 GLSL(技术方案 §7.3 / 论文 §4.2.1 的轮廓修正)。
//
// 与 Phase 2 的区别:顶点额外携带 segmentId / instanceId(flat 插值);片元着色器把
// 世界射线变换回刀具局部后,对**回转母线段**做解析求交(直线→圆柱/圆锥/圆盘闭式,
// 圆弧→球面闭式 / 环面 Newton 迭代),把离散网格深度修正到解析表面。t 沿单位方向
// 的距离即世界深度(与 CPU 参考 AnalyticSweepDepthSampler 约定一致)。

namespace camx::sim {

inline constexpr const char* kSweepCorrectedVertexShader = R"GLSL(
#version 330 core
layout(location = 0) in vec3 aPos;     // 世界空间顶点(CPU 预变换)
layout(location = 1) in int aSegId;    // 母线段 id(整值,同一三角形三角点相同)
layout(location = 2) in int aInstId;   // 位姿 id
uniform int uPermU;
uniform int uPermV;
uniform int uDepthAxis;
uniform float uUmin, uVmin, uDu, uDv;
uniform int uU0, uV0;
uniform float uWidth, uHeight;
uniform float uDepthMin, uDepthMax;
uniform float uZSign;
out vec3 vWorld;
flat out int vSegId;
flat out int vInstId;

float sw(int c, vec3 v) {
    if (c == 0) return v.x;
    if (c == 1) return v.y;
    return v.z;
}

void main() {
    vWorld = aPos;
    vSegId = aSegId;
    vInstId = aInstId;
    float su = sw(uPermU, aPos);
    float sv = sw(uPermV, aPos);
    float sd = sw(uDepthAxis, aPos);
    vec3 ndc;
    ndc.x = 2.0 * ((su - uUmin) / uDu - float(uU0) + 0.5) / uWidth - 1.0;
    ndc.y = 2.0 * ((sv - uVmin) / uDv - float(uV0) + 0.5) / uHeight - 1.0;
    ndc.z = uZSign * (2.0 * (sd - uDepthMin) / (uDepthMax - uDepthMin) - 1.0);
    gl_Position = vec4(ndc, 1.0);
}
)GLSL";

inline constexpr const char* kSweepCorrectedFragmentShader = R"GLSL(
#version 330 core
in vec3 vWorld;
flat in int vSegId;
flat in int vInstId;
uniform int uPermU, uPermV, uDepthAxis;
uniform float uUmin, uVmin, uDu, uDv;
uniform int uU0, uV0;
uniform int uNumSegments;
out vec2 outDepth;

struct Segment {
    vec4 meta;   // x = type(0 直线 / 1 圆弧)
    vec4 line;   // r0, z0, r1, z1
    vec4 arc0;   // centerR, centerZ, radius, pad
    vec4 arc1;   // startAngle, endAngle, pad, pad
};
layout(std140) uniform SegmentBlock { Segment segs[8]; };
layout(std140) uniform PoseBlock { mat4 invPose[64]; };

float sw(int c, vec3 v) {
    if (c == 0) return v.x;
    if (c == 1) return v.y;
    return v.z;
}

vec3 setComp(vec3 v, int c, float x) {
    if (c == 0) v.x = x;
    else if (c == 1) v.y = x;
    else v.z = x;
    return v;
}

int solveQuadratic(float a, float b, float c, out float r0, out float r1) {
    if (abs(a) < 1e-12) {
        if (abs(b) < 1e-12) return 0;
        r0 = -c / b;
        return 1;
    }
    float disc = b * b - 4.0 * a * c;
    if (disc < 0.0) return 0;
    float sq = sqrt(disc);
    float q = -0.5 * (b + (b >= 0.0 ? sq : -sq));
    float x0 = q / a;
    float x1;
    if (abs(q) > 1e-30) {
        x1 = c / q;
    } else {
        float t = sqrt(max(0.0, -c / a));
        x0 = -t;
        x1 = t;
    }
    if (x0 > x1) { float tmp = x0; x0 = x1; x1 = tmp; }
    r0 = x0;
    r1 = x1;
    return 2;
}

bool nearestRoot(float roots[2], int cnt, float tGuess, out float t) {
    bool any = false;
    float best = 0.0;
    float bestD = 0.0;
    for (int i = 0; i < cnt; ++i) {
        if (roots[i] < -1e-6) continue;
        float d = abs(roots[i] - tGuess);
        if (!any || d < bestD) { any = true; best = roots[i]; bestD = d; }
    }
    if (any) t = best;
    return any;
}

bool intersectLine(Segment s, vec3 O, vec3 D, float tGuess, out float t) {
    float zLo = min(s.line.y, s.line.w);
    float zHi = max(s.line.y, s.line.w);
    float rLo = min(s.line.x, s.line.z);
    float rHi = max(s.line.x, s.line.z);
    float roots[2];
    int cnt = 0;
    if (abs(s.line.w - s.line.y) < 1e-9) {
        // 水平母线 → 圆盘平面 z = z0
        if (abs(D.z) < 1e-12) return false;
        float tt = (s.line.y - O.z) / D.z;
        float x = O.x + tt * D.x;
        float y = O.y + tt * D.y;
        float r2 = x * x + y * y;
        if (r2 >= rLo * rLo - 1e-9 && r2 <= rHi * rHi + 1e-9) roots[cnt++] = tt;
    } else {
        // 斜/竖直母线 → 圆锥台(竖直 m=0 退化圆柱)
        float m = (s.line.z - s.line.x) / (s.line.w - s.line.y);
        float cc = s.line.x - m * s.line.y;
        float A = D.x * D.x + D.y * D.y - m * m * D.z * D.z;
        float B = 2.0 * (O.x * D.x + O.y * D.y) - 2.0 * m * D.z * (m * O.z + cc);
        float C = O.x * O.x + O.y * O.y - (m * O.z + cc) * (m * O.z + cc);
        float r0, r1;
        int n = solveQuadratic(A, B, C, r0, r1);
        for (int i = 0; i < n; ++i) {
            float tt = (i == 0) ? r0 : r1;
            float z = O.z + tt * D.z;
            if (z >= zLo - 1e-9 && z <= zHi + 1e-9) roots[cnt++] = tt;
        }
    }
    return nearestRoot(roots, cnt, tGuess, t);
}

bool intersectArc(Segment s, vec3 O, vec3 D, float tGuess, out float t) {
    float R = s.arc0.x;
    float zc = s.arc0.y;
    float r = s.arc0.z;
    float phiLo = s.arc1.x;
    float phiHi = s.arc1.y;
    if (R < 1e-9) {
        // 球面(圆心在刀轴上)
        vec3 q = vec3(O.x, O.y, O.z - zc);
        float a = dot(D, D);
        float b = 2.0 * dot(q, D);
        float c = dot(q, q) - r * r;
        float r0, r1;
        int n = solveQuadratic(a, b, c, r0, r1);
        float roots[2];
        int cnt = 0;
        for (int i = 0; i < n; ++i) {
            float tt = (i == 0) ? r0 : r1;
            float x = O.x + tt * D.x;
            float y = O.y + tt * D.y;
            float z = O.z + tt * D.z;
            float rho = sqrt(x * x + y * y);
            float phi = atan(z - zc, rho);
            if (phi >= phiLo - 1e-6 && phi <= phiHi + 1e-6) roots[cnt++] = tt;
        }
        return nearestRoot(roots, cnt, tGuess, t);
    }
    // 环面:Newton 迭代(以光栅化深度 tGuess 为初值)。
    float tt = tGuess;
    for (int i = 0; i < 24; ++i) {
        float x = O.x + tt * D.x;
        float y = O.y + tt * D.y;
        float z = O.z + tt * D.z;
        float rho2 = x * x + y * y;
        float rho = sqrt(rho2);
        if (rho < 1e-12) return false;
        float dr = rho - R;
        float dz = z - zc;
        float F = dr * dr + dz * dz - r * r;
        float rhoP = (x * D.x + y * D.y) / rho;
        float Fp = 2.0 * dr * rhoP + 2.0 * dz * D.z;
        if (abs(Fp) < 1e-15) break;
        tt -= F / Fp;
        if (tt < -1e-6) break;
    }
    float x = O.x + tt * D.x;
    float y = O.y + tt * D.y;
    float z = O.z + tt * D.z;
    float rho = sqrt(x * x + y * y);
    float dr = rho - R;
    float dz = z - zc;
    float F = dr * dr + dz * dz - r * r;
    float phi = atan(dz, dr);
    if (tt >= -1e-6 && abs(F) <= 1e-6 && phi >= phiLo - 1e-6 && phi <= phiHi + 1e-6) {
        t = tt;
        return true;
    }
    return false;
}

bool intersectSegment(Segment s, vec3 O, vec3 D, float tGuess, out float t) {
    if (s.meta.x < 0.5) return intersectLine(s, O, D, tGuess, t);
    return intersectArc(s, O, D, tGuess, t);
}

void main() {
    // 由像素重建 Dexel 射线(网格中心约定),再变换到刀具局部。
    float px = gl_FragCoord.x - 0.5;
    float py = gl_FragCoord.y - 0.5;
    float su = uUmin + (float(uU0) + px) * uDu;
    float sv = uVmin + (float(uV0) + py) * uDv;
    vec3 origin = setComp(setComp(vec3(0.0), uPermU, su), uPermV, sv);
    vec3 dir = setComp(vec3(0.0), uDepthAxis, 1.0);

    mat4 inv = invPose[vInstId];
    vec3 oL = (inv * vec4(origin, 1.0)).xyz;
    vec3 dL = (inv * vec4(dir, 0.0)).xyz;
    dL = normalize(dL);

    float tGuess = sw(uDepthAxis, vWorld);
    float t = tGuess;
    if (vSegId >= 0 && vSegId < uNumSegments) {
        if (!intersectSegment(segs[vSegId], oL, dL, tGuess, t)) {
            t = tGuess; // 求交失败回退到光栅化深度
        }
    }
    outDepth = vec2(t, t);
}
)GLSL";

} // namespace camx::sim
