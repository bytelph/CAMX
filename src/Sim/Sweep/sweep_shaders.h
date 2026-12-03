#pragma once

// Phase 2 GPU 扫掠体深度采样 GLSL(技术方案 §6.5 / 论文 §4.2.1)。
// 顶点已由 CPU 预变换到世界空间,着色器仅做正交投影 + 轴置换 + 深度归一化;
// 片元着色器把插值后的世界深度写入 RG32F(R=最小深度,Bottom;G=最大深度,Top)。

namespace camx::sim {

inline constexpr const char* kSweepVertexShader = R"GLSL(
#version 330 core
layout(location = 0) in vec3 aPos;   // 世界空间顶点(CPU 预变换)
uniform int uPermU;      // u 轴:X=0,Y=1,Z=2
uniform int uPermV;      // v 轴
uniform int uDepthAxis;  // 深度轴
uniform float uUmin, uVmin, uDu, uDv;   // 采样网格参数
uniform int uU0, uV0;    // ROI 网格原点
uniform float uWidth, uHeight;          // ROI 像素尺寸
uniform float uDepthMin, uDepthMax;     // 深度归一化范围
uniform float uZSign;    // +1 求最小深度,-1 求最大深度
out vec3 vWorld;

float sw(int c, vec3 v) {
    if (c == 0) return v.x;
    if (c == 1) return v.y;
    return v.z;
}

void main() {
    vWorld = aPos;
    float su = sw(uPermU, aPos);
    float sv = sw(uPermV, aPos);
    float sd = sw(uDepthAxis, aPos);
    // 对齐 dexel 网格单元中心到像素中心,并归一化到 NDC[-1,1]。
    vec3 ndc;
    ndc.x = 2.0 * ((su - uUmin) / uDu - float(uU0) + 0.5) / uWidth - 1.0;
    ndc.y = 2.0 * ((sv - uVmin) / uDv - float(uV0) + 0.5) / uHeight - 1.0;
    ndc.z = uZSign * (2.0 * (sd - uDepthMin) / (uDepthMax - uDepthMin) - 1.0);
    gl_Position = vec4(ndc, 1.0);
}
)GLSL";

inline constexpr const char* kSweepFragmentShader = R"GLSL(
#version 330 core
in vec3 vWorld;
uniform int uDepthAxis;
out vec2 outDepth;

float sw(int c, vec3 v) {
    if (c == 0) return v.x;
    if (c == 1) return v.y;
    return v.z;
}

void main() {
    outDepth = vec2(sw(uDepthAxis, vWorld), sw(uDepthAxis, vWorld));
}
)GLSL";

} // namespace camx::sim
