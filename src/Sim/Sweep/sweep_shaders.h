#pragma once

// Phase 2 GPU 扫掠体深度采样 GLSL(技术方案 §6.3 / §6.5,Phase 6 instancing)。
//
// 刀具模板网格顶点以 ToolLocal 坐标上传一次;位姿矩阵按实例上传:
//   - GL 4.3+:SSBO(mat4 pose[]) → gl_InstanceID 索引(审计 #2 的 Tool Pose SSBO);
//   - GL 3.3 :instanced 顶点属性(location 1..4,divisor=1)。
// 顶点着色器把模板顶点变换到世界空间并做正交投影 + 轴置换 + 深度归一化;
// 片元着色器把插值后的世界深度写入 RG32F(R=Bottom,G=Top)。

namespace camx::sim {

// 3.3 core:位姿矩阵作为 instanced 顶点属性。
inline constexpr const char* kSweepVertexShader = R"GLSL(
#version 330 core
layout(location = 0) in vec3 aPos;    // ToolLocal 模板顶点
layout(location = 1) in mat4 aPose;   // ToolLocal → World(instanced,location 1..4)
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
    vec3 w = (aPose * vec4(aPos, 1.0)).xyz;
    vWorld = w;
    float su = sw(uPermU, w);
    float sv = sw(uPermV, w);
    float sd = sw(uDepthAxis, w);
    vec3 ndc;
    ndc.x = 2.0 * ((su - uUmin) / uDu - float(uU0) + 0.5) / uWidth - 1.0;
    ndc.y = 2.0 * ((sv - uVmin) / uDv - float(uV0) + 0.5) / uHeight - 1.0;
    ndc.z = uZSign * (2.0 * (sd - uDepthMin) / (uDepthMax - uDepthMin) - 1.0);
    gl_Position = vec4(ndc, 1.0);
}
)GLSL";

// 4.3 core:位姿矩阵走 SSBO。
inline constexpr const char* kSweepVertexShaderSsbo = R"GLSL(
#version 430 core
layout(location = 0) in vec3 aPos;
layout(std430, binding = 2) buffer PoseBlock { mat4 pose[]; };
uniform int uPermU;
uniform int uPermV;
uniform int uDepthAxis;
uniform float uUmin, uVmin, uDu, uDv;
uniform int uU0, uV0;
uniform float uWidth, uHeight;
uniform float uDepthMin, uDepthMax;
uniform float uZSign;
out vec3 vWorld;

float sw(int c, vec3 v) {
    if (c == 0) return v.x;
    if (c == 1) return v.y;
    return v.z;
}

void main() {
    vec3 w = (pose[gl_InstanceID] * vec4(aPos, 1.0)).xyz;
    vWorld = w;
    float su = sw(uPermU, w);
    float sv = sw(uPermV, w);
    float sd = sw(uDepthAxis, w);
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
