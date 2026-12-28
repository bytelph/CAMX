// Hand-written GLSL ES 3.00 shaders (#version 300 es).

export const MESH_VS = `#version 300 es
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNSmooth;
layout(location = 2) in vec3 aNFlat;

uniform mat4 uModel;
uniform mat4 uViewProj;
uniform int uFlat;

out vec3 vWorldPos;
out vec3 vNormal;

void main() {
  vec4 wp = uModel * vec4(aPos, 1.0);
  vWorldPos = wp.xyz;
  vec3 n = (uFlat == 1) ? aNFlat : aNSmooth;
  vNormal = mat3(uModel) * n;
  gl_Position = uViewProj * wp;
}
`;

export const MESH_FS = `#version 300 es
precision highp float;

in vec3 vWorldPos;
in vec3 vNormal;

uniform vec3 uColor;
uniform vec3 uHighlightColor;
uniform float uHighlightMix;
uniform float uAmbient;
uniform float uDiffuse;
uniform float uSpecular;
uniform float uShininess;
uniform float uOpacity;
uniform int uUnlit;
uniform int uTwoSided;
uniform vec3 uCameraPos;

out vec4 outColor;

void main() {
  if (uUnlit == 1) {
    outColor = vec4(uColor, uOpacity);
    return;
  }
  vec3 n = normalize(vNormal);
  if (!gl_FrontFacing && uTwoSided == 1) n = -n;
  vec3 L = normalize(uCameraPos - vWorldPos);
  float ndl = max(dot(n, L), 0.0);
  float expo = 2.0 + 62.0 * clamp(uShininess, 0.0, 1.0);
  float spec = pow(max(dot(n, L), 0.0), expo);
  vec3 base = mix(uColor, uHighlightColor, clamp(uHighlightMix, 0.0, 1.0));
  vec3 col = base * (uAmbient + uDiffuse * ndl) + vec3(1.0) * uSpecular * spec;
  outColor = vec4(clamp(col, 0.0, 1.0), uOpacity);
}
`;

export const LINE_VS = `#version 300 es
layout(location = 0) in vec3 aPos;
uniform mat4 uModel;
uniform mat4 uViewProj;
uniform float uPointSize;
void main() {
  gl_Position = uViewProj * uModel * vec4(aPos, 1.0);
  gl_PointSize = uPointSize;
}
`;

export const LINE_FS = `#version 300 es
precision highp float;
uniform vec4 uColor;
out vec4 outColor;
void main() {
  outColor = uColor;
}
`;

export const VIEWCUBE_VS = `#version 300 es
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aUv;
layout(location = 3) in float aFace;

uniform mat4 uView;
uniform mat4 uProj;

out vec3 vNormalView;
out vec2 vUv;
flat out int vFace;

void main() {
  vNormalView = mat3(uView) * aNormal;
  vUv = aUv;
  vFace = int(aFace + 0.5);
  gl_Position = uProj * uView * vec4(aPos, 1.0);
}
`;

export const VIEWCUBE_FS = `#version 300 es
precision highp float;
in vec3 vNormalView;
in vec2 vUv;
flat in int vFace;
uniform sampler2D uTex;
uniform int uHoverFace;
out vec4 outColor;
void main() {
  vec4 tex = texture(uTex, vUv);
  float shade = 0.70 + 0.30 * abs(normalize(vNormalView).z);
  vec3 col = tex.rgb * shade;
  if (vFace == uHoverFace) col = mix(col, vec3(0.35, 0.62, 1.0), 0.35);
  outColor = vec4(col, 1.0);
}
`;
