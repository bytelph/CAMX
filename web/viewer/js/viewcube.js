// Mini WebGL view cube rendered into the top-right corner (separate scissor viewport,
// orthographic projection). Faces: +X右 -X左 +Y后 -Y前 +Z上 -Z下.

import { createProgram } from './gl.js';
import { VIEWCUBE_VS, VIEWCUBE_FS } from './shaders.js';
import { mat4LookAt, mat4Ortho, mat4Mul, vec3 } from './math.js';

const CSS_SIZE = 46;
const CSS_MARGIN = 8;
const HALF_ORTHO = 1.05;
const CUBE_HALF = 0.5;

const FACES = [
  { normal: [1, 0, 0], name: 'right', label: '右' },
  { normal: [-1, 0, 0], name: 'left', label: '左' },
  { normal: [0, 1, 0], name: 'back', label: '后' },
  { normal: [0, -1, 0], name: 'front', label: '前' },
  { normal: [0, 0, 1], name: 'top', label: '上' },
  { normal: [0, 0, -1], name: 'bottom', label: '下' },
];

function buildAtlas() {
  const cell = 128;
  const canvas = document.createElement('canvas');
  canvas.width = cell * 3;
  canvas.height = cell * 2;
  const ctx = canvas.getContext('2d');
  for (let i = 0; i < 6; ++i) {
    const col = i % 3;
    const row = Math.floor(i / 3);
    const x = col * cell;
    const y = row * cell;
    ctx.fillStyle = '#e9edf2';
    ctx.fillRect(x, y, cell, cell);
    ctx.strokeStyle = '#aab3bf';
    ctx.lineWidth = 4;
    ctx.strokeRect(x + 2, y + 2, cell - 4, cell - 4);
    ctx.fillStyle = '#2b3038';
    ctx.font = 'bold 68px "Microsoft YaHei", "Segoe UI", sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(FACES[i].label, x + cell / 2, y + cell / 2 + 4);
  }
  return canvas;
}

function upForDirection(dir) {
  if (Math.abs(dir[2]) > 0.999) return [0, 1, 0];
  return [0, 0, 1];
}

export class ViewCube {
  constructor(gl) {
    this.gl = gl;
    this.prog = createProgram(gl, VIEWCUBE_VS, VIEWCUBE_FS);
    this.hoverFace = -1;
    this._buildGeometry();
    this._buildTexture();
  }

  _buildGeometry() {
    const gl = this.gl;
    const verts = []; // pos3, normal3, uv2, face1
    const indices = [];
    for (let f = 0; f < 6; ++f) {
      const n = FACES[f].normal;
      const up0 = Math.abs(n[2]) > 0.9 ? [0, 1, 0] : [0, 0, 1];
      const x = vec3.normalize(vec3.cross(up0, n));
      const y = vec3.cross(n, x);
      const c = [n[0] * CUBE_HALF, n[1] * CUBE_HALF, n[2] * CUBE_HALF];
      const h = CUBE_HALF;
      const tl = [c[0] - x[0] * h + y[0] * h, c[1] - x[1] * h + y[1] * h, c[2] - x[2] * h + y[2] * h];
      const tr = [c[0] + x[0] * h + y[0] * h, c[1] + x[1] * h + y[1] * h, c[2] + x[2] * h + y[2] * h];
      const br = [c[0] + x[0] * h - y[0] * h, c[1] + x[1] * h - y[1] * h, c[2] + x[2] * h - y[2] * h];
      const bl = [c[0] - x[0] * h - y[0] * h, c[1] - x[1] * h - y[1] * h, c[2] - x[2] * h - y[2] * h];

      const col = f % 3;
      const row = Math.floor(f / 3);
      const u0 = col / 3, u1 = (col + 1) / 3;
      const v0 = row / 2, v1 = (row + 1) / 2;
      const corners = [
        [tl, u0, v0], [tr, u1, v0], [br, u1, v1], [bl, u0, v1],
      ];
      const base = verts.length / 9;
      for (const [p, u, v] of corners) {
        verts.push(p[0], p[1], p[2], n[0], n[1], n[2], u, v, f);
      }
      indices.push(base, base + 1, base + 2, base, base + 2, base + 3);
    }
    this.vertexCount = indices.length;
    const vao = gl.createVertexArray();
    const vbo = gl.createBuffer();
    const ebo = gl.createBuffer();
    gl.bindVertexArray(vao);
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(verts), gl.STATIC_DRAW);
    const stride = 9 * 4;
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, stride, 0);
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 3, gl.FLOAT, false, stride, 12);
    gl.enableVertexAttribArray(2);
    gl.vertexAttribPointer(2, 2, gl.FLOAT, false, stride, 24);
    gl.enableVertexAttribArray(3);
    gl.vertexAttribPointer(3, 1, gl.FLOAT, false, stride, 32);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ebo);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, new Uint32Array(indices), gl.STATIC_DRAW);
    gl.bindVertexArray(null);
    this.vao = vao;
    this.vbo = vbo;
    this.ebo = ebo;
  }

  _buildTexture() {
    const gl = this.gl;
    const canvas = buildAtlas();
    this.tex = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, this.tex);
    gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, false);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, canvas);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
    gl.bindTexture(gl.TEXTURE_2D, null);
  }

  renderOrder() {
    return CSS_SIZE + 2 * CSS_MARGIN;
  }

  // dir = normalized vector from target toward eye (camera direction).
  draw(dir, canvasWpx, canvasHpx, dpr) {
    const gl = this.gl;
    const sizePx = Math.round(CSS_SIZE * dpr);
    const marginPx = Math.round(CSS_MARGIN * dpr);
    const x = Math.max(0, canvasWpx - marginPx - sizePx);
    const y = Math.max(0, canvasHpx - marginPx - sizePx);

    gl.enable(gl.SCISSOR_TEST);
    gl.scissor(x, y, sizePx, sizePx);
    gl.viewport(x, y, sizePx, sizePx);
    gl.clearDepth(1);
    gl.clear(gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
    gl.disable(gl.CULL_FACE);

    const view = mat4LookAt(vec3.scale(dir, 3), [0, 0, 0], upForDirection(dir));
    const proj = mat4Ortho(-HALF_ORTHO, HALF_ORTHO, -HALF_ORTHO, HALF_ORTHO, -10, 10);
    const { program, u } = this.prog;
    gl.useProgram(program);
    gl.uniformMatrix4fv(u.uView, false, view);
    gl.uniformMatrix4fv(u.uProj, false, proj);
    gl.uniform1i(u.uTex, 0);
    gl.uniform1i(u.uHoverFace, this.hoverFace);
    gl.activeTexture(gl.TEXTURE0);
    gl.bindTexture(gl.TEXTURE_2D, this.tex);
    gl.bindVertexArray(this.vao);
    gl.drawElements(gl.TRIANGLES, this.vertexCount, gl.UNSIGNED_INT, 0);
    gl.bindVertexArray(null);
    gl.disable(gl.SCISSOR_TEST);
  }

  // cssX/cssY relative to the canvas top-left. Returns {face, name} or null.
  hitTest(cssX, cssY, cssW, cssH, dir) {
    return hitTestViewCube(cssX, cssY, cssW, cssH, dir);
  }
}

// Pure hit-test (also used by node tests).
export function hitTestViewCube(cssX, cssY, cssW, cssH, dir) {
  const x0 = cssW - CSS_MARGIN - CSS_SIZE;
  const y0 = CSS_MARGIN;
  if (cssX < x0 || cssX > x0 + CSS_SIZE || cssY < y0 || cssY > y0 + CSS_SIZE) return null;
  const nx = ((cssX - x0) / CSS_SIZE) * 2 - 1;
  const ny = 1 - ((cssY - y0) / CSS_SIZE) * 2;
  const up0 = upForDirection(dir);
  const xAxis = vec3.normalize(vec3.cross(up0, dir));
  const yAxis = vec3.cross(dir, xAxis);
  const origin = [
    dir[0] * 3 + xAxis[0] * nx * HALF_ORTHO + yAxis[0] * ny * HALF_ORTHO,
    dir[1] * 3 + xAxis[1] * nx * HALF_ORTHO + yAxis[1] * ny * HALF_ORTHO,
    dir[2] * 3 + xAxis[2] * nx * HALF_ORTHO + yAxis[2] * ny * HALF_ORTHO,
  ];
  const d = [-dir[0], -dir[1], -dir[2]];
  let tmin = -Infinity, tmax = Infinity, hitAxis = -1, hitSign = 0;
  for (let a = 0; a < 3; ++a) {
    if (Math.abs(d[a]) < 1e-9) {
      if (origin[a] < -CUBE_HALF || origin[a] > CUBE_HALF) return null;
      continue;
    }
    let t1 = (-CUBE_HALF - origin[a]) / d[a];
    let t2 = (CUBE_HALF - origin[a]) / d[a];
    // Entry plane normal: ray travelling +a enters through the -a face (and vice versa).
    const entrySign = d[a] > 0 ? -1 : 1;
    if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; }
    if (t1 > tmin) { tmin = t1; hitAxis = a; hitSign = entrySign; }
    if (t2 < tmax) tmax = t2;
    if (tmin > tmax) return null;
  }
  if (hitAxis < 0 || tmax < 0) return null;
  const n = [0, 0, 0];
  n[hitAxis] = hitSign;
  let face = -1;
  for (let i = 0; i < 6; ++i) {
    if (FACES[i].normal[0] === n[0] && FACES[i].normal[1] === n[1] &&
        FACES[i].normal[2] === n[2]) { face = i; break; }
  }
  if (face < 0) return null;
  return { face, name: FACES[face].name };
}
