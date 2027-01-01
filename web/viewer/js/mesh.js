// GPU mesh: expanded per-corner buffers for smooth/flat lighting, optional edge lines
// and lazily-built shrink geometry (display mode 7).

import { computeCornerNormals } from './normals.js';

const SHRINK_RATIO = 0.8;

function computeBounds(positions) {
  let minX = Infinity, minY = Infinity, minZ = Infinity;
  let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
  for (let i = 0; i + 2 < positions.length; i += 3) {
    const x = positions[i], y = positions[i + 1], z = positions[i + 2];
    if (x < minX) minX = x;
    if (y < minY) minY = y;
    if (z < minZ) minZ = z;
    if (x > maxX) maxX = x;
    if (y > maxY) maxY = y;
    if (z > maxZ) maxZ = z;
  }
  if (!Number.isFinite(minX)) return null;
  return [[minX, minY, minZ], [maxX, maxY, maxZ]];
}

function buildExpanded(positions, indices) {
  const triCount = Math.floor(indices.length / 3);
  const smooth = computeCornerNormals(positions, indices);
  // interleaved: pos(3) smoothN(3) flatN(3) = 9 floats per corner, 27 per triangle
  const data = new Float32Array(triCount * 27);

  for (let t = 0; t < triCount; ++t) {
    const i0 = indices[t * 3] * 3;
    const i1 = indices[t * 3 + 1] * 3;
    const i2 = indices[t * 3 + 2] * 3;
    const ax = positions[i0], ay = positions[i0 + 1], az = positions[i0 + 2];
    const bx = positions[i1], by = positions[i1 + 1], bz = positions[i1 + 2];
    const cx = positions[i2], cy = positions[i2 + 1], cz = positions[i2 + 2];
    let nx = (by - ay) * (cz - az) - (bz - az) * (cy - ay);
    let ny = (bz - az) * (cx - ax) - (bx - ax) * (cz - az);
    let nz = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    const nl = Math.hypot(nx, ny, nz);
    if (nl > 1e-12) { nx /= nl; ny /= nl; nz /= nl; } else { nx = 0; ny = 0; nz = 1; }

    const src = [i0, i1, i2];
    for (let c = 0; c < 3; ++c) {
      const o = (t * 3 + c) * 9;
      const s = src[c];
      data[o] = positions[s];
      data[o + 1] = positions[s + 1];
      data[o + 2] = positions[s + 2];
      const so = (t * 3 + c) * 3;
      data[o + 3] = smooth[so];
      data[o + 4] = smooth[so + 1];
      data[o + 5] = smooth[so + 2];
      data[o + 6] = nx;
      data[o + 7] = ny;
      data[o + 8] = nz;
    }
  }
  return data;
}

function buildShrunk(positions, indices) {
  const triCount = Math.floor(indices.length / 3);
  const smooth = computeCornerNormals(positions, indices);
  const data = new Float32Array(triCount * 27);
  for (let t = 0; t < triCount; ++t) {
    const i0 = indices[t * 3] * 3;
    const i1 = indices[t * 3 + 1] * 3;
    const i2 = indices[t * 3 + 2] * 3;
    const gx = (positions[i0] + positions[i1] + positions[i2]) / 3;
    const gy = (positions[i0 + 1] + positions[i1 + 1] + positions[i2 + 1]) / 3;
    const gz = (positions[i0 + 2] + positions[i1 + 2] + positions[i2 + 2]) / 3;
    let nx = (positions[i1 + 1] - positions[i0 + 1]) * (positions[i2 + 2] - positions[i0 + 2]) -
             (positions[i1 + 2] - positions[i0 + 2]) * (positions[i2 + 1] - positions[i0 + 1]);
    let ny = (positions[i1 + 2] - positions[i0 + 2]) * (positions[i2] - positions[i0]) -
             (positions[i1] - positions[i0]) * (positions[i2 + 2] - positions[i0 + 2]);
    let nz = (positions[i1] - positions[i0]) * (positions[i2 + 1] - positions[i0 + 1]) -
             (positions[i1 + 1] - positions[i0 + 1]) * (positions[i2] - positions[i0]);
    const nl = Math.hypot(nx, ny, nz);
    if (nl > 1e-12) { nx /= nl; ny /= nl; nz /= nl; } else { nx = 0; ny = 0; nz = 1; }
    const src = [i0, i1, i2];
    for (let c = 0; c < 3; ++c) {
      const o = (t * 3 + c) * 9;
      const s = src[c];
      data[o] = gx + (positions[s] - gx) * SHRINK_RATIO;
      data[o + 1] = gy + (positions[s + 1] - gy) * SHRINK_RATIO;
      data[o + 2] = gz + (positions[s + 2] - gz) * SHRINK_RATIO;
      const so = (t * 3 + c) * 3;
      data[o + 3] = smooth[so];
      data[o + 4] = smooth[so + 1];
      data[o + 5] = smooth[so + 2];
      data[o + 6] = nx;
      data[o + 7] = ny;
      data[o + 8] = nz;
    }
  }
  return data;
}

function makeInterleavedVao(gl, data) {
  const vao = gl.createVertexArray();
  const vbo = gl.createBuffer();
  gl.bindVertexArray(vao);
  gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
  gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
  const stride = 9 * 4;
  gl.enableVertexAttribArray(0);
  gl.vertexAttribPointer(0, 3, gl.FLOAT, false, stride, 0);
  gl.enableVertexAttribArray(1);
  gl.vertexAttribPointer(1, 3, gl.FLOAT, false, stride, 3 * 4);
  gl.enableVertexAttribArray(2);
  gl.vertexAttribPointer(2, 3, gl.FLOAT, false, stride, 6 * 4);
  gl.bindVertexArray(null);
  return { vao, vbo };
}

export class GpuMesh {
  constructor(gl, desc, options = {}) {
    this.gl = gl;
    this.positions = desc.positions instanceof Float32Array
      ? desc.positions : new Float32Array(desc.positions);
    this.bounds = Array.isArray(desc.bounds) && desc.bounds.length >= 6
      ? [[desc.bounds[0], desc.bounds[1], desc.bounds[2]],
         [desc.bounds[3], desc.bounds[4], desc.bounds[5]]]
      : computeBounds(this.positions);
    this.groups = new Map();
    this.withEdges = !!options.withEdges;
    this._shrinkCache = new Map();

    const names = Object.keys(desc.groups || {});
    for (const name of names) {
      const indices = desc.groups[name] instanceof Uint32Array
        ? desc.groups[name] : new Uint32Array(desc.groups[name]);
      const triCount = Math.floor(indices.length / 3);
      if (triCount <= 0) continue;
      const data = buildExpanded(this.positions, indices);
      const { vao, vbo } = makeInterleavedVao(gl, data);
      const entry = { vao, vbo, vertexCount: triCount * 3, indices, triCount, edge: null };
      if (this.withEdges) entry.edge = this._makeEdge(gl, indices);
      this.groups.set(name, entry);
    }
  }

  _makeEdge(gl, indices) {
    const triCount = Math.floor(indices.length / 3);
    const edgeIndices = new Uint32Array(triCount * 6);
    for (let t = 0; t < triCount; ++t) {
      const a = indices[t * 3], b = indices[t * 3 + 1], c = indices[t * 3 + 2];
      const o = t * 6;
      edgeIndices[o] = a; edgeIndices[o + 1] = b;
      edgeIndices[o + 2] = b; edgeIndices[o + 3] = c;
      edgeIndices[o + 4] = c; edgeIndices[o + 5] = a;
    }
    const vao = gl.createVertexArray();
    const vbo = gl.createBuffer();
    const ebo = gl.createBuffer();
    gl.bindVertexArray(vao);
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    gl.bufferData(gl.ARRAY_BUFFER, this.positions, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 12, 0);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ebo);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, edgeIndices, gl.STATIC_DRAW);
    gl.bindVertexArray(null);
    return { vao, vbo, ebo, count: edgeIndices.length };
  }

  _ensureShrink(name) {
    if (this._shrinkCache.has(name)) return this._shrinkCache.get(name);
    const entry = this.groups.get(name);
    if (!entry) return null;
    const gl = this.gl;
    const data = buildShrunk(this.positions, entry.indices);
    const { vao, vbo } = makeInterleavedVao(gl, data);
    const res = { vao, vbo };
    this._shrinkCache.set(name, res);
    return res;
  }

  // Draw a group as triangles with the mesh shader. flat: use face normals.
  drawTriangles(gl, groupName, flat = false, shrink = false) {
    const entry = this.groups.get(groupName);
    if (!entry) return;
    let vao = entry.vao;
    if (shrink) {
      const s = this._ensureShrink(groupName);
      if (!s) return;
      vao = s.vao;
    }
    gl.bindVertexArray(vao);
    gl.drawArrays(gl.TRIANGLES, 0, entry.vertexCount);
    gl.bindVertexArray(null);
  }

  drawEdges(gl, groupName) {
    const entry = this.groups.get(groupName);
    if (!entry || !entry.edge) return;
    gl.bindVertexArray(entry.edge.vao);
    gl.drawElements(gl.LINES, entry.edge.count, gl.UNSIGNED_INT, 0);
    gl.bindVertexArray(null);
  }

  dispose() {
    const gl = this.gl;
    for (const entry of this.groups.values()) {
      if (entry.vao) gl.deleteVertexArray(entry.vao);
      if (entry.vbo) gl.deleteBuffer(entry.vbo);
      if (entry.edge) {
        gl.deleteVertexArray(entry.edge.vao);
        gl.deleteBuffer(entry.edge.vbo);
        gl.deleteBuffer(entry.edge.ebo);
      }
    }
    for (const s of this._shrinkCache.values()) {
      if (s.vao) gl.deleteVertexArray(s.vao);
      if (s.vbo) gl.deleteBuffer(s.vbo);
    }
    this.groups.clear();
    this._shrinkCache.clear();
  }
}
