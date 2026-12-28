// 法线算法单元测试（node --test tests/web/test_normals.mjs）。
// 规则对齐 src/Graphics/graphics_mesh_data_source.cpp：
// 位置量化焊接 tol=max(1e-5, diag*2e-6)，仅合并面法线点积 >= 0.55 的相邻面，
// 面积加权平均，退化面法线回退 (0,0,1)。
import test from 'node:test';
import assert from 'node:assert/strict';
import { computeCornerNormals } from '../../web/viewer/js/normals.js';

function near(actual, expected, eps = 1e-5) {
  assert.ok(Math.abs(actual - expected) <= eps,
    `expected ${expected}, got ${actual}`);
}
function triNormal(out, tri, corner) {
  const o = (tri * 3 + corner) * 3;
  return [out[o], out[o + 1], out[o + 2]];
}

test('coplanar triangles get the shared face normal at every corner', () => {
  const pos = new Float32Array([
    0, 0, 0, 1, 0, 0, 0, 1, 0,
    1, 0, 0, 1, 1, 0, 0, 1, 0,
  ]);
  const tris = new Uint32Array([0, 1, 2, 3, 4, 5]);
  const n = computeCornerNormals(pos, tris);
  assert.equal(n.length, 18);
  for (let i = 0; i < 6; ++i) {
    const v = triNormal(n, i < 3 ? 0 : 1, i % 3);
    near(v[0], 0); near(v[1], 0); near(v[2], 1);
  }
});

test('a 90-degree crease keeps each face normal (not averaged)', () => {
  const pos = new Float32Array([
    0, 0, 0, 1, 0, 0, 0, 1, 0,   // A: +Z
    0, 0, 0, 1, 0, 0, 0, 0, 1,   // B: (1,0,0)x(0,0,1) = (0,-1,0)
  ]);
  const tris = new Uint32Array([0, 1, 2, 3, 4, 5]);
  const n = computeCornerNormals(pos, tris);
  for (let c = 0; c < 3; ++c) {
    const a = triNormal(n, 0, c);
    near(a[0], 0); near(a[1], 0); near(a[2], 1);
    const b = triNormal(n, 1, c);
    near(b[0], 0); near(b[1], -1); near(b[2], 0);
  }
});

test('area-weighted average across a 45-degree weld by position (unwelded indices)', () => {
  const c = Math.SQRT1_2;
  // v0-v2 = tri A (+Z), v3-v5 = tri B rotated 45 deg about shared edge (v0/v3 and v1/v4
  // are duplicate coordinates, must still weld).
  const pos = new Float32Array([
    0, 0, 0, 1, 0, 0, 0, 1, 0,
    0, 0, 0, 1, 0, 0, 0, c, c,
  ]);
  const tris = new Uint32Array([0, 1, 2, 3, 4, 5]);
  const n = computeCornerNormals(pos, tris);
  // Shared-edge corners: normalize(A + B) = (0, -0.38268, 0.92388)
  const expectedZ = 0.92388;
  const expectedY = -0.38268;
  for (const [t, corner] of [[0, 0], [0, 1], [1, 0], [1, 1]]) {
    const v = triNormal(n, t, corner);
    near(v[0], 0, 1e-4);
    near(v[1], expectedY, 1e-4);
    near(v[2], expectedZ, 1e-4);
  }
  // Non-shared corner of A keeps A's own normal; non-shared corner of B keeps B's.
  const onlyA = triNormal(n, 0, 2);
  near(onlyA[0], 0); near(onlyA[1], 0); near(onlyA[2], 1);
  const onlyB = triNormal(n, 1, 2);
  near(onlyB[1], -c, 1e-4); near(onlyB[2], c, 1e-4);
});

test('zero-area triangle falls back to (0,0,1) without NaN', () => {
  const pos = new Float32Array([0, 0, 0, 1, 0, 0, 2, 0, 0]);
  const tris = new Uint32Array([0, 1, 2]);
  const n = computeCornerNormals(pos, tris);
  for (let c = 0; c < 3; ++c) {
    const v = triNormal(n, 0, c);
    assert.ok(Number.isFinite(v[0]) && Number.isFinite(v[1]) && Number.isFinite(v[2]));
    near(v[0], 0); near(v[1], 0); near(v[2], 1);
  }
});

test('empty input returns empty output', () => {
  const n = computeCornerNormals(new Float32Array(), new Uint32Array());
  assert.equal(n.length, 0);
});
