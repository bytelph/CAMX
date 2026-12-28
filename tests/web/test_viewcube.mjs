// View cube hit-test unit test: clicking the cube center must return the face facing the camera.
import test from 'node:test';
import assert from 'node:assert/strict';
import { hitTestViewCube } from '../../web/viewer/js/viewcube.js';

const W = 1400, H = 900;
const CX = W - 8 - 23, CY = 8 + 23;

test('view cube center hit returns the camera-facing face for all 6 axes', () => {
  const cases = [
    [[1, 0, 0], 'right'],
    [[-1, 0, 0], 'left'],
    [[0, 1, 0], 'back'],
    [[0, -1, 0], 'front'],
    [[0, 0, 1], 'top'],
    [[0, 0, -1], 'bottom'],
  ];
  for (const [dir, expected] of cases) {
    const hit = hitTestViewCube(CX, CY, W, H, dir);
    assert.ok(hit, `expected hit for ${dir}`);
    assert.equal(hit.name, expected, `dir ${dir}`);
  }
});

test('click outside the cube region returns null', () => {
  assert.equal(hitTestViewCube(10, 10, W, H, [1, 0, 0]), null);
});
