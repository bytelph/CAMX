// CPU ray casting against pickable geometry (imported model + simulation stock pages).
// Mesh-only: body/face/edge/point are derived from the nearest hit triangle.

import { mat4Invert, mat4TransformPoint, mat4TransformDir, vec3 } from './math.js';

function rayTriangle(origin, dir, ax, ay, az, bx, by, bz, cx, cy, cz) {
  const e1x = bx - ax, e1y = by - ay, e1z = bz - az;
  const e2x = cx - ax, e2y = cy - ay, e2z = cz - az;
  const px = dir[1] * e2z - dir[2] * e2y;
  const py = dir[2] * e2x - dir[0] * e2z;
  const pz = dir[0] * e2y - dir[1] * e2x;
  const det = e1x * px + e1y * py + e1z * pz;
  if (Math.abs(det) < 1e-14) return null;
  const inv = 1 / det;
  const tx = origin[0] - ax, ty = origin[1] - ay, tz = origin[2] - az;
  const u = (tx * px + ty * py + tz * pz) * inv;
  if (u < 0 || u > 1) return null;
  const qx = ty * e1z - tz * e1y;
  const qy = tz * e1x - tx * e1z;
  const qz = tx * e1y - ty * e1x;
  const v = (dir[0] * qx + dir[1] * qy + dir[2] * qz) * inv;
  if (v < 0 || u + v > 1) return null;
  const t = (e2x * qx + e2y * qy + e2z * qz) * inv;
  if (t <= 1e-6) return null;
  return { t, u, v };
}

function closestOnSegment(p, a, b) {
  const abx = b[0] - a[0], aby = b[1] - a[1], abz = b[2] - a[2];
  const denom = abx * abx + aby * aby + abz * abz;
  let s = denom > 1e-20
    ? ((p[0] - a[0]) * abx + (p[1] - a[1]) * aby + (p[2] - a[2]) * abz) / denom
    : 0;
  s = Math.max(0, Math.min(1, s));
  const q = [a[0] + abx * s, a[1] + aby * s, a[2] + abz * s];
  const dx = p[0] - q[0], dy = p[1] - q[1], dz = p[2] - q[2];
  return { q, distSq: dx * dx + dy * dy + dz * dz };
}

function makeHit(model, invModel, origin, dir, type, pageKey, group, mesh, triIndex, t, localP) {
  const worldP = mat4TransformPoint(model, localP);
  const entry = mesh.groups.get(group);
  const idx = entry.indices;
  const pos = mesh.positions;
  const ia = idx[triIndex * 3] * 3;
  const ib = idx[triIndex * 3 + 1] * 3;
  const ic = idx[triIndex * 3 + 2] * 3;
  const la = [pos[ia], pos[ia + 1], pos[ia + 2]];
  const lb = [pos[ib], pos[ib + 1], pos[ib + 2]];
  const lc = [pos[ic], pos[ic + 1], pos[ic + 2]];

  const eab = closestOnSegment(localP, la, lb);
  const ebc = closestOnSegment(localP, lb, lc);
  const eca = closestOnSegment(localP, lc, la);
  let best = eab;
  let edgeLocal = [la, lb];
  if (ebc.distSq < best.distSq) { best = ebc; edgeLocal = [lb, lc]; }
  if (eca.distSq < best.distSq) { best = eca; edgeLocal = [lc, la]; }

  let vertLocal = la;
  let bestV = Infinity;
  for (const v of [la, lb, lc]) {
    const dx = localP[0] - v[0], dy = localP[1] - v[1], dz = localP[2] - v[2];
    const d = dx * dx + dy * dy + dz * dz;
    if (d < bestV) { bestV = d; vertLocal = v; }
  }

  const worldAt = (p) => mat4TransformPoint(model, p);
  return {
    type, pageKey, group, triIndex,
    t,
    point: worldP,
    tri: [worldAt(la), worldAt(lb), worldAt(lc)],
    edge: [worldAt(edgeLocal[0]), worldAt(edgeLocal[1])],
    vertex: worldAt(vertLocal),
    _invModel: invModel,
  };
}

function rayIntersectsAabb(origin, dir, min, max) {
  let tmin = 0;
  let tmax = Infinity;
  for (let a = 0; a < 3; ++a) {
    if (Math.abs(dir[a]) < 1e-12) {
      if (origin[a] < min[a] || origin[a] > max[a]) return false;
      continue;
    }
    const inv = 1 / dir[a];
    let t1 = (min[a] - origin[a]) * inv;
    let t2 = (max[a] - origin[a]) * inv;
    if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; }
    if (t1 > tmin) tmin = t1;
    if (t2 < tmax) tmax = t2;
    if (tmin > tmax) return false;
  }
  return true;
}

function testMesh(model, invModel, origin, dir, type, pageKey, mesh, best) {
  const localOrigin = mat4TransformPoint(invModel, origin);
  const localDir = vec3.normalize(mat4TransformDir(invModel, dir));
  if (mesh.bounds &&
      !rayIntersectsAabb(localOrigin, localDir, mesh.bounds[0], mesh.bounds[1])) {
    return best;
  }
  for (const [group, entry] of mesh.groups) {
    const pos = mesh.positions;
    const idx = entry.indices;
    const triCount = entry.triCount;
    for (let t = 0; t < triCount; ++t) {
      const ia = idx[t * 3] * 3, ib = idx[t * 3 + 1] * 3, ic = idx[t * 3 + 2] * 3;
      const hit = rayTriangle(localOrigin, localDir,
        pos[ia], pos[ia + 1], pos[ia + 2],
        pos[ib], pos[ib + 1], pos[ib + 2],
        pos[ic], pos[ic + 1], pos[ic + 2]);
      if (!hit) continue;
      if (hit.t >= best.t) continue;
      const localP = [
        localOrigin[0] + localDir[0] * hit.t,
        localOrigin[1] + localDir[1] * hit.t,
        localOrigin[2] + localDir[2] * hit.t,
      ];
      const cand = makeHit(model, invModel, origin, dir, type, pageKey, group, mesh, t,
        hit.t, localP);
      best = cand;
    }
  }
  return best;
}

// Returns null or a hit object (see makeHit). Originates from the camera eye.
export function pickScene(scene, camera, cssX, cssY) {
  const ray = camera.rayFromCss(cssX, cssY);
  let best = { t: Infinity };

  if (scene.model && scene.model.mesh) {
    const id = mat4Invert(new Float32Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]));
    best = testMesh(id, id, ray.origin, ray.dir, 'model', null, scene.model.mesh, best);
  }
  const sim = scene.sim;
  if (sim.stockVisible) {
    const model = sim.stockPose;
    const inv = mat4Invert(model);
    for (const [key, entry] of sim.pages) {
      if (!entry.mesh) continue;
      best = testMesh(model, inv, ray.origin, ray.dir, 'page', key, entry.mesh, best);
    }
  }
  if (!Number.isFinite(best.t)) return null;
  return best;
}

export function formatCoords(p) {
  return `X: ${p[0].toFixed(3)}    Y: ${p[1].toFixed(3)}    Z: ${p[2].toFixed(3)}`;
}
