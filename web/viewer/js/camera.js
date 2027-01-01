// Orbit camera: Z-up, right-handed, perspective 45 deg, matching the Qt viewport's
// mouse conventions (left rotate, right pan, wheel exp zoom, middle rubber-band zoom).

import {
  mat4LookAt, mat4Mul, mat4Perspective, mat4Invert, mat4TransformPoint,
  vec3, unionBounds,
} from './math.js';

const DEG = Math.PI / 180;
const FOV = 45 * DEG;
const RADIUS_MIN = 0.01;
const RADIUS_MAX = 1e7;

function outExpo(t) {
  return t >= 1 ? 1 : 1 - Math.pow(2, -10 * t);
}

function dirFromAngles(yaw, pitch) {
  const cp = Math.cos(pitch);
  return [cp * Math.cos(yaw), cp * Math.sin(yaw), Math.sin(pitch)];
}

export class OrbitCamera {
  constructor() {
    // Default: OCCT V3d_XposYnegZpos isometric (+X, -Y, +Z).
    this.yaw = -Math.PI / 4;
    this.pitch = Math.atan(1 / Math.SQRT2);
    this.target = [0, 0, 0];
    this.distance = 500;
    this.sceneRadius = 200;
    this.cssW = 1;
    this.cssH = 1;
    this.dpr = 1;
    this.anim = null;
  }

  resize(cssW, cssH, dpr) {
    this.cssW = Math.max(1, cssW);
    this.cssH = Math.max(1, cssH);
    this.dpr = dpr || 1;
  }

  eye() {
    const d = dirFromAngles(this.yaw, this.pitch);
    return [
      this.target[0] + d[0] * this.distance,
      this.target[1] + d[1] * this.distance,
      this.target[2] + d[2] * this.distance,
    ];
  }

  forward() {
    return vec3.normalize(vec3.sub(this.target, this.eye()));
  }

  view() {
    return mat4LookAt(this.eye(), this.target, [0, 0, 1]);
  }

  proj() {
    const aspect = this.cssW / this.cssH;
    const near = Math.max(0.05, Math.min(this.distance * 0.01, 50));
    const far = Math.max(this.distance * 100, this.sceneRadius * 8, 1000);
    return mat4Perspective(FOV, aspect, near, far);
  }

  viewProj() {
    return mat4Mul(this.proj(), this.view());
  }

  orbit(dx, dy) {
    const k = 0.008;
    this.yaw -= dx * k;
    this.pitch = Math.max(-Math.PI / 2, Math.min(Math.PI / 2, this.pitch + dy * k));
  }

  pan(dx, dy) {
    const eye = this.eye();
    const fwd = vec3.normalize(vec3.sub(this.target, eye));
    let right = vec3.cross(fwd, [0, 0, 1]);
    if (vec3.length(right) < 1e-6) right = [1, 0, 0];
    right = vec3.normalize(right);
    const up = vec3.normalize(vec3.cross(right, fwd));
    const worldPerPx = (2 * this.distance * Math.tan(FOV / 2)) / this.cssH;
    this.target = vec3.add(
      vec3.add(this.target, vec3.scale(right, -dx * worldPerPx)),
      vec3.scale(up, dy * worldPerPx),
    );
  }

  zoom(wheelDelta) {
    const factor = Math.exp(wheelDelta / 240);
    this.distance = Math.max(0.01, Math.min(this.distance / factor, RADIUS_MAX));
  }

  fitBounds(min, max, margin = 0.1) {
    const cx = (min[0] + max[0]) / 2;
    const cy = (min[1] + max[1]) / 2;
    const cz = (min[2] + max[2]) / 2;
    const rx = (max[0] - min[0]) / 2;
    const ry = (max[1] - min[1]) / 2;
    const rz = (max[2] - min[2]) / 2;
    const radius = Math.max(Math.sqrt(rx * rx + ry * ry + rz * rz), RADIUS_MIN);
    this.target = [cx, cy, cz];
    this.sceneRadius = radius;
    const aspect = this.cssW / this.cssH;
    const fovH = 2 * Math.atan(Math.tan(FOV / 2) * aspect);
    const eff = Math.min(FOV, fovH);
    const dist = (radius / Math.sin(eff / 2)) * (1 + margin);
    this.distance = Math.max(dist, RADIUS_MIN);
  }

  fitBoundsList(list, margin = 0.1) {
    let acc = null;
    for (const b of list) {
      if (b) acc = unionBounds(acc, b);
    }
    if (!acc) return false;
    this.fitBounds(acc[0], acc[1], margin);
    return true;
  }

  presetState(name) {
    const presets = {
      front: [0, -1, 0],
      back: [0, 1, 0],
      right: [1, 0, 0],
      left: [-1, 0, 0],
      top: [0, 0, 1],
      bottom: [0, 0, -1],
      iso: [1, -1, 1],
    };
    const dir = presets[name] || presets.iso;
    const d = vec3.normalize(dir);
    let pitch = Math.asin(Math.max(-1, Math.min(1, d[2])));
    let yaw = (Math.abs(d[0]) < 1e-9 && Math.abs(d[1]) < 1e-9)
      ? 0 : Math.atan2(d[1], d[0]);
    if (name === 'top') { pitch = Math.PI / 2; yaw = 0; }
    if (name === 'bottom') { pitch = -Math.PI / 2; yaw = 0; }
    return { yaw, pitch, target: this.target.slice(), distance: this.distance };
  }

  animateTo(state, ms = 1000) {
    const start = { yaw: this.yaw, pitch: this.pitch,
      target: this.target.slice(), distance: this.distance };
    let dyaw = state.yaw - start.yaw;
    while (dyaw > Math.PI) dyaw -= Math.PI * 2;
    while (dyaw < -Math.PI) dyaw += Math.PI * 2;
    this.anim = {
      start, end: state, dyaw,
      t0: performance.now(), ms: Math.max(1, ms),
    };
  }

  applyPreset(name) {
    this.animateTo(this.presetState(name), 1000);
  }

  zoomWindow(x, y, w, h) {
    if (w < 4 || h < 4) return;
    const ray = this.rayFromCss(x + w / 2, y + h / 2);
    const fwd = this.forward();
    const denom = vec3.dot(ray.dir, fwd);
    let newTarget = this.target.slice();
    if (Math.abs(denom) > 1e-6) {
      const t = vec3.dot(vec3.sub(this.target, ray.origin), fwd) / denom;
      if (t > 0) {
        newTarget = [
          ray.origin[0] + ray.dir[0] * t,
          ray.origin[1] + ray.dir[1] * t,
          ray.origin[2] + ray.dir[2] * t,
        ];
      }
    }
    const scale = Math.max(w / this.cssW, h / this.cssH);
    const newDist = Math.max(0.01, this.distance * scale);
    this.animateTo({
      yaw: this.yaw, pitch: this.pitch, target: newTarget, distance: newDist,
    }, 300);
  }

  tick(now = performance.now()) {
    if (!this.anim) return false;
    const A = this.anim;
    const t = Math.min(1, (now - A.t0) / A.ms);
    const e = outExpo(t);
    this.yaw = A.start.yaw + A.dyaw * e;
    this.pitch = A.start.pitch + (A.end.pitch - A.start.pitch) * e;
    this.target = [
      A.start.target[0] + (A.end.target[0] - A.start.target[0]) * e,
      A.start.target[1] + (A.end.target[1] - A.start.target[1]) * e,
      A.start.target[2] + (A.end.target[2] - A.start.target[2]) * e,
    ];
    this.distance = A.start.distance + (A.end.distance - A.start.distance) * e;
    if (t >= 1) this.anim = null;
    return this.anim !== null;
  }

  rayFromCss(cssX, cssY) {
    const ndcX = (cssX / this.cssW) * 2 - 1;
    const ndcY = 1 - (cssY / this.cssH) * 2;
    const inv = mat4Invert(this.viewProj());
    const near = mat4TransformPoint(inv, [ndcX, ndcY, -1]);
    const far = mat4TransformPoint(inv, [ndcX, ndcY, 1]);
    const eye = this.eye();
    const dir = vec3.normalize(vec3.sub(far, near));
    return { origin: eye, dir: vec3.length(dir) > 0.5 ? dir : vec3.normalize(vec3.sub(near, eye)) };
  }
}
