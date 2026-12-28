// Scene storage + GPU resource lifecycle. Coordinates/matrices are column-major (mm).

import { GpuMesh } from './mesh.js';
import { mat4Identity, mat4Mul, unionBounds, transformBounds } from './math.js';
import { decodeMesh, decodeMat4, decodeMat4List } from './protocol.js';

export const COLOR = {
  bg: [0.95294, 0.95294, 0.95294],
  stock: [0x0A / 255, 0xAE / 255, 0xEE / 255],
  cut: [0x7C / 255, 0x3A / 255, 0xED / 255],
  tool: [0.95, 0.55, 0.12],
  swept: [0xFF / 255, 0xD4 / 255, 0x00],
  machineStock: [0.04, 0.68, 0.93],
  workpiece: [0.98, 0.72, 0.12],
  highlight: [0.0, 1.0, 1.0],
};

export const DEFAULT_MATERIAL = {
  ambient: 0.22, diffuse: 0.80, specular: 0.45, shininess: 0.45,
};

export class Scene {
  constructor(gl) {
    this.gl = gl;
    this.config = {
      background: COLOR.bg.slice(),
      displayMode: 2,
      isMeshModel: false,
      gridVisible: false,
      originVisible: true,
      simSmoothShading: false,
      previewMode: false,
    };
    this.model = null; // { mesh, displayMode }
    this.machine = {
      parts: [],
      tool: { mesh: null, pose: mat4Identity(), visible: true,
        color: COLOR.tool, opacity: 1.0, material: { ...DEFAULT_MATERIAL } },
      stock: { mesh: null, pose: mat4Identity(), visible: true,
        color: COLOR.machineStock, opacity: 0.75, material: { ...DEFAULT_MATERIAL } },
      workpiece: { mesh: null, pose: mat4Identity(), visible: true,
        color: COLOR.workpiece, opacity: 0.65, material: { ...DEFAULT_MATERIAL } },
    };
    this.sim = {
      pages: new Map(),
      stockRef: null,
      tool: { mesh: null, localPose: null, visible: true,
        color: COLOR.tool, opacity: 1.0, material: { ...DEFAULT_MATERIAL } },
      swept: null,
      stockPose: mat4Identity(),
      stockVisible: true,
    };
  }

  disposeMesh(mesh) {
    if (mesh && mesh.dispose) mesh.dispose();
  }

  clearMachine() {
    for (const p of this.machine.parts) this.disposeMesh(p.mesh);
    this.machine.parts = [];
    for (const key of ['tool', 'stock', 'workpiece']) {
      this.disposeMesh(this.machine[key].mesh);
      this.machine[key].mesh = null;
      this.machine[key].pose = mat4Identity();
      this.machine[key].visible = true;
    }
  }

  setMachineParts(json, blobs) {
    for (const p of this.machine.parts) this.disposeMesh(p.mesh);
    const parts = [];
    for (const p of json.parts || []) {
      let mesh = null;
      const desc = decodeMesh(json, blobs, p.mesh);
      if (desc && desc.positions.length > 0) {
        mesh = new GpuMesh(this.gl, { ...desc, groups: { default: desc.groups.default || new Uint32Array() } });
      }
      parts.push({
        id: p.id,
        mesh,
        color: p.color || [0.7, 0.7, 0.7],
        opacity: 1.0 - (p.transparency || 0),
        material: {
          ambient: p.ambient ?? 0.22,
          diffuse: p.diffuse ?? 0.80,
          specular: p.specular ?? 0.45,
          shininess: p.shininess ?? 0.45,
        },
        visible: p.visible !== false,
        model: mat4Identity(),
      });
    }
    this.machine.parts = parts;
  }

  setMachineTransforms(json, blobs) {
    const count = json.count ?? 0;
    const mats = decodeMat4List(blobs, json.m ?? 0, count);
    for (let i = 0; i < this.machine.parts.length && i < mats.length; ++i) {
      this.machine.parts[i].model = mats[i];
    }
  }

  setMachineVisibility(visible) {
    for (let i = 0; i < this.machine.parts.length && i < visible.length; ++i) {
      this.machine.parts[i].visible = !!visible[i];
    }
  }

  _setMachineMesh(kind, json, blobs) {
    const obj = this.machine[kind];
    this.disposeMesh(obj.mesh);
    const desc = decodeMesh(json, blobs, 0);
    obj.mesh = desc && desc.positions.length > 0
      ? new GpuMesh(this.gl, { ...desc, groups: { default: desc.groups.default || new Uint32Array() } })
      : null;
  }

  clearSim() {
    for (const entry of this.sim.pages.values()) this.disposeMesh(entry.mesh);
    this.sim.pages.clear();
    this.sim.stockRef = null;
    this.disposeMesh(this.sim.tool.mesh);
    this.sim.tool.mesh = null;
    this.sim.tool.localPose = null;
    // Qt clearSimulation 保留刀具可见性偏好。
    this.disposeMesh(this.sim.swept);
    this.sim.swept = null;
    this.sim.stockPose = mat4Identity();
    this.sim.stockVisible = true;
  }

  _pageKey(key) {
    return `${key[0]},${key[1]},${key[2]}`;
  }

  _makeSimPage(key, desc) {
    if (!desc || desc.positions.length === 0) return null;
    const groups = {};
    for (const name of Object.keys(desc.groups || {})) {
      if (desc.groups[name] && desc.groups[name].length > 0) groups[name] = desc.groups[name];
    }
    if (!Object.keys(groups).length) return null;
    const mesh = new GpuMesh(this.gl, { positions: desc.positions, groups, bounds: desc.bounds });
    return { key, mesh };
  }

  setSimPages(msg, blobs) {
    for (const entry of this.sim.pages.values()) this.disposeMesh(entry.mesh);
    this.sim.pages.clear();
    for (const p of msg.pages || []) {
      const desc = decodeMesh(msg, blobs, p.mesh);
      const page = this._makeSimPage(p.key, desc);
      if (page) this.sim.pages.set(this._pageKey(p.key), page);
    }
  }

  upsertSimPages(msg, blobs) {
    for (const p of msg.pages || []) {
      const k = this._pageKey(p.key);
      const old = this.sim.pages.get(k);
      if (old) {
        this.disposeMesh(old.mesh);
        this.sim.pages.delete(k);
      }
      const desc = decodeMesh(msg, blobs, p.mesh);
      const page = this._makeSimPage(p.key, desc);
      if (page) this.sim.pages.set(k, page);
    }
  }

  removeSimPages(keys) {
    for (const key of keys || []) {
      const k = this._pageKey(key);
      const old = this.sim.pages.get(k);
      if (old) {
        this.disposeMesh(old.mesh);
        this.sim.pages.delete(k);
      }
    }
  }

  _makeSingleMesh(desc) {
    if (!desc || desc.positions.length === 0) return null;
    const groups = {};
    for (const name of Object.keys(desc.groups || {})) {
      if (desc.groups[name] && desc.groups[name].length > 0) groups[name] = desc.groups[name];
    }
    if (!Object.keys(groups).length) return null;
    return new GpuMesh(this.gl, { positions: desc.positions, groups, bounds: desc.bounds });
  }

  setSimToolMesh(msg, blobs) {
    const desc = decodeMesh(msg, blobs, 0);
    this.disposeMesh(this.sim.tool.mesh);
    this.sim.tool.mesh = this._makeSingleMesh(desc);
  }

  setSimSweptMesh(msg, blobs) {
    const desc = decodeMesh(msg, blobs, 0);
    this.disposeMesh(this.sim.swept);
    this.sim.swept = this._makeSingleMesh(desc);
  }

  clearSimSwept() {
    this.disposeMesh(this.sim.swept);
    this.sim.swept = null;
  }

  simToolWorld() {
    const t = this.sim.tool;
    if (!t.localPose) return null;
    return mat4Mul(this.sim.stockPose, t.localPose);
  }

  setSimStockPose(m) {
    this.sim.stockPose = m;
  }

  clearModel() {
    this.disposeMesh(this.model && this.model.mesh);
    this.model = null;
  }

  setModel(msg, blobs) {
    this.clearModel();
    const desc = decodeMesh(msg, blobs, 0);
    if (!desc || desc.positions.length === 0) return;
    const groups = {};
    for (const name of Object.keys(desc.groups || {})) {
      if (desc.groups[name] && desc.groups[name].length > 0) groups[name] = desc.groups[name];
    }
    if (!Object.keys(groups).length) return;
    const mesh = new GpuMesh(this.gl, { positions: desc.positions, groups, bounds: desc.bounds },
      { withEdges: true });
    this.model = {
      mesh,
      color: [0.75, 0.77, 0.82],
      material: { ambient: 0.22, diffuse: 0.80, specular: 0.45, shininess: 0.45 },
    };
  }

  // Union bounds of all currently visible scene layers (used by the Fit button).
  collectBounds() {
    let acc = null;
    const addMesh = (mesh, model) => {
      if (!mesh || !mesh.bounds) return;
      const b = model ? transformBounds(model, mesh.bounds[0], mesh.bounds[1]) : mesh.bounds;
      acc = unionBounds(acc, b);
    };
    if (this.model && this.model.mesh) addMesh(this.model.mesh, null);
    for (const p of this.machine.parts) {
      if (p.visible && p.mesh) addMesh(p.mesh, p.model);
    }
    for (const key of ['tool', 'stock', 'workpiece']) {
      const o = this.machine[key];
      if (o.visible && o.mesh) addMesh(o.mesh, o.pose);
    }
    for (const entry of this.sim.pages.values()) {
      if (this.sim.stockVisible && entry.mesh) addMesh(entry.mesh, this.sim.stockPose);
    }
    const tool = this.sim.tool;
    const toolWorld = this.simToolWorld();
    if (tool.visible && tool.mesh && toolWorld) addMesh(tool.mesh, toolWorld);
    if (this.sim.swept) addMesh(this.sim.swept, null);
    return acc;
  }

  // Bounds of simulation stock pages only (used by sim.pages.set fit:true).
  collectSimPageBounds() {
    let acc = null;
    for (const entry of this.sim.pages.values()) {
      if (!entry.mesh || !entry.mesh.bounds) continue;
      const b = transformBounds(this.sim.stockPose, entry.mesh.bounds[0], entry.mesh.bounds[1]);
      acc = unionBounds(acc, b);
    }
    return acc;
  }
}
