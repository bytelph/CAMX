// Main application: WebSocket client, scene message dispatch, WebGL2 rendering loop,
// camera / view cube interaction and status overlay.

import { createContext, createProgram } from './gl.js';
import { MESH_VS, MESH_FS, LINE_VS, LINE_FS } from './shaders.js';
import { Scene, COLOR } from './scene.js';
import { OrbitCamera } from './camera.js';
import { ViewCube } from './viewcube.js';
import { parseBinaryFrame, decodeMat4 } from './protocol.js';
import { vec3, mat4Identity } from './math.js';
import { createUi } from './sim.js';
import { pickScene, formatCoords } from './picking.js';

const DEG = Math.PI / 180;
const FOV_TAN_HALF = Math.tan(22.5 * DEG);

const el = (id) => document.getElementById(id);
const overlay = el('conn-overlay');
const overlayText = el('conn-text');
const connStateEl = el('conn-state');
const fpsEl = el('fps');
const countsEl = el('counts');

const app = {
  canvas: null,
  gl: null,
  scene: null,
  camera: new OrbitCamera(),
  viewCube: null,
  meshProg: null,
  lineProg: null,
  grid: null,
  axesVao: null,
  axesVbo: null,
  ws: null,
  wsConnected: false,
  reconnectMs: 500,
  reconnectTimer: null,
  userInteracted: false,
  state: { sim: null, machine: null },
  fps: { frames: 0, last: performance.now(), value: 0 },
  ui: null,
  pickMode: 'none',
  hover: null,
  selected: null,
  overlay: null,
  send(obj) {
    if (app.ws && app.ws.readyState === WebSocket.OPEN) app.ws.send(JSON.stringify(obj));
  },
  pointer: {
    mode: 'none', // none | rotate | pan | rubber
    button: -1,
    lastX: 0, lastY: 0,
    startX: 0, startY: 0,
    rubber: null,
  },
};

function showOverlay(text) {
  overlayText.textContent = text;
  overlay.classList.remove('hidden');
}

function hideOverlay() {
  overlay.classList.add('hidden');
}

// ---------------------------------------------------------------------------
// GL resources
// ---------------------------------------------------------------------------

function makeLineVao(gl, positions, dynamic = false) {
  const vao = gl.createVertexArray();
  const vbo = gl.createBuffer();
  gl.bindVertexArray(vao);
  gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
  gl.bufferData(gl.ARRAY_BUFFER, positions, dynamic ? gl.DYNAMIC_DRAW : gl.STATIC_DRAW);
  gl.enableVertexAttribArray(0);
  gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 12, 0);
  gl.bindVertexArray(null);
  return { vao, vbo };
}

function buildGrid() {
  const gl = app.gl;
  const pts = [];
  const half = 500;
  const step = 10;
  for (let v = -half; v <= half; v += step) {
    pts.push(-half, v, 0, half, v, 0);
    pts.push(v, -half, 0, v, half, 0);
  }
  app.grid = { ...makeLineVao(gl, new Float32Array(pts)), count: pts.length / 3 };
}

function buildAxes() {
  const gl = app.gl;
  app.axesVao = gl.createVertexArray();
  app.axesVbo = gl.createBuffer();
  gl.bindVertexArray(app.axesVao);
  gl.bindBuffer(gl.ARRAY_BUFFER, app.axesVbo);
  gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(18), gl.DYNAMIC_DRAW);
  gl.enableVertexAttribArray(0);
  gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 12, 0);
  gl.bindVertexArray(null);
}

function initGL() {
  app.canvas = el('viewport');
  let gl;
  try {
    gl = createContext(app.canvas);
  } catch (err) {
    showOverlay(String(err.message || err));
    throw err;
  }
  app.gl = gl;
  app.scene = new Scene(gl);
  app.meshProg = createProgram(gl, MESH_VS, MESH_FS);
  app.lineProg = createProgram(gl, LINE_VS, LINE_FS);
  app.viewCube = new ViewCube(gl);
  buildGrid();
  buildAxes();
  app.overlay = makeLineVao(gl, new Float32Array(18), true);
  gl.enable(gl.DEPTH_TEST);
  gl.depthFunc(gl.LEQUAL);
  gl.disable(gl.CULL_FACE);
}

// ---------------------------------------------------------------------------
// Rendering
// ---------------------------------------------------------------------------

function setMeshUniforms(program, viewProj, model, color, material, opacity, opts = {}) {
  const gl = app.gl;
  const u = program.u;
  const eye = app.camera.eye();
  gl.uniformMatrix4fv(u.uModel, false, model);
  gl.uniformMatrix4fv(u.uViewProj, false, viewProj);
  gl.uniform3fv(u.uColor, color);
  gl.uniform3fv(u.uHighlightColor, COLOR.highlight);
  gl.uniform1f(u.uHighlightMix, opts.highlightMix ?? 0);
  gl.uniform1f(u.uAmbient, material.ambient);
  gl.uniform1f(u.uDiffuse, material.diffuse);
  gl.uniform1f(u.uSpecular, material.specular);
  gl.uniform1f(u.uShininess, material.shininess);
  gl.uniform1f(u.uOpacity, opacity);
  gl.uniform1i(u.uUnlit, opts.unlit ? 1 : 0);
  gl.uniform1i(u.uTwoSided, 1);
  gl.uniform1i(u.uFlat, opts.flat ? 1 : 0);
  gl.uniform3fv(u.uCameraPos, eye);
}

function drawLitObject(obj, opts = {}) {
  const gl = app.gl;
  const prog = app.meshProg;
  gl.useProgram(prog.program);
  setMeshUniforms(prog, app.viewProj, obj.model, obj.color, obj.material, obj.opacity, opts);
  obj.mesh.drawTriangles(gl, opts.group || 'default', !!opts.flat, !!opts.shrink);
}

function drawLineVao(vao, count, model, color, viewProj, mode = 'lines') {
  const gl = app.gl;
  const prog = app.lineProg;
  gl.useProgram(prog.program);
  gl.uniformMatrix4fv(prog.u.uModel, false, model);
  gl.uniformMatrix4fv(prog.u.uViewProj, false, viewProj);
  gl.uniform4fv(prog.u.uColor, color);
  if (prog.u.uPointSize) gl.uniform1f(prog.u.uPointSize, 1);
  gl.bindVertexArray(vao);
  if (mode === 'edges') gl.drawElements(gl.LINES, count, gl.UNSIGNED_INT, 0);
  else gl.drawArrays(gl.LINES, 0, count);
  gl.bindVertexArray(null);
}

function drawOverlayPrimitives(positions, mode, color, pointSize = 1, depthTest = true) {
  const gl = app.gl;
  const prog = app.lineProg;
  gl.useProgram(prog.program);
  gl.uniformMatrix4fv(prog.u.uModel, false, mat4Identity());
  gl.uniformMatrix4fv(prog.u.uViewProj, false, app.viewProj);
  gl.uniform4fv(prog.u.uColor, color);
  if (prog.u.uPointSize) gl.uniform1f(prog.u.uPointSize, pointSize);
  gl.bindVertexArray(app.overlay.vao);
  gl.bindBuffer(gl.ARRAY_BUFFER, app.overlay.vbo);
  gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(positions), gl.DYNAMIC_DRAW);
  if (!depthTest) gl.disable(gl.DEPTH_TEST);
  gl.drawArrays(mode, 0, positions.length / 3);
  if (!depthTest) gl.enable(gl.DEPTH_TEST);
  gl.bindVertexArray(null);
}

function highlightMix() {
  if (app.hover && app.pickMode !== 'none') return { hit: app.hover, locked: false };
  if (app.selected) return { hit: app.selected, locked: true };
  return null;
}

function drawHighlight() {
  const active = highlightMix();
  if (!active || app.pickMode === 'none' && !active.locked) return;
  const hl = active.hit;
  const gl = app.gl;
  const cyan = [0.0, 1.0, 1.0, 1.0];
  if (app.pickMode === 'body' || active.locked && app.pickMode === 'body') {
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(-1, -1);
    const mat = { ambient: 0.3, diffuse: 0.7, specular: 0.2, shininess: 0.4 };
    if (hl.type === 'model' && app.scene.model && app.scene.model.mesh) {
      const mesh = app.scene.model.mesh;
      for (const g of mesh.groups.keys()) {
        drawLitObject({ mesh, model: mat4Identity(), color: COLOR.highlight, material: mat,
          opacity: 1.0 }, { group: g, flat: false, highlightMix: 1 });
      }
    } else if (hl.type === 'page') {
      const page = app.scene.sim.pages.get(hl.pageKey);
      if (page && page.mesh) {
        for (const g of page.mesh.groups.keys()) {
          drawLitObject({ mesh: page.mesh, model: app.scene.sim.stockPose,
            color: COLOR.highlight, material: mat, opacity: 1.0 },
            { group: g, flat: false, highlightMix: 1 });
        }
      }
    }
    gl.disable(gl.POLYGON_OFFSET_FILL);
    return;
  }
  if (app.pickMode === 'face') {
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(-1, -1);
    drawOverlayPrimitives([...hl.tri[0], ...hl.tri[1], ...hl.tri[2]], gl.TRIANGLES, cyan, 1, true);
    gl.disable(gl.POLYGON_OFFSET_FILL);
  } else if (app.pickMode === 'edge') {
    drawOverlayPrimitives([...hl.edge[0], ...hl.edge[1]], gl.LINES, cyan, 1, false);
  } else if (app.pickMode === 'point') {
    drawOverlayPrimitives([...hl.vertex], gl.POINTS, cyan, 8 * app.camera.dpr, false);
  }
}

function drawModel(viewProj) {
  const gl = app.gl;
  const model = app.scene.model;
  if (!model || !model.mesh) return;
  const mode = app.scene.config.displayMode;
  const identity = mat4Identity();
  const edgesColor = [0.12, 0.12, 0.12, 1];
  const bg = app.scene.config.background;
  const obj = { mesh: model.mesh, model: identity, color: model.color,
    material: model.material, opacity: 1.0 };
  const mesh = model.mesh;
  const drawEdges = (g) => {
    const entry = mesh.groups.get(g);
    if (entry && entry.edge) {
      drawLineVao(entry.edge.vao, entry.edge.count, identity, edgesColor, viewProj, 'edges');
    }
  };
  const groups = [...mesh.groups.keys()];
  if (mode === 0 || mode === 4) {
    // Deferred to drawModelWireframe() so wireframe edges depth-test against opaque
    // scene layers without writing depth / occluding them.
  } else if (mode === 1) {
    const fill = { ...obj, color: bg };
    gl.useProgram(app.meshProg.program);
    setMeshUniforms(app.meshProg, viewProj, identity, fill.color, obj.material, 1, { unlit: true });
    for (const g of groups) mesh.drawTriangles(gl, g, false, false);
    gl.depthFunc(gl.LEQUAL);
    for (const g of groups) drawEdges(g);
  } else if (mode === 2 || mode === 5) {
    for (const g of groups) drawLitObject(obj, { group: g, flat: false });
  } else if (mode === 3) {
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(1, 1);
    for (const g of groups) drawLitObject(obj, { group: g, flat: false });
    gl.disable(gl.POLYGON_OFFSET_FILL);
    for (const g of groups) drawEdges(g);
  } else if (mode === 6) {
    for (const g of groups) drawLitObject(obj, { group: g, flat: true });
  } else if (mode === 7) {
    for (const g of groups) drawLitObject(obj, { group: g, flat: false, shrink: true });
  }
}

function drawModelWireframe(viewProj) {
  const model = app.scene.model;
  if (!model || !model.mesh) return;
  const mode = app.scene.config.displayMode;
  if (mode !== 0 && mode !== 4) return;
  const gl = app.gl;
  const identity = mat4Identity();
  const edgesColor = [0.12, 0.12, 0.12, 1];
  gl.depthMask(false);
  for (const [g, entry] of model.mesh.groups) {
    if (entry.edge) drawLineVao(entry.edge.vao, entry.edge.count, identity, edgesColor, viewProj, 'edges');
  }
  gl.depthMask(true);
}

function collectMachineDrawables() {
  const opaque = [];
  const transparent = [];
  const m = app.scene.machine;
  for (const p of m.parts) {
    if (!p.visible || !p.mesh) continue;
    const entry = { mesh: p.mesh, model: p.model, color: p.color, material: p.material,
      opacity: p.opacity, layer: 'machine' };
    if (p.opacity < 0.999) transparent.push(entry); else opaque.push(entry);
  }
  for (const key of ['tool', 'stock', 'workpiece']) {
    const o = m[key];
    if (!o.visible || !o.mesh) continue;
    const entry = { mesh: o.mesh, model: o.pose, color: o.color, material: o.material,
      opacity: o.opacity, layer: 'machine' };
    if (o.opacity < 0.999) transparent.push(entry); else opaque.push(entry);
  }
  return { opaque, transparent };
}

function drawSimLayers() {
  const sim = app.scene.sim;
  const smooth = app.scene.config.simSmoothShading;
  if (sim.stockVisible) {
    const material = smooth
      ? { ambient: 0.22, diffuse: 0.80, specular: 0.45, shininess: 0.45 }
      : { ambient: 0.25, diffuse: 0.78, specular: 0.0, shininess: 0.2 };
    for (const entry of sim.pages.values()) {
      if (!entry.mesh) continue;
      for (const g of entry.mesh.groups.keys()) {
        const color = g === 'cut' ? COLOR.cut : COLOR.stock;
        drawLitObject({ mesh: entry.mesh, model: sim.stockPose, color, material, opacity: 1.0 },
          { group: g, flat: !smooth });
      }
    }
  }
  const world = app.scene.simToolWorld();
  if (sim.tool.visible && sim.tool.mesh && world) {
    drawLitObject({ mesh: sim.tool.mesh, model: world, color: sim.tool.color,
      material: sim.tool.material, opacity: 1.0 }, { group: 'default', flat: false });
  }
}

// Topmost layer with depth test off (matches OCCT Graphic3d_ZLayerId_Topmost).
function drawSwept() {
  const sim = app.scene.sim;
  if (!sim.swept) return;
  const gl = app.gl;
  gl.enable(gl.BLEND);
  gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  gl.disable(gl.DEPTH_TEST);
  drawLitObject({ mesh: sim.swept, model: mat4Identity(), color: COLOR.swept,
    material: { ambient: 0.35, diffuse: 0.65, specular: 0.1, shininess: 0.3 }, opacity: 0.22 },
    { group: 'default', flat: false });
  gl.enable(gl.DEPTH_TEST);
  gl.disable(gl.BLEND);
}

function drawOriginAxes(viewProj) {
  if (!app.scene.config.originVisible) return;
  const gl = app.gl;
  const eye = app.camera.eye();
  const fwd = app.camera.forward();
  const d = Math.max(1e-3, Math.abs(vec3.dot(vec3.sub([0, 0, 0], eye), fwd)));
  const worldPerPx = (2 * d * FOV_TAN_HALF) / app.camera.cssH;
  const len = 50 * worldPerPx;
  const data = new Float32Array([
    0, 0, 0, len, 0, 0,
    0, 0, 0, 0, len, 0,
    0, 0, 0, 0, 0, len,
  ]);
  gl.bindBuffer(gl.ARRAY_BUFFER, app.axesVbo);
  gl.bufferSubData(gl.ARRAY_BUFFER, 0, data);
  const identity = mat4Identity();
  const prog = app.lineProg;
  gl.useProgram(prog.program);
  gl.uniformMatrix4fv(prog.u.uModel, false, identity);
  gl.uniformMatrix4fv(prog.u.uViewProj, false, viewProj);
  gl.bindVertexArray(app.axesVao);
  gl.uniform4fv(prog.u.uColor, [0.9, 0.15, 0.15, 1]);
  gl.drawArrays(gl.LINES, 0, 2);
  gl.uniform4fv(prog.u.uColor, [0.1, 0.75, 0.2, 1]);
  gl.drawArrays(gl.LINES, 2, 2);
  gl.uniform4fv(prog.u.uColor, [0.15, 0.35, 0.95, 1]);
  gl.drawArrays(gl.LINES, 4, 2);
  gl.bindVertexArray(null);
}

function render(now) {
  const gl = app.gl;
  if (!gl) return;
  app.camera.tick(now);
  resizeCanvas();
  const dpr = app.camera.dpr;
  const w = gl.drawingBufferWidth;
  const h = gl.drawingBufferHeight;
  gl.viewport(0, 0, w, h);
  gl.disable(gl.SCISSOR_TEST);
  gl.enable(gl.DEPTH_TEST);
  gl.depthMask(true);
  gl.disable(gl.BLEND);

  const bg = app.scene.config.background;
  gl.clearColor(bg[0], bg[1], bg[2], 1);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

  const viewProj = app.camera.viewProj();
  app.viewProj = viewProj;

  if (app.scene.config.gridVisible) {
    drawLineVao(app.grid.vao, app.grid.count, mat4Identity(), [0.62, 0.62, 0.62, 1], viewProj);
  }

  drawModel(viewProj);

  const { opaque, transparent } = collectMachineDrawables();
  for (const obj of opaque) drawLitObject(obj, { group: 'default', flat: false });

  drawSimLayers();

  if (transparent.length) {
    const eye = app.camera.eye();
    const withDist = transparent.map((obj) => {
      const c = obj.mesh.bounds
        ? [(obj.mesh.bounds[0][0] + obj.mesh.bounds[1][0]) / 2,
           (obj.mesh.bounds[0][1] + obj.mesh.bounds[1][1]) / 2,
           (obj.mesh.bounds[0][2] + obj.mesh.bounds[1][2]) / 2]
        : [0, 0, 0];
      const p = [obj.model[12] + c[0], obj.model[13] + c[1], obj.model[14] + c[2]];
      return { obj, dist: vec3.length(vec3.sub(p, eye)) };
    });
    withDist.sort((a, b) => b.dist - a.dist);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    gl.depthMask(false);
    for (const { obj } of withDist) drawLitObject(obj, { group: 'default', flat: false });
    gl.depthMask(true);
    gl.disable(gl.BLEND);
  }

  drawModelWireframe(viewProj);
  drawSwept();
  drawHighlight();
  drawOriginAxes(viewProj);

  // View cube (own scissor viewport, top-right).
  const dir = vec3.normalize(vec3.sub(app.camera.eye(), app.camera.target));
  app.viewCube.draw(dir, w, h, dpr);
  gl.viewport(0, 0, w, h);

  // Stats
  app.fps.frames++;
  if (now - app.fps.last >= 500) {
    app.fps.value = (app.fps.frames * 1000) / (now - app.fps.last);
    app.fps.frames = 0;
    app.fps.last = now;
    updateStatus();
  }
  requestAnimationFrame(render);
}

let lastCanvasW = 0;
let lastCanvasH = 0;
function resizeCanvas() {
  const canvas = app.canvas;
  const rect = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  const cssW = Math.max(1, rect.width);
  const cssH = Math.max(1, rect.height);
  const w = Math.max(1, Math.round(cssW * dpr));
  const h = Math.max(1, Math.round(cssH * dpr));
  if (canvas.width !== w || canvas.height !== h) {
    canvas.width = w;
    canvas.height = h;
  }
  if (cssW !== lastCanvasW || cssH !== lastCanvasH || app.camera.dpr !== dpr) {
    lastCanvasW = cssW;
    lastCanvasH = cssH;
  }
  app.camera.resize(cssW, cssH, dpr);
}

function updateStatus() {
  const visibleMeshes = [];
  const m = app.scene.machine;
  for (const p of m.parts) if (p.visible && p.mesh) visibleMeshes.push(p.mesh);
  for (const key of ['tool', 'stock', 'workpiece']) {
    const o = m[key];
    if (o.visible && o.mesh) visibleMeshes.push(o.mesh);
  }
  if (app.scene.model && app.scene.model.mesh) visibleMeshes.push(app.scene.model.mesh);
  if (app.scene.config.gridVisible) visibleMeshes.push(app.grid);
  if (app.scene.sim.stockVisible) {
    for (const p of app.scene.sim.pages.values()) if (p.mesh) visibleMeshes.push(p.mesh);
  }
  if (app.scene.sim.tool.visible && app.scene.sim.tool.mesh) visibleMeshes.push(app.scene.sim.tool.mesh);
  if (app.scene.sim.swept) visibleMeshes.push(app.scene.sim.swept);
  let tris = 0;
  let objects = 0;
  for (const mesh of visibleMeshes) {
    if (mesh === app.grid) continue;
    ++objects;
    for (const g of mesh.groups.values()) tris += g.triCount;
  }
  fpsEl.textContent = `${app.fps.value.toFixed(0)} FPS`;
  countsEl.textContent = `对象 ${objects} · 三角面 ${tris}`;
}

// ---------------------------------------------------------------------------
// WebSocket + messages
// ---------------------------------------------------------------------------

function connect() {
  if (app.ws && (app.ws.readyState === WebSocket.OPEN || app.ws.readyState === WebSocket.CONNECTING)) {
    return;
  }
  const proto = location.protocol === 'https:' ? 'wss' : 'ws';
  const ws = new WebSocket(`${proto}://${location.host}/ws`);
  ws.binaryType = 'arraybuffer';
  app.ws = ws;
  ws.onopen = () => {
    app.wsConnected = true;
    app.reconnectMs = 500;
    connStateEl.textContent = '已连接';
    hideOverlay();
  };
  ws.onmessage = (ev) => {
    try {
      if (typeof ev.data === 'string') {
        handleMessage(JSON.parse(ev.data), null);
      } else {
        const { json, blobs } = parseBinaryFrame(ev.data);
        handleMessage(json, blobs);
      }
    } catch (err) {
      console.error('消息处理失败', err);
    }
  };
  ws.onclose = () => {
    app.wsConnected = false;
    connStateEl.textContent = '已断开';
    showOverlay('与 CAMX 的连接已断开\n正在重连…');
    scheduleReconnect();
  };
  ws.onerror = () => {
    try { ws.close(); } catch (e) { /* ignore */ }
  };
}

function scheduleReconnect() {
  if (app.reconnectTimer) return;
  const delay = app.reconnectMs;
  app.reconnectMs = Math.min(5000, app.reconnectMs * 2);
  app.reconnectTimer = setTimeout(() => {
    app.reconnectTimer = null;
    connect();
  }, delay);
}

function resetScene() {
  app.scene.clearMachine();
  app.scene.clearSim();
  app.scene.clearModel();
  app.state.sim = null;
  app.state.machine = null;
  app.userInteracted = false;
  app.hover = null;
  app.selected = null;
  const coordsEl = document.getElementById('coords');
  if (coordsEl) coordsEl.textContent = '';
}

function handleMessage(msg, blobs) {
  const t = msg.t;
  switch (t) {
    case 'hello':
      resetScene();
      break;
    case 'view.config': {
      const cfg = app.scene.config;
      if (Array.isArray(msg.background)) cfg.background = msg.background;
      if (typeof msg.displayMode === 'number') cfg.displayMode = msg.displayMode;
      cfg.isMeshModel = !!msg.isMeshModel;
      cfg.gridVisible = !!msg.gridVisible;
      cfg.originVisible = !!msg.originVisible;
      cfg.simSmoothShading = !!msg.simSmoothShading;
      cfg.previewMode = !!msg.previewMode;
      if (cfg.previewMode) cfg.background = [1, 1, 1];
      if (app.ui) app.ui.updateViewConfig(cfg);
      break;
    }
    case 'machine.parts.set':
      app.scene.setMachineParts(msg, blobs);
      updateStatus();
      break;
    case 'machine.parts.transforms':
      app.scene.setMachineTransforms(msg, blobs);
      autoFitIfNeeded();
      break;
    case 'machine.parts.visible':
      app.scene.setMachineVisibility(msg.visible || []);
      break;
    case 'machine.clear':
      app.scene.clearMachine();
      break;
    case 'machine.tool.mesh':
      app.scene._setMachineMesh('tool', msg, blobs);
      break;
    case 'machine.tool.pose':
      app.scene.machine.tool.pose = decodeMat4(blobs, msg.m ?? 0);
      break;
    case 'machine.tool.visible':
      app.scene.machine.tool.visible = !!msg.on;
      break;
    case 'machine.stock.mesh':
      app.scene._setMachineMesh('stock', msg, blobs);
      break;
    case 'machine.stock.pose':
      app.scene.machine.stock.pose = decodeMat4(blobs, msg.m ?? 0);
      break;
    case 'machine.stock.visible':
      app.scene.machine.stock.visible = !!msg.on;
      break;
    case 'machine.workpiece.mesh':
      app.scene._setMachineMesh('workpiece', msg, blobs);
      break;
    case 'machine.workpiece.pose':
      app.scene.machine.workpiece.pose = decodeMat4(blobs, msg.m ?? 0);
      break;
    case 'machine.workpiece.visible':
      app.scene.machine.workpiece.visible = !!msg.on;
      break;
    case 'machine.state':
      app.state.machine = msg;
      if (app.ui) app.ui.updateMachineState(msg);
      break;
    case 'sim.state':
      app.state.sim = msg;
      if (app.ui) app.ui.updateSimState(msg);
      break;
    case 'sim.smooth':
      app.scene.config.simSmoothShading = !!msg.on;
      break;
    case 'sim.clear':
      app.scene.clearSim();
      break;
    case 'sim.stockRef':
      app.scene.sim.stockRef = msg.mesh === null ? null : true;
      break;
    case 'sim.pages.set':
      app.scene.setSimPages(msg, blobs);
      if (msg.fit || !app.userInteracted) {
        const b = app.scene.collectSimPageBounds();
        if (b) app.camera.fitBounds(b[0], b[1], 0.1);
      }
      updateStatus();
      break;
    case 'sim.pages.upsert':
      app.scene.upsertSimPages(msg, blobs);
      break;
    case 'sim.pages.remove':
      app.scene.removeSimPages(msg.keys || []);
      break;
    case 'sim.tool.mesh':
      app.scene.setSimToolMesh(msg, blobs);
      break;
    case 'sim.tool.pose':
      app.scene.sim.tool.localPose = decodeMat4(blobs, msg.m ?? 0);
      break;
    case 'sim.tool.visible':
      app.scene.sim.tool.visible = !!msg.on;
      break;
    case 'sim.swept.set':
      app.scene.setSimSweptMesh(msg, blobs);
      break;
    case 'sim.swept.clear':
      app.scene.clearSimSwept();
      break;
    case 'sim.stock.pose':
      app.scene.setSimStockPose(decodeMat4(blobs, msg.m ?? 0));
      break;
    case 'sim.stock.visible':
      app.scene.sim.stockVisible = !!msg.on;
      break;
    case 'model.set':
      app.scene.setModel(msg, blobs);
      if (app.scene.model) {
        const b = app.scene.collectBounds();
        if (b) app.camera.fitBounds(b[0], b[1], 0.1);
      }
      updateStatus();
      break;
    case 'model.clear':
      app.scene.clearModel();
      break;
    case 'error':
      console.warn('服务端错误:', msg.message);
      break;
    default:
      break;
  }
}

function autoFitIfNeeded() {
  if (app.userInteracted) return;
  const bounds = app.scene.collectBounds();
  if (!bounds) return;
  app.camera.fitBounds(bounds[0], bounds[1], 0.1);
}

// ---------------------------------------------------------------------------
// Pointer / wheel input
// ---------------------------------------------------------------------------

function canvasCssPos(ev) {
  const rect = app.canvas.getBoundingClientRect();
  return { x: ev.clientX - rect.left, y: ev.clientY - rect.top, w: rect.width, h: rect.height };
}

function cameraDir() {
  return vec3.normalize(vec3.sub(app.camera.eye(), app.camera.target));
}

function updateHover(cssX, cssY, cssW, cssH, inside) {
  const coordsEl = document.getElementById('coords');
  if (!inside) {
    app.hover = null;
    app.viewCube.hoverFace = -1;
    if (coordsEl) coordsEl.textContent = '';
    return;
  }
  if (app.pointer.mode !== 'none') return;
  const cubeHit = app.viewCube.hitTest(cssX, cssY, cssW, cssH, cameraDir());
  app.viewCube.hoverFace = cubeHit ? cubeHit.face : -1;
  if (cubeHit) {
    app.hover = null;
    if (coordsEl) coordsEl.textContent = '';
    return;
  }
  const hit = pickScene(app.scene, app.camera, cssX, cssY);
  app.hover = hit;
  if (coordsEl) coordsEl.textContent = hit ? formatCoords(hit.point) : '';
}

function bindInput() {
  const canvas = app.canvas;
  canvas.addEventListener('contextmenu', (ev) => ev.preventDefault());

  canvas.addEventListener('mousedown', (ev) => {
    const p = canvasCssPos(ev);
    if (ev.button === 0) {
      const hit = app.viewCube.hitTest(p.x, p.y, p.w, p.h, cameraDir());
      if (hit) {
        app.camera.applyPreset(hit.name);
        app.userInteracted = true;
        ev.preventDefault();
        return;
      }
    }
    if (ev.button === 0) app.pointer.mode = 'rotate';
    else if (ev.button === 2) app.pointer.mode = 'pan';
    else if (ev.button === 1) app.pointer.mode = 'rubber';
    else return;
    app.pointer.button = ev.button;
    app.pointer.lastX = p.x;
    app.pointer.lastY = p.y;
    app.pointer.startX = p.x;
    app.pointer.startY = p.y;
    app.pointer.dragging = false;
    if (app.pointer.mode === 'rubber') {
      app.pointer.rubber = { x: p.x, y: p.y, w: 0, h: 0, visible: true };
    }
    app.userInteracted = true;
    ev.preventDefault();
  });

  window.addEventListener('mousemove', (ev) => {
    const p = canvasCssPos(ev);
    const inside = ev.target === canvas;
    if (app.pointer.mode === 'none') {
      updateHover(p.x, p.y, p.w, p.h, inside);
      return;
    }
    const dx = p.x - app.pointer.lastX;
    const dy = p.y - app.pointer.lastY;
    app.pointer.lastX = p.x;
    app.pointer.lastY = p.y;
    if (app.pointer.mode === 'rotate') {
      if (!app.pointer.dragging) {
        const manhattan = Math.abs(p.x - app.pointer.startX) + Math.abs(p.y - app.pointer.startY);
        if (app.pickMode === 'none' || manhattan >= 4) app.pointer.dragging = true;
      }
      if (app.pointer.dragging) app.camera.orbit(dx, dy);
    } else if (app.pointer.mode === 'pan') {
      app.camera.pan(dx, dy);
    } else if (app.pointer.mode === 'rubber' && app.pointer.rubber) {
      const r = app.pointer.rubber;
      r.x = Math.min(app.pointer.startX, p.x);
      r.y = Math.min(app.pointer.startY, p.y);
      r.w = Math.abs(p.x - app.pointer.startX);
      r.h = Math.abs(p.y - app.pointer.startY);
    }
  });

  window.addEventListener('mouseup', (ev) => {
    if (app.pointer.mode === 'none') return;
    if (ev.button !== app.pointer.button) return;
    const wasRotate = app.pointer.mode === 'rotate';
    const wasDragging = app.pointer.dragging;
    if (app.pointer.mode === 'rubber' && app.pointer.rubber) {
      const r = app.pointer.rubber;
      if (r.w >= 4 && r.h >= 4) app.camera.zoomWindow(r.x, r.y, r.w, r.h);
    }
    app.pointer.mode = 'none';
    app.pointer.button = -1;
    app.pointer.rubber = null;
    app.pointer.dragging = false;
    if (wasRotate && !wasDragging && app.pickMode !== 'none' && ev.target === app.canvas) {
      const p = canvasCssPos(ev);
      app.selected = pickScene(app.scene, app.camera, p.x, p.y);
      updateHover(p.x, p.y, p.w, p.h, true);
    } else if (wasRotate && !wasDragging && app.pickMode === 'none') {
      app.selected = null;
    }
  });

  canvas.addEventListener('mouseleave', () => {
    updateHover(0, 0, 1, 1, false);
  });

  canvas.addEventListener('wheel', (ev) => {
    app.userInteracted = true;
    app.camera.zoom(-ev.deltaY);
    ev.preventDefault();
  }, { passive: false });
}

function main() {
  try {
    initGL();
  } catch (err) {
    console.error(err);
    return;
  }
  bindInput();
  app.ui = createUi(app);
  showOverlay('正在连接 CAMX…');
  connect();
  requestAnimationFrame(render);
}

// Expose for later tasks / debugging.
window.__camxViewer = app;

main();
