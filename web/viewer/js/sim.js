// DOM overlay controls: display mode / grid / origin / fit, simulation timeline panel,
// machine toggles panel. All state comes from the server; edits send JSON commands.

const $ = (id) => document.getElementById(id);

function fmtSec(s) {
  if (typeof s !== 'number' || !Number.isFinite(s)) return '--';
  const v = Math.max(0, s);
  if (v >= 60) return `${Math.floor(v / 60)}分${(v % 60).toFixed(0)}秒`;
  return `${v.toFixed(1)}秒`;
}

export function createUi(app) {
  const send = (obj) => app.send(obj);

  const displayMode = $('display-mode');
  const pickMode = $('pick-mode');
  const gridToggle = $('grid-toggle');
  const originToggle = $('origin-toggle');
  const fitBtn = $('fit-btn');

  const simStatus = $('sim-status');
  const simProgress = $('sim-progress');
  const timeline = $('timeline');
  const playBtn = $('play-btn');
  const speed = $('speed');
  const simStep = $('sim-step');
  const simTime = $('sim-time');
  const simTool = $('sim-tool');
  const simStock = $('sim-stock');
  const simSwept = $('sim-swept');
  const simSmooth = $('sim-smooth');
  const modeTag = $('mode-tag');

  const machineName = $('machine-name');
  const machineInfo = $('machine-info');
  const machineStatus = $('machine-status');
  const mEnclosure = $('machine-enclosure');
  const mTool = $('machine-tool');
  const mStock = $('machine-stock');
  const mWorkpiece = $('machine-workpiece');
  const mDoor = $('machine-door');

  displayMode.addEventListener('change', () => {
    send({ cmd: 'view.setDisplayMode', mode: parseInt(displayMode.value, 10) });
  });
  gridToggle.addEventListener('change', () => {
    send({ cmd: 'view.setGridVisible', on: gridToggle.checked });
  });
  originToggle.addEventListener('change', () => {
    send({ cmd: 'view.setOriginVisible', on: originToggle.checked });
  });
  fitBtn.addEventListener('click', () => {
    const b = app.scene.collectBounds();
    if (b) app.camera.fitBounds(b[0], b[1], 0.1);
    app.userInteracted = true;
  });

  // Pick mode is browser-local (wired in picking task).
  if (pickMode) pickMode.addEventListener('change', () => {
    app.pickMode = pickMode.value;
    app.selected = null;
    app.hover = null;
  });

  playBtn.addEventListener('click', () => send({ cmd: 'sim.toggleTimeline' }));

  let scrubbing = false;
  timeline.addEventListener('input', () => {
    scrubbing = true;
    const step = parseInt(timeline.value, 10) || 0;
    const total = parseInt(timeline.max, 10) || 0;
    simStep.textContent = `${step} / ${total}`;
  });
  const finishScrub = () => {
    if (!scrubbing) return;
    scrubbing = false;
    send({ cmd: 'sim.seek', step: parseInt(timeline.value, 10) || 0 });
  };
  timeline.addEventListener('change', finishScrub);
  timeline.addEventListener('pointerup', finishScrub);
  timeline.addEventListener('pointercancel', finishScrub);

  speed.addEventListener('change', () => {
    send({ cmd: 'sim.setSpeed', speed: parseFloat(speed.value) });
  });

  simTool.addEventListener('change', () => send({ cmd: 'sim.setShowTool', on: simTool.checked }));
  simStock.addEventListener('change', () => send({ cmd: 'sim.setStockVisible', on: simStock.checked }));
  simSwept.addEventListener('change', () => send({ cmd: 'sim.setSweptVolume', on: simSwept.checked }));
  simSmooth.addEventListener('change', () => send({ cmd: 'sim.setSmoothShading', on: simSmooth.checked }));

  mEnclosure.addEventListener('change', () => send({ cmd: 'machine.setShowEnclosure', on: mEnclosure.checked }));
  mTool.addEventListener('change', () => send({ cmd: 'machine.setShowTool', on: mTool.checked }));
  mStock.addEventListener('change', () => send({ cmd: 'machine.setShowStock', on: mStock.checked }));
  mWorkpiece.addEventListener('change', () => send({ cmd: 'machine.setShowWorkpiece', on: mWorkpiece.checked }));
  mDoor.addEventListener('click', () => {
    const cur = app.state.machine ? !!app.state.machine.doorOpen : false;
    send({ cmd: 'machine.setDoorOpen', on: !cur });
  });

  function updateViewConfig(cfg) {
    displayMode.value = String(cfg.displayMode ?? 2);
    for (const opt of displayMode.options) {
      const isShape = opt.dataset.kind === 'shape';
      opt.disabled = cfg.isMeshModel ? isShape : !isShape;
    }
    gridToggle.checked = !!cfg.gridVisible;
    originToggle.checked = !!cfg.originVisible;
    simSmooth.checked = !!cfg.simSmoothShading;
  }

  function updateSimState(msg) {
    simStatus.textContent = msg.status || (msg.running ? '运行中…' : '就绪');
    const p = Math.max(0, Math.min(1, Number(msg.progress) || 0));
    simProgress.style.width = `${(p * 100).toFixed(1)}%`;

    const total = msg.totalSteps | 0;
    const step = msg.displayStep | 0;
    timeline.max = String(Math.max(0, total));
    if (!scrubbing) timeline.value = String(Math.max(0, Math.min(total, step)));
    timeline.disabled = !msg.scrubEnabled;
    playBtn.disabled = !msg.scrubEnabled;
    playBtn.textContent = msg.timelinePlaying ? '⏸ 暂停' : '▶ 播放';
    simStep.textContent = `${step} / ${total}`;

    let time = '';
    if (msg.running || msg.elapsedSeconds > 0) time += `用时 ${fmtSec(msg.elapsedSeconds)}`;
    if (msg.running && msg.remainingSeconds >= 0) time += ` · 剩余 ${fmtSec(msg.remainingSeconds)}`;
    simTime.textContent = time;

    simTool.checked = !!msg.showTool;
    simStock.checked = msg.stockVisible !== false;
    simSwept.checked = !!msg.showSweptVolume;

    const sp = Number(msg.playbackSpeed);
    if (Number.isFinite(sp)) speed.value = String(sp);

    modeTag.textContent = app.scene.config.simSmoothShading ? '光滑' : '哑光';
  }

  function updateMachineState(msg) {
    machineName.textContent = msg.machineName ? `机床 · ${msg.machineName}` : '机床';
    machineInfo.textContent = msg.machineInfo || '';
    machineStatus.textContent = msg.status || '';
    mEnclosure.checked = msg.showEnclosure !== false;
    mTool.checked = msg.showTool !== false;
    mStock.checked = msg.showStock !== false;
    mWorkpiece.checked = msg.showWorkpiece !== false;
    mDoor.textContent = msg.doorOpen ? '关门' : '开门';
    mDoor.dataset.open = msg.doorOpen ? '1' : '0';
    if (msg.machineVisible) modeTag.textContent = '机床';
  }

  return { updateViewConfig, updateSimState, updateMachineState };
}
