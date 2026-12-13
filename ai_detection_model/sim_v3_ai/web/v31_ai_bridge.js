// sim_v3_ai: the AI search brain (Python) drives the morphobot v3.1 simulator.
//
// Loaded by sim_v3_ai/v31_live.py next to the v3.1 page (served from source, with three small patches to page.js that
// add an "AI drives" hook; the original files are not modified). In AI mode the scripted autopilot does not run: the
// brain sets the robot's pose (x, y, heading, storey, height) and mode (drive / crouch / fly), and this script
//   * animates the v3.1 robot there, with v3.1's own joint sequence (drive <-> crouch; drive -> kneel -> flip ->
//     flat -> spin up -> air and back: the same nodes, servo rate and kneel angle as sim.js), placed on the
//     terrain by v3.1's own placer;
//   * renders the AI camera (the Gazebo design's camera: 640 x 360, 96 deg, 0.21 m ahead of the chassis centre,
//     6.8 deg down) with a second renderer on the same scene, and returns the pixels to Python;
//   * shows an "AI SEARCH" panel (decisions, survivors, the AI camera with the detector's boxes).
// Python calls window.AI.* through Playwright (page.evaluate).
import * as THREE from 'three';
import {LEGS, P} from '/v31/morph.js';

const D2R = Math.PI / 180;
const K = 90; // kneel swing (sim.js K)
const CAM = {w: 640, h: 360, hfov: 1.68, fwd: 0.21, up: 0.02, pitch: 0.1187, base: 0.3};
const approach = (v, t, rate, dt) => v + Math.max(-rate * dt, Math.min(rate * dt, t - v));
const near = (a, b, e = 0.3) => Math.abs(a - b) < e;

// v3.1 node graph (sim.js NODES) for the modes the brain uses
const NODES = {
  drive: {parent: null, pose: () => ({k: 0, r: 90})},
  crouch: {parent: 'drive', pose: (i) => ({k: LEGS[i].fx * 60, r: 90})},
  kneel: {parent: 'drive', pose: (i) => ({k: LEGS[i].fx * K, r: 90})},
  flipped: {parent: 'kneel', pose: (i) => ({k: LEGS[i].fx * K, r: 0})},
  flat: {parent: 'flipped', pose: () => ({k: 0, r: 0})},
  spun: {parent: 'flat', pose: () => ({k: 0, r: 0}), thr: true},
  air: {parent: 'spun', pose: () => ({k: 0, r: 0}), thr: true},
};
const GOAL = {drive: 'drive', crouch: 'crouch', fly: 'air'};
const chain = (n) => (n ? [...chain(NODES[n].parent), n] : []);
function nextNode(cur, goal) {
  if (cur === goal) return null;
  const a = chain(cur);
  const b = chain(goal);
  let k = 0;
  while (k < a.length && k < b.length && a[k] === b[k]) k++;
  return a.length > k ? NODES[cur].parent : b[k];
}

const st = {
  on: false,
  pose: {x: -6.8, z: 0, yaw: 0, floorY: 0, alt: 0},
  mode: 'drive',
  node: 'drive',
  queue: [], // poses to play: {x, z, yaw, floorY, alt, mode}
  qDt: 0.05,
  qT: 0,
  qDone: null,
  frames: 0,
};

let H = null; // page handles (window.SIM.__ai)
let aiR = null;
let aiCam = null;
const aiCanvas = document.createElement('canvas');

function legsStep(S, dt) {
  const goal = GOAL[st.mode];
  const to = nextNode(st.node, goal);
  const n = to ?? st.node;
  const N = NODES[n];
  S.legs.forEach((l, i) => {
    const t = N.pose(i);
    l.j1 = approach(l.j1, t.k, P.servoRate, dt);
    l.j2 = approach(l.j2, t.r, P.servoRate, dt);
    l.thr = approach(l.thr, N.thr ? P.hover : 0, 0.6, dt);
    l.spin += (l.thr / P.hover) * 2 * Math.PI * 6 * dt;
  });
  if (to) {
    const done = S.legs.every((l, i) => {
      const t = N.pose(i);
      return near(l.j1, t.k) && near(l.j2, t.r) && (N.thr ? l.thr > 0.9 * P.hover : l.thr < 0.03 || S.alt > 0);
    });
    if (done) st.node = to;
  }
  S.node = st.node;
  S.cfg = st.mode;
}

// called by the patched page instead of the scripted tick
function puppetStep(dt) {
  const S = H.S;
  // play the queued path (one pose per qDt), but only once the robot is in the pose's mode
  if (st.queue.length) {
    const want = st.queue[0].mode;
    if (want !== st.mode) st.mode = want;
    if (st.node === GOAL[st.mode]) {
      st.qT += dt;
      while (st.qT >= st.qDt && st.queue.length && st.queue[0].mode === st.mode) {
        st.qT -= st.qDt;
        st.pose = st.queue.shift();
      }
    }
    if (!st.queue.length && st.qDone) {
      const f = st.qDone;
      st.qDone = null;
      f(true);
    }
  }
  legsStep(S, dt);
  const p = st.pose;
  S.v = 0;
  S.x = p.x;
  S.bz = p.z;
  S.floorY = p.floorY;
  S.alt = p.alt > 0.02 ? p.alt : 0;
  S.jump = false;
  S.pitch = 0;
  S.holdNose = false;
  S.mT += dt;
  // v3.1's placer looks for the ground below the robot's last height: after a jump between storeys that was not
  // flown (start, reset) let it drop from just above the new floor first
  if (S.alt === 0 && Math.abs(H.root.position.y - (p.floorY + 0.45)) > 0.8) {
    S.alt = 0.01;
    H.place({});
    S.alt = 0;
  }
  H.place({});
  H.root.rotation.y = p.yaw;
  H.root.updateMatrixWorld(true);
  st.frames++;
}

function renderAI(p) {
  const S = H.S;
  if (!aiR) {
    aiR = new THREE.WebGLRenderer({canvas: aiCanvas, antialias: true, preserveDrawingBuffer: true});
    aiR.setPixelRatio(1);
    aiR.setSize(CAM.w, CAM.h, false);
    aiR.toneMapping = H.renderer.toneMapping;
    aiR.toneMappingExposure = H.renderer.toneMappingExposure;
    aiR.outputColorSpace = H.renderer.outputColorSpace;
    aiR.shadowMap.enabled = H.renderer.shadowMap.enabled;
    aiR.shadowMap.type = H.renderer.shadowMap.type;
    const vfov = 2 * Math.atan(Math.tan(CAM.hfov / 2) * (CAM.h / CAM.w));
    aiCam = new THREE.PerspectiveCamera(vfov / D2R, CAM.w / CAM.h, 0.03, 30);
  }
  // the Gazebo design's camera, from the brain's pose (chassis centre 0.30 m above the floor)
  const fx = Math.cos(p.yaw);
  const fz = -Math.sin(p.yaw);
  const y0 = p.floorY + p.alt + CAM.base;
  aiCam.position.set(p.x + CAM.fwd * fx, y0 + CAM.up, p.z + CAM.fwd * fz);
  const c = Math.cos(CAM.pitch);
  aiCam.lookAt(aiCam.position.x + fx * c, aiCam.position.y - Math.sin(CAM.pitch), aiCam.position.z + fz * c);
  aiCam.updateMatrixWorld();
  // the camera sees the building only: hide the robot itself and the page's overlays (rings, rays, scan points)
  const hidden = [];
  H.scene.traverse((o) => {
    if (o.visible && (o === H.robot.root || o.isLine || o.isPoints || o.isSprite)) hidden.push(o);
  });
  hidden.forEach((o) => (o.visible = false));
  aiR.render(H.scene, aiCam);
  hidden.forEach((o) => (o.visible = true));
  void S;
  const g = document.createElement('canvas');
  g.width = CAM.w;
  g.height = CAM.h;
  const ctx = g.getContext('2d');
  ctx.drawImage(aiCanvas, 0, 0);
  lastFrame = g;
  const d = ctx.getImageData(0, 0, CAM.w, CAM.h).data;
  const rgb = new Uint8Array(CAM.w * CAM.h * 3);
  for (let i = 0, j = 0; i < d.length; i += 4, j += 3) {
    rgb[j] = d[i];
    rgb[j + 1] = d[i + 1];
    rgb[j + 2] = d[i + 2];
  }
  let s = '';
  for (let i = 0; i < rgb.length; i += 0x8000) s += String.fromCharCode.apply(null, rgb.subarray(i, i + 0x8000));
  return btoa(s);
}

// ------------------------------------------------------------------ the AI SEARCH panel
let lastFrame = null;
const panel = document.createElement('div');
panel.style.cssText =
  'position:fixed;left:24px;top:115px;width:340px;z-index:50;background:rgba(17,20,24,.92);color:#e9edf1;' +
  "font:11px/1.45 'JetBrains Mono',monospace;padding:10px 12px;border-left:4px solid #2a78d6;pointer-events:none;letter-spacing:.02em";
const head = document.createElement('div');
head.style.cssText = 'font-weight:700;color:#7fb2ff;margin-bottom:4px';
head.innerHTML = 'MORPHOBOT v3.1 · AI SEARCH (NO SCRIPT)<br>2× AIRY LIDAR + TRAVNET + PERSONNET';
const lines = document.createElement('div');
const view = document.createElement('canvas');
view.width = 320;
view.height = 180;
view.style.cssText = 'display:block;margin-top:6px;width:320px;height:180px;background:#000';
panel.append(head, lines, view);

function setStatus(o) {
  lines.innerHTML = (o.lines || []).map((t) => `<div>${t}</div>`).join('');
  if (lastFrame) {
    const ctx = view.getContext('2d');
    ctx.drawImage(lastFrame, 0, 0, 320, 180);
    for (const b of o.boxes || []) {
      ctx.strokeStyle = b.kept ? '#3ddc84' : 'rgba(255,200,80,.8)';
      ctx.lineWidth = b.kept ? 2 : 1;
      ctx.setLineDash(b.kept ? [] : [4, 3]);
      ctx.strokeRect(b.box[0] / 2, b.box[1] / 2, (b.box[2] - b.box[0]) / 2, (b.box[3] - b.box[1]) / 2);
      ctx.fillStyle = ctx.strokeStyle;
      ctx.fillText(`${Math.round(b.score * 100)}%`, b.box[0] / 2 + 2, b.box[1] / 2 - 3);
    }
    ctx.setLineDash([]);
    ctx.fillStyle = 'rgba(0,0,0,.55)';
    ctx.fillRect(0, 0, 320, 14);
    ctx.fillStyle = '#fff';
    ctx.fillText('AI CAMERA 640x360 96° · PERSONNET', 4, 10);
  }
}

// ------------------------------------------------------------------ API for Python (Playwright)
const waitFrames = (n) =>
  new Promise((res) => {
    const f0 = st.frames;
    const chk = () => (st.frames >= f0 + n ? res() : requestAnimationFrame(chk));
    requestAnimationFrame(chk);
  });

window.AI = {
  async ready() {
    for (let k = 0; k < 600 && !(window.SIM && window.SIM.__ai); k++) await new Promise((r) => setTimeout(r, 50));
    if (!window.SIM || !window.SIM.__ai) return {ok: false, error: 'page handles missing (patch not applied?)'};
    H = window.SIM.__ai;
    return {ok: true, mT: H.S.mT};
  },
  start(pose, opts = {}) {
    // v3.1's own panels show the scripted autopilot's state, which does not run here: hidden (H), 3D scene kept
    window.SIM.set({rays: 0, view: opts.view || 'section', quality: opts.quality || 'MED', details: !!opts.details});
    st.pose = pose;
    st.mode = 'drive';
    st.node = 'drive';
    window.__MB = {puppet: true, puppetStep};
    document.body.append(panel);
    return {ok: true};
  },
  async observe(pose) {
    st.pose = pose;
    st.queue = [];
    await waitFrames(2);
    return {rgb: renderAI(pose), w: CAM.w, h: CAM.h};
  },
  move(poses, dt = 0.05) {
    st.qDt = dt;
    st.qT = 0;
    st.queue.push(...poses);
    return new Promise((res) => {
      st.qDone = res;
    });
  },
  status: (o) => setStatus(o),
  view: (v) => window.SIM.set({view: v}),
  state: () => ({node: st.node, mode: st.mode, queue: st.queue.length, frames: st.frames}),
};
