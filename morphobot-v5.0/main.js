// Morphobot v5.0 page: a 4-storey burning block in 3D + robot + sensors + the trained networks + the mission, at a
// fixed 60 Hz step, linked to the Ground Station control room (ops-link.js → ops/server.mjs on its own port).
import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {RoomEnvironment} from 'three/addons/environments/RoomEnvironment.js';
import {buildRobot} from './robot.js';
import {BOXES, placeVictims, raycast, SITE, STOREY, storeyOf, victimBox, victimPts} from './site.js';
import {buildSite} from './world3d.js';
import {createRobot, flying, MOT, onGround, soc, stepRobot, storeyNow} from './robotsim.js';
import {addFront, addTop, classifyAll, CLS, covIdx, createMulti, idx} from './map.js';
import {LID, scanFront, scanTop} from './sensors.js';
import {CAM, createAI} from './ai.js';
import {coverage, createMission, dropAhead, log, MIS, tickMission} from './mission.js';
import {createOpsLink} from './ops-link.js';
import {clamp, rng} from './lib.js';
import {batteryHeatW, heatAt, smokeDensity} from './fire.js';

const $ = (id) => document.getElementById(id);
const Q = new URLSearchParams(location.search);
let seed = Number.isFinite(Number(Q.get('seed'))) && Q.has('seed') ? Number(Q.get('seed')) : 1 + Math.floor(Math.random() * 999);
const DT = 1 / 60;

// ------------------------------------------------------------ renderer, scene, lights (the v3 look the nets know)
const host = $('view');
const renderer = new THREE.WebGLRenderer({antialias: true, preserveDrawingBuffer: false});
renderer.setPixelRatio(Math.min(2, devicePixelRatio));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFShadowMap;
renderer.toneMapping = THREE.NeutralToneMapping;
renderer.outputColorSpace = THREE.SRGBColorSpace;
host.appendChild(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color('#d8d1c4');
scene.fog = new THREE.Fog('#d8d1c4', 18, 60);
const pm = new THREE.PMREMGenerator(renderer);
scene.environment = pm.fromScene(new RoomEnvironment(), 0.04).texture;
scene.environmentIntensity = 0.75;
const sun = new THREE.DirectionalLight('#ffffff', 2.2);
sun.castShadow = true;
Object.assign(sun.shadow.camera, {left: -17, right: 17, top: 16, bottom: -14, near: 1, far: 80});
sun.shadow.mapSize.set(4096, 4096);
sun.shadow.bias = -0.0004;
sun.shadow.normalBias = 0.02;
sun.position.set(-8, 26, 12);
scene.add(sun, sun.target, new THREE.HemisphereLight('#ffffff', '#cfd4da', 0.5));
const camera = new THREE.PerspectiveCamera(42, 1, 0.05, 200);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.maxPolarAngle = Math.PI * 0.49;
const camBot = new THREE.PerspectiveCamera(CAM.vfov, CAM.W / CAM.H, 0.03, 40);

// ------------------------------------------------------------ helpers drawn in 3D (hidden from the networks)
const helpers = new THREE.Group();
scene.add(helpers);
const mkPts = (n, color, size) => {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(n * 3), 3));
  g.setDrawRange(0, 0);
  const p = new THREE.Points(g, new THREE.PointsMaterial({color, size, sizeAttenuation: false, depthWrite: false, transparent: true, opacity: 0.9}));
  p.frustumCulled = false;
  helpers.add(p);
  return p;
};
const ptsTop = mkPts(360, '#3b78d8', 3);
const ptsFront = mkPts(160, '#e3562a', 3.5);
const pathGeo = new THREE.BufferGeometry();
pathGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(3 * 2000), 3));
const pathLine = new THREE.Line(pathGeo, new THREE.LineBasicMaterial({color: '#2f9e63', transparent: true, opacity: 0.95, depthTest: false}));
pathLine.frustumCulled = false;
pathLine.renderOrder = 9;
helpers.add(pathLine);
const goalMark = new THREE.Mesh(new THREE.RingGeometry(0.22, 0.3, 40).rotateX(-Math.PI / 2), new THREE.MeshBasicMaterial({color: '#2f9e63', transparent: true, opacity: 0.9, depthTest: false}));
goalMark.renderOrder = 9;
helpers.add(goalMark);

// ------------------------------------------------------------ world, robot, AI
let site = null;
let VIC = [];
let VBOX = [];
const robot = buildRobot();
robot.setO2(false);
scene.add(robot.root);
const ai = createAI();
let R;
let MAP;
let S;
let rnd;
let aiOut = {gateT: 0, gateP: 0, latchedT: false, latchedP: false, est: null, fresh: false, raw: null};
let frameShot = null; // last analysed frame (ImageData)
const link = createOpsLink({onCommand: (c) => S.ops.push(c)});
let viewStorey = 'auto'; // floor shown in the cut-away and on the panel map: 'auto' follows the robot
let covCache = {t: -9, v: [0, 0, 0, 0]};
let shots = []; // camera stills of confirmed people

function newScenario(sd) {
  seed = sd;
  if (site) scene.remove(site.root);
  VIC = placeVictims(seed);
  VBOX = VIC.map(victimBox);
  site = buildSite(renderer, BOXES, SITE, VIC);
  scene.add(site.root);
  R = createRobot(SITE.start);
  MAP = createMulti(SITE);
  S = createMission(R, MAP, SITE);
  link.start(seed);
  covCache = {t: -9, v: [0, 0, 0, 0]};
  peakSmoke = 0;
  rnd = rng(seed * 31 + 7);
  ai.gateT.reset();
  ai.gateP.reset();
  aiOut = {gateT: 0, gateP: 0, latchedT: false, latchedP: false, est: null, fresh: false, raw: null};
  shots = [];
  manual = false;
  $('b-manual').classList.remove('on');
  $('report').hidden = true;
  $('log').innerHTML = '';
  logged = 0;
  $('seed').textContent = `seed ${seed} · victims: ${VIC.map((v) => v.label.toLowerCase()).join(' | ')}`.replace(/victims: .*/, 'victims hidden (G shows them)');
  history.replaceState(null, '', `?seed=${seed}${Q.has('fp32') ? '&fp32=1' : ''}${Q.has('ops') ? `&ops=${Q.get('ops')}` : ''}`);
  placeRobot();
  const cp0 = wp('camera');
  camCache = {x: cp0.x, y: cp0.y, z: cp0.z};
  camera.position.set(R.x - 6, 5, R.z + 6);
  controls.target.set(R.x, 0.4, R.z);
  reported = false;
}

// ------------------------------------------------------------ robot model placement: lowest support on R.y
const tmpE = new THREE.Euler(0, 0, 0, 'YXZ');
function placeRobot() {
  robot.pose(R, {});
  tmpE.set(R.tilt[1], R.yaw, R.tilt[0], 'YXZ');
  robot.root.rotation.copy(tmpE);
  robot.root.position.set(R.x, 0, R.z);
  robot.root.updateMatrixWorld(true);
  const low = Math.min(...robot.supports().map((s) => s.y));
  robot.root.position.y = R.y - low;
  robot.root.updateMatrixWorld(true);
}
const wp = (k) => {
  const [obj, off] = robot.anchors[k];
  return obj.localToWorld(new THREE.Vector3(...off));
};

// ------------------------------------------------------------ sensors at 10 Hz
let scanAcc = 0;
let camCache = {x: 0, y: 0.47, z: 0};
let lastTop = [];
let lastFront = [];
function sense() {
  const oT = wp('lidar').toArray();
  const oF = wp('lidarF').toArray();
  const extra = VBOX;
  const smk = (x, y, z) => smokeDensity(x, y, z, S.T);
  lastTop = scanTop(oT, R.yaw, extra, rnd, smk);
  const fr = scanFront(oF, R.yaw, extra, rnd, smk);
  lastFront = fr.pts;
  lastFrontN = fr.pts.length + fr.cross.length;
  addTop(MAP, oT[0], oT[2], lastTop, oT[1]);
  addFront(MAP, oF, fr);
  classifyAll(MAP);
}
let lastFrontN = 0;

// ------------------------------------------------------------ the camera the networks see
function camPose() {
  const cp = wp('camera');
  const fwd = new THREE.Vector3(1, 0, 0).applyQuaternion(robot.root.quaternion);
  fwd.y -= 0.12;
  fwd.normalize();
  camBot.position.copy(cp).add(fwd.clone().multiplyScalar(0.01));
  camBot.lookAt(camBot.position.clone().add(fwd));
  camBot.updateMatrixWorld();
  camBot.updateProjectionMatrix();
}
const capBuf = new Uint8Array(CAM.W * CAM.H * 4);
const flipBuf = new Uint8Array(CAM.W * CAM.H * 4);
function captureFrame() {
  camPose();
  const hide = [robot.root, helpers, ...site.markers, ...site.hideForCam];
  const saved = hide.map((o) => o.visible);
  const savedSt = site.storeys.map((g) => g.visible);
  site.showUpTo(99); // the robot's camera sees the ceilings and the floors above
  hide.forEach((o) => (o.visible = false));
  const pr = renderer.getPixelRatio();
  renderer.setScissorTest(true);
  renderer.setScissor(0, 0, CAM.W / pr, CAM.H / pr);
  renderer.setViewport(0, 0, CAM.W / pr, CAM.H / pr);
  renderer.render(scene, camBot);
  const gl = renderer.getContext();
  gl.readPixels(0, 0, CAM.W, CAM.H, gl.RGBA, gl.UNSIGNED_BYTE, capBuf);
  renderer.setScissorTest(false);
  hide.forEach((o, i) => (o.visible = saved[i]));
  site.storeys.forEach((g, i) => (g.visible = savedSt[i]));
  const row = CAM.W * 4;
  for (let y = 0; y < CAM.H; y++) flipBuf.set(capBuf.subarray((CAM.H - 1 - y) * row, (CAM.H - y) * row), y * row);
  return {pose: {p: camBot.position.clone(), q: camBot.quaternion.clone(), proj: camBot.projectionMatrix.clone(), inv: camBot.projectionMatrixInverse.clone()}};
}

// where is the person in the box? Rays from the camera through the box (centre and 4 inner points): the nearest
// return is the range (the robot's LiDAR/depth along that bearing). Returns {x, y, z, range} or null.
function locate(box, pose) {
  const [x0, y0, x1, y1] = box;
  const cx = (x0 + x1) / 2;
  const cy = (y0 + y1) / 2;
  const w = x1 - x0;
  const h = y1 - y0;
  let best = null;
  for (const [u, v] of [[cx, cy], [cx, cy - h * 0.25], [cx, cy + h * 0.2], [cx - w * 0.2, cy], [cx + w * 0.2, cy]]) {
    const ndc = new THREE.Vector3((u / CAM.W) * 2 - 1, 1 - (v / CAM.H) * 2, 0.5);
    ndc.applyMatrix4(pose.inv).applyQuaternion(pose.q).normalize();
    const hit = raycast(pose.p.toArray(), ndc.toArray(), 9, VBOX);
    if (hit && (!best || hit.t < best.t)) best = {t: hit.t, p: pose.p.clone().addScaledVector(ndc, hit.t)};
  }
  if (!best || best.t > 8.5) return null;
  return {x: best.p.x, y: best.p.y, z: best.p.z, range: best.t};
}

// MODELLED stand-ins (only when the networks are off or did not load): from the scene geometry, labelled as such
function modelled(pose) {
  // person: visible fraction of the upper-body points of each victim (frustum + line of sight), and distance
  const pm = new THREE.Matrix4().multiplyMatrices(pose.proj, new THREE.Matrix4().compose(pose.p, pose.q, new THREE.Vector3(1, 1, 1)).invert());
  let best = {p: 0, box: null};
  for (const v of VIC) {
    const pts = victimPts(v);
    let vis = 0;
    let bx = [1e9, 1e9, -1e9, -1e9];
    for (const q of pts) {
      const w = new THREE.Vector3(...q);
      const d = w.distanceTo(pose.p);
      const s = w.clone().applyMatrix4(pm);
      if (s.z > 1 || Math.abs(s.x) > 1 || Math.abs(s.y) > 1) continue;
      const dir = w.clone().sub(pose.p).normalize();
      const hit = raycast(pose.p.toArray(), dir.toArray(), d - 0.05);
      if (hit) continue;
      vis++;
      const u = ((s.x + 1) / 2) * CAM.W;
      const vv = ((1 - s.y) / 2) * CAM.H;
      bx = [Math.min(bx[0], u), Math.min(bx[1], vv), Math.max(bx[2], u), Math.max(bx[3], vv)];
      bx.d = d;
    }
    const frac = vis / pts.length;
    const p = frac > 0.15 ? clamp(0.35 + 0.65 * frac * clamp((8 - bx.d) / 4, 0, 1), 0, 0.97) : 0.05 * frac;
    if (p > best.p) best = {p, box: frac > 0.15 ? [bx[0] - 8, bx[1] - 8, bx[2] + 8, bx[3] + 8] : null};
  }
  // terrain: obstacle above the step with no gap, within 1.6 m ahead, seen by the front LiDAR
  let imp = 0.08;
  const f = [Math.cos(R.yaw), -Math.sin(R.yaw)];
  const Mr = MAP.floors[storeyNow(R)];
  for (let d = 0.4; d < 1.6; d += 0.1) {
    const i = idx(Mr, R.x + f[0] * d, R.z + f[1] * d);
    if (i >= 0 && (Mr.cls[i] === CLS.FLY || Mr.cls[i] === CLS.WALL)) imp = 0.95;
  }
  return {pImp: imp, pPerson: best.p, box: best.box, dets: best.box ? [{p: best.p, box: best.box}] : []};
}

let peakSmoke = 0;
let aiBusy = false;
let modelT = 0;
let fast = false;
async function aiStep(simT) {
  if (aiBusy || paused || fast) return;
  const nets = ai.status === 'ready' && ai.useNets;
  if (!nets && simT - modelT < 0.2) return; // modelled outputs at 5 Hz
  modelT = simT;
  await aiFrame();
}
async function aiFrame() {
  const nets = ai.status === 'ready' && ai.useNets;
  aiBusy = true;
  try {
    const {pose} = captureFrame();
    ai.smoke = smokeDensity(pose.p.x, pose.p.y, pose.p.z, S.T);
    peakSmoke = Math.max(peakSmoke, ai.smoke);
    frameShot = ai.prepare(flipBuf);
    const camAt = {x: pose.p.x, y: pose.p.y, z: pose.p.z};
    const r = nets ? await ai.run() : modelled(pose);
    const gT = ai.gateT.update(r.pImp);
    const gP = ai.gateP.update(r.pPerson);
    const est = ai.gateP.latched && r.box ? locate(r.box, pose) : null;
    aiOut = {gateT: gT, gateP: gP, latchedT: ai.gateT.latched, latchedP: ai.gateP.latched, est, fresh: true, raw: r, camAt};
    drawCam(r, est);
  } catch (e) {
    console.error(e);
  } finally {
    aiBusy = false;
  }
}

// ------------------------------------------------------------ panel drawing
const camCtx = $('cam').getContext('2d');
function drawCam(r, est) {
  if (!frameShot) return;
  camCtx.putImageData(frameShot, 0, 0);
  for (const d of r.dets || []) {
    const [x0, y0, x1, y1] = d.box;
    const fire = d.p >= 0.8;
    camCtx.setLineDash(fire ? [] : [5, 4]);
    camCtx.lineWidth = 2;
    camCtx.strokeStyle = fire ? '#e3562a' : '#ffd166';
    camCtx.strokeRect(x0, y0, x1 - x0, y1 - y0);
    camCtx.setLineDash([]);
    camCtx.fillStyle = fire ? '#e3562a' : 'rgba(0,0,0,.6)';
    const t = `person ${(d.p * 100).toFixed(0)} %${est && d === r.dets[0] ? ` · ${est.range.toFixed(1)} m` : ''}`;
    camCtx.font = '700 11px ui-monospace,monospace';
    const tw = camCtx.measureText(t).width + 8;
    camCtx.fillRect(x0, Math.max(0, y0 - 16), tw, 16);
    camCtx.fillStyle = '#fff';
    camCtx.fillText(t, x0 + 4, Math.max(12, y0 - 4));
  }
  if (ai.degrade !== 'none') {
    camCtx.fillStyle = '#e3562a';
    camCtx.fillRect(CAM.W - 92, 6, 86, 16);
    camCtx.fillStyle = '#fff';
    camCtx.fillText(`DEGRADED: ${ai.degrade}`, CAM.W - 88, 18);
  }
}
function gauge(id, raw, gated, latched) {
  const el = $(id);
  el.querySelector('i').style.width = `${clamp(gated, 0, 1) * 100}%`;
  el.querySelector('b').textContent = raw == null ? '–' : `${(raw * 100).toFixed(0)} %`;
  el.classList.toggle('fire', latched);
}

const mapCtx = $('map').getContext('2d');
const mapImg = mapCtx.createImageData(480, 360);
const COL = {[CLS.UNKNOWN]: [58, 63, 70], [CLS.FREE]: [223, 227, 232], [CLS.CROUCH]: [242, 179, 61], [CLS.FLY]: [227, 86, 42], [CLS.WALL]: [21, 24, 28], [CLS.DROP]: [96, 60, 130]};
// the floor shown: chosen, or the robot's own
const mapStorey = () => (typeof viewStorey === 'number' ? Math.min(STOREY.n - 1, viewStorey) : storeyNow(R));
function drawMap() {
  const ms = mapStorey();
  const M = MAP.floors[ms];
  $('map-floor').textContent = `floor ${ms}${ms === storeyNow(R) ? ' · robot here' : ` · robot on floor ${storeyNow(R)}`}`;
  const sx = 480 / ((SITE.x1 - SITE.x0 + 1.2) / 0.1);
  const sz = 360 / ((SITE.z1 - SITE.z0 + 1.2) / 0.1);
  const d = mapImg.data;
  for (let py = 0; py < 360; py++)
    for (let px = 0; px < 480; px++) {
      const i = Math.floor(py / sz) * M.nx + Math.floor(px / sx);
      let c = COL[M.cls[i]] ?? COL[0];
      const cv = M.cam[covIdx(M, M.x0 + (Math.floor(px / sx) + 0.5) * 0.1, M.z0 + (Math.floor(py / sz) + 0.5) * 0.1)];
      const o = (py * 480 + px) * 4;
      if (cv && M.cls[i] === CLS.FREE) c = [170, 200, 240];
      else if (cv && M.cls[i] === CLS.UNKNOWN) c = [86, 104, 132];
      d[o] = c[0];
      d[o + 1] = c[1];
      d[o + 2] = c[2];
      d[o + 3] = 255;
    }
  mapCtx.putImageData(mapImg, 0, 0);
  const X = (x) => ((x - M.x0) / 0.1) * sx;
  const Z = (z) => ((z - M.z0) / 0.1) * sz;
  // route (this floor's part)
  if (S.path && S.k < S.path.length) {
    mapCtx.lineWidth = 2.5;
    let prev = storeyNow(R) === ms ? {x: R.x, z: R.z} : null;
    for (let k = S.k; k < S.path.length; k++) {
      const p = S.path[k];
      if (p.s !== ms || !prev) {
        prev = p.s === ms ? p : null;
        continue;
      }
      mapCtx.strokeStyle = p.air ? '#3b78d8' : '#2f9e63';
      mapCtx.setLineDash(p.air ? [5, 3] : []);
      mapCtx.beginPath();
      mapCtx.moveTo(X(prev.x), Z(prev.z));
      mapCtx.lineTo(X(p.x), Z(p.z));
      mapCtx.stroke();
      prev = p;
    }
    mapCtx.setLineDash([]);
  }
  // truth (viewer only)
  if (showTruth)
    for (const v of VIC.filter((q) => q.storey === ms)) {
      mapCtx.strokeStyle = '#e3562a';
      mapCtx.setLineDash([3, 3]);
      mapCtx.beginPath();
      mapCtx.arc(X(v.x), Z(v.z), 7, 0, 7);
      mapCtx.stroke();
      mapCtx.setLineDash([]);
    }
  for (const v of S.victims.filter((q) => q.s === ms)) {
    mapCtx.fillStyle = '#2f9e63';
    mapCtx.beginPath();
    mapCtx.arc(X(v.x), Z(v.z), 6, 0, 7);
    mapCtx.fill();
    mapCtx.fillStyle = '#fff';
    mapCtx.font = '700 10px ui-monospace,monospace';
    mapCtx.fillText(v.id, X(v.x) + 8, Z(v.z) + 4);
  }
  for (const v of S.rejected.filter((q) => q.s === ms)) {
    mapCtx.strokeStyle = '#ffd166';
    mapCtx.lineWidth = 2;
    mapCtx.beginPath();
    mapCtx.moveTo(X(v.x) - 5, Z(v.z) - 5);
    mapCtx.lineTo(X(v.x) + 5, Z(v.z) + 5);
    mapCtx.moveTo(X(v.x) + 5, Z(v.z) - 5);
    mapCtx.lineTo(X(v.x) - 5, Z(v.z) + 5);
    mapCtx.stroke();
  }
  // robot
  if (storeyNow(R) !== ms) return;
  mapCtx.save();
  mapCtx.translate(X(R.x), Z(R.z));
  mapCtx.rotate(-R.yaw);
  mapCtx.fillStyle = flying(R) ? '#3b78d8' : '#e3562a';
  mapCtx.beginPath();
  mapCtx.moveTo(9, 0);
  mapCtx.lineTo(-6, -5);
  mapCtx.lineTo(-6, 5);
  mapCtx.closePath();
  mapCtx.fill();
  mapCtx.strokeStyle = '#fff';
  mapCtx.stroke();
  mapCtx.restore();
}

let logged = 0;
function drawLog() {
  const L = $('log');
  while (logged < S.events.length) {
    const e = S.events[logged++];
    const div = document.createElement('div');
    div.className = e.kind;
    div.innerHTML = `<b>${e.t.toFixed(1)} s</b>`;
    div.appendChild(document.createTextNode(e.msg));
    L.prepend(div);
  }
  if (S.events.length < logged) logged = S.events.length;
}

// 3D tags: confirmed people, the current estimate, the truth (G)
const tagHost = $('tags');
const tagEls = [];
function drawTags() {
  const items = [];
  const vis = (y) => storeyOf(y - 0.4) <= cutStorey();
  for (const v of S.victims) if (vis(v.y)) items.push({p: new THREE.Vector3(v.x, v.y + 0.7, v.z), t: `${v.id} ✓ FOUND · F${v.s}`, c: 'ok'});
  if (S.est && (S.state === 'victim' || S.state === 'confirm')) items.push({p: new THREE.Vector3(S.est.x, S.est.y + 0.9, S.est.z), t: 'PERSON? going closer', c: 'est'});
  if (showTruth) for (const v of VIC) if (v.storey <= cutStorey()) items.push({p: new THREE.Vector3(v.x, v.base + 1.15, v.z), t: `${v.id} · ${v.label}`, c: 'truth'});
  const W = host.clientWidth;
  const H = host.clientHeight;
  items.forEach((it, i) => {
    let el = tagEls[i];
    if (!el) {
      el = document.createElement('div');
      tagHost.appendChild(el);
      tagEls.push(el);
    }
    const s = it.p.clone().project(camera);
    el.className = `tag ${it.c}`;
    el.textContent = it.t;
    el.style.display = s.z < 1 && Math.abs(s.x) < 1.1 && Math.abs(s.y) < 1.1 ? 'block' : 'none';
    el.style.left = `${((s.x + 1) / 2) * W}px`;
    el.style.top = `${((1 - s.y) / 2) * H}px`;
  });
  for (let i = items.length; i < tagEls.length; i++) tagEls[i].style.display = 'none';
}

// ------------------------------------------------------------ 3D helpers update
function drawHelpers() {
  const show = showRays;
  ptsTop.visible = ptsFront.visible = show;
  if (show) {
    const a = ptsTop.geometry.attributes.position;
    let n = 0;
    for (const h of lastTop) if (h.hit) a.setXYZ(n++, h.p[0], h.p[1], h.p[2]);
    a.needsUpdate = true;
    ptsTop.geometry.setDrawRange(0, n);
    const b = ptsFront.geometry.attributes.position;
    n = 0;
    for (const h of lastFront) if (n < 160) b.setXYZ(n++, h.p[0], h.p[1], h.p[2]);
    b.needsUpdate = true;
    ptsFront.geometry.setDrawRange(0, n);
  }
  const a = pathGeo.attributes.position;
  let n = 0;
  if (S.path && S.k < S.path.length) {
    a.setXYZ(n++, R.x, R.y + 0.04, R.z);
    for (let k = S.k; k < S.path.length && n < 1999; k++) {
      const p = S.path[k];
      a.setXYZ(n++, p.x, p.s * STOREY.h + (p.air ? Math.max(S.cruise, 0.3) : 0.04), p.z);
    }
    const g = S.path[S.path.length - 1];
    goalMark.position.set(g.x, g.s * STOREY.h + (g.air ? S.cruise : 0.03), g.z);
    goalMark.visible = true;
  } else goalMark.visible = false;
  a.needsUpdate = true;
  pathGeo.setDrawRange(0, n);
}

// ------------------------------------------------------------ cameras
let view = 'follow';
function updateCamera(dt) {
  const tgt = new THREE.Vector3(R.x, R.y + 0.45, R.z);
  if (view === 'follow') {
    controls.target.lerp(tgt, 1 - Math.exp(-dt * 3));
    // from the inside of the site looking out at the robot (the fence never hides it)
    const u = new THREE.Vector3(-R.x * 0.6, 0, -R.z * 0.6 + 2);
    if (u.length() < 0.1) u.set(0, 0, 1);
    u.normalize();
    const inside = R.x > SITE.foot.x0 && R.x < SITE.foot.x1 && R.z > SITE.foot.z0 && R.z < SITE.foot.z1;
    const want = tgt.clone().addScaledVector(u, inside ? 4.2 : 6.5).add(new THREE.Vector3(0, (inside ? 3.4 : 4.5) + (flying(R) ? 1 : 0), 0));
    camera.position.lerp(want, 1 - Math.exp(-dt * 1.5));
  } else if (view === 'chase') {
    const back = new THREE.Vector3(-Math.cos(R.yaw), 0, Math.sin(R.yaw));
    const want = tgt.clone().addScaledVector(back, 2.6).add(new THREE.Vector3(0, 1.3, 0));
    camera.position.lerp(want, 1 - Math.exp(-dt * 3));
    controls.target.lerp(tgt.clone().addScaledVector(back, -2), 1 - Math.exp(-dt * 4));
  } else if (view === 'top') {
    const yb = Math.min(cutStorey(), STOREY.n - 1) * STOREY.h;
    controls.target.lerp(new THREE.Vector3(0, yb, -1), 1 - Math.exp(-dt * 3));
    camera.position.lerp(new THREE.Vector3(0.01, yb + 30, 8), 1 - Math.exp(-dt * 3));
  }
  controls.update();
}

// ------------------------------------------------------------ input
let paused = false;
let speed = 1;
let manual = false;
let showRays = true;
let showTruth = false;
let reported = false;
const keys = new Set();
const setSeg = (sel, attr, val) => document.querySelectorAll(`${sel} button`).forEach((b) => b.classList.toggle('on', b.dataset[attr] === String(val)));
const setView = (v) => {
  view = v;
  setSeg('#views', 'v', v);
};
const setSpeed = (s) => {
  speed = s;
  setSeg('#speed', 's', s);
};
const togglePause = () => {
  paused = !paused;
  $('b-pause').textContent = paused ? '▶ PLAY' : '❚❚ PAUSE';
};
const toggleManual = () => {
  manual = !manual;
  $('b-manual').classList.toggle('on', manual);
  if (!manual && !S.done) {
    S.look = 0;
    S.state = 'look';
    S.goal = null;
  }
  updateKeys();
};
function updateKeys() {
  $('keys').textContent = manual
    ? 'MANUAL · ground: W/S forward/back · A/D turn left/right · C crouch · T take off · in the air: W/S forward/back · Q/E strafe LEFT/RIGHT · A/D yaw · R/F up/down · T land'
    : `Space pause · 1-4 views (drag to orbit, wheel to zoom) · V floor shown (cut-away) · M manual drive · Y LiDAR · G show victims (viewer only) · I networks on/off · N new scenario · control room: ${link.enabled ? link.base : 'off (?ops=off)'}`;
}
$('b-pause').onclick = togglePause;
document.querySelectorAll('#speed button').forEach((b) => (b.onclick = () => setSpeed(Number(b.dataset.s))));
document.querySelectorAll('#views button').forEach((b) => (b.onclick = () => setView(b.dataset.v)));
document.querySelectorAll('#degrade button').forEach(
  (b) =>
    (b.onclick = () => {
      ai.degrade = b.dataset.d;
      setSeg('#degrade', 'd', b.dataset.d);
      log(S, `camera feed to the networks: ${b.textContent}`, b.dataset.d === 'none' ? 'info' : 'warn');
    }),
);
$('b-manual').onclick = toggleManual;
$('b-rays').onclick = () => {
  showRays = !showRays;
  $('b-rays').classList.toggle('on', showRays);
};
$('b-truth').onclick = () => {
  showTruth = !showTruth;
  $('b-truth').classList.toggle('on', showTruth);
};
$('b-ai').onclick = () => {
  ai.useNets = !ai.useNets;
  $('b-ai').textContent = `I nets: ${ai.useNets ? 'on' : 'off'}`;
  $('b-ai').classList.toggle('on', !ai.useNets);
  ai.gateT.reset();
  ai.gateP.reset();
};
$('b-new').onclick = () => newScenario(1 + Math.floor(Math.random() * 999));
const FLOOR_VIEWS = ['auto', 0, 1, 2, 3, 'all'];
const setFloorView = (v) => {
  viewStorey = v;
  setSeg('#floorview', 'f', v);
  mapT = 1;
};
document.querySelectorAll('#floorview button').forEach((b) => (b.onclick = () => setFloorView(/^\d$/.test(b.dataset.f) ? Number(b.dataset.f) : b.dataset.f)));
// cut-away: storeys above this one are hidden in the 3D view (the robot's camera always sees everything)
function cutStorey() {
  if (viewStorey === 'all') return 99;
  if (typeof viewStorey === 'number') return viewStorey;
  const F = SITE.foot;
  const inside = R.x > F.x0 && R.x < F.x1 && R.z > F.z0 && R.z < F.z1;
  return inside || flying(R) ? storeyNow(R) : 99;
}
controls.addEventListener('start', () => {
  if (view !== 'orbit') setView('orbit');
});
addEventListener('keydown', (e) => {
  if (e.target.tagName === 'INPUT') return;
  const k = e.key.toLowerCase();
  if (manual && 'wasdqerfct'.includes(k) && k.length === 1) {
    keys.add(k);
    if (!e.repeat) tapKey(k);
    e.preventDefault();
    return;
  }
  if (e.key.startsWith('Arrow') && manual) {
    keys.add(e.key);
    e.preventDefault();
    return;
  }
  if (k === ' ') (togglePause(), e.preventDefault());
  else if (k >= '1' && k <= '4') setView(['follow', 'orbit', 'top', 'chase'][Number(k) - 1]);
  else if (k === 'm') toggleManual();
  else if (k === 'y') $('b-rays').click();
  else if (k === 'g') $('b-truth').click();
  else if (k === 'i') $('b-ai').click();
  else if (k === 'n') $('b-new').click();
  else if (k === 'v') setFloorView(FLOOR_VIEWS[(FLOOR_VIEWS.indexOf(viewStorey) + 1) % FLOOR_VIEWS.length]);
});
addEventListener('keyup', (e) => {
  keys.delete(e.key.toLowerCase());
  keys.delete(e.key);
});
let landing = false;
// one-shot keys (local or from the control room): T take off / land, C crouch
function tapKey(k) {
  if (k === 't') R.goal = R.node === 'air' || R.goal === 'air' ? (R.alt < 0.02 ? 'drive' : R.goal) : 'air';
  if (k === 't' && R.node === 'air' && R.alt >= 0.02) landing = true;
  if (k === 'c' && R.node !== 'air') R.goal = R.goal === 'crouch' ? 'drive' : 'crouch';
}
const localKeys = (a, b) => keys.has(a) || (b && keys.has(b));
function manualCmd(k = localKeys) {
  const c = R.cmd;
  c.v = c.w = c.vx = c.vz = c.vy = 0;
  if (R.node === 'air') {
    const f = [Math.cos(R.yaw), -Math.sin(R.yaw)];
    const l = [-Math.sin(R.yaw), -Math.cos(R.yaw)]; // left of the heading
    const fw = (k('w', 'ArrowUp') ? 1 : 0) - (k('s', 'ArrowDown') ? 1 : 0);
    const st = (k('q') ? 1 : 0) - (k('e') ? 1 : 0);
    c.vx = 1.0 * (fw * f[0] + st * l[0]);
    c.vz = 1.0 * (fw * f[1] + st * l[1]);
    c.w = 1.2 * ((k('a', 'ArrowLeft') ? 1 : 0) - (k('d', 'ArrowRight') ? 1 : 0));
    c.vy = 0.5 * ((k('r') ? 1 : 0) - (k('f') ? 1 : 0));
    if (landing) {
      c.vy = -0.35;
      if (R.alt < 0.01) {
        R.goal = 'drive';
        landing = false;
      }
    } else if (R.alt < 0.6 && !k('f')) c.vy = Math.max(c.vy, 0.4); // climb to a safe height after take-off
  } else {
    c.v = 1.0 * ((k('w', 'ArrowUp') ? 1 : 0) - (k('s', 'ArrowDown') ? 0.6 : 0));
    c.w = 1.0 * ((k('a', 'ArrowLeft') ? 1 : 0) - (k('d', 'ArrowRight') ? 1 : 0));
  }
}

// ------------------------------------------------------------ main loop
function resize() {
  const w = host.clientWidth;
  const h = host.clientHeight;
  renderer.setSize(w, h);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
addEventListener('resize', resize);

let acc = 0;
let last = performance.now();
let uiT = 0;
let mapT = 0;
function frame(now) {
  requestAnimationFrame(frame);
  const rdt = Math.min(0.1, (now - last) / 1000);
  last = now;
  if (!paused && !fast && ai.status !== 'loading') {
    acc += rdt * speed;
    // as many fixed steps as the wall clock asks for, within a 28 ms budget per frame (the sim then runs slower
    // than real time instead of freezing the page)
    const t0 = performance.now();
    while (acc >= DT && performance.now() - t0 < 28) {
      acc -= DT;
      simStep();
    }
    if (acc > 0.5) acc = 0;
  }
  placeRobot();
  site.showUpTo(cutStorey());
  site.animate(now / 1000, S.T);
  linkTick();
  aiStep(S.T);
  updateCamera(rdt);
  drawHelpers();
  renderer.setViewport(0, 0, host.clientWidth, host.clientHeight);
  renderer.render(scene, camera);
  drawTags();
  uiT += rdt;
  mapT += rdt;
  if (uiT > 0.1) {
    uiT = 0;
    updateUI();
  }
  if (mapT > 0.4) {
    mapT = 0;
    drawMap();
  }
}

function heatNow() {
  return heatAt(R.x, R.y + 0.45, R.z, S.T);
}
// ------------------------------------------------------------ telemetry for the control room
const FRONT_N = (() => {
  let n = 0;
  for (let a = LID.frontFrom; a <= LID.frontTo; a += LID.frontStep) if (!(a > 95 && a < 150)) n++;
  return n;
})();
let pAvg = 0;
let fps = {t: 0, n: 0, v: 0};
const modeText = () => (R.node === 'air' ? (R.alt > 0.05 ? 'flying' : 'taking off') : R.to ? 'transforming' : R.node === 'crouch' ? 'crouching' : 'driving');
function alerts() {
  const a = [];
  const smk = smokeDensity(R.x, R.y + 0.45, R.z, S.T);
  if (R.crash) a.push({level: 'high', msg: 'The robot fell through a hole in the floor'});
  if (S.estop) a.push({level: 'high', msg: 'Emergency stop is on: press Resume to re-arm'});
  if (soc(R) < MIS.socReturn) a.push({level: 'high', msg: `Battery ${(soc(R) * 100).toFixed(0)} %: below the return reserve`});
  else if (soc(R) < 0.4) a.push({level: 'warn', msg: `Battery ${(soc(R) * 100).toFixed(0)} %: it heads home at ${MIS.socReturn * 100} %`});
  if (S.heat >= 0.35) a.push({level: 'high', msg: 'Hot air at the robot: it marks the area no-go and backs off'});
  else if (S.heat >= 0.15) a.push({level: 'warn', msg: `Warm air at the robot (${(S.heat * 100).toFixed(0)} %)`});
  if (smk > 0.4) a.push({level: 'warn', msg: `Thick smoke: ${Math.round((lastTop.length / 360) * 100)} % of top LiDAR beams return, camera hazy`});
  if (R.bump) a.push({level: 'warn', msg: 'Bumper pressed: an obstacle the map did not have'});
  if (S.state === 'escape') a.push({level: 'warn', msg: 'Wedged on the ground: escaping by air'});
  if (S.paused) a.push({level: 'warn', msg: 'Paused by an operator'});
  if (S.teleop) a.push({level: 'warn', msg: 'Driven by hand from the control room'});
  if (S.T > MIS.timeLimit - 120 && !S.done) a.push({level: 'warn', msg: `Mission time limit in ${Math.max(0, MIS.timeLimit - S.T).toFixed(0)} s`});
  return a;
}
function linkTick() {
  if (!link.enabled || !S) return;
  if (S.T - covCache.t > 1 || S.T < covCache.t) covCache = {t: S.T, v: MAP.floors.map((_, k) => +coverage(S, k).toFixed(3))};
  const pw = (R.power || 0) + (R.extraW || 0);
  pAvg = pAvg ? 0.995 * pAvg + 0.005 * pw : pw;
  const now = performance.now();
  if (now - fps.t > 2000) {
    fps = {t: now, n: ai.frames, v: fps.t ? ((ai.frames - fps.n) * 1000) / (now - fps.t) : 0};
  }
  const nets = ai.status === 'ready' && ai.useNets;
  link.tick({
    S,
    R,
    MM: MAP,
    T: S.T,
    seed,
    storey: storeyNow(R),
    mode: modeText(),
    soc: soc(R),
    powerW: pw,
    remainS: (Math.max(0, soc(R) - MIS.socReturn) * MOT.wh * 3600) / Math.max(20, pAvg),
    sensors: {
      top: {ok: lastTop.length > 180, ret: lastTop.length / 360},
      front: {ok: lastFrontN > FRONT_N * 0.5, ret: Math.min(1, lastFrontN / FRONT_N)},
      cam: {ok: ai.status !== 'loading', fps: nets ? fps.v : 5, nets: nets ? 'trained networks' : 'modelled stand-in'},
      imu: {ok: true},
      baro: {ok: true},
    },
    smoke: smokeDensity(R.x, R.y + 0.45, R.z, S.T),
    cov: covCache.v,
    alerts: alerts(),
    cam: $('cam'),
  });
}
function simStep() {
  const heat = heatNow();
  R.extraW = batteryHeatW(heat);
  if (manual) manualCmd();
  else {
    const cp = aiOut.camAt ?? camCache;
    const camS = storeyOf(cp.y - 0.47);
    tickMission(S, DT, {ai: aiOut, camY: cp.y - camS * STOREY.h, camS, camX: cp.x, camZ: cp.z, hfov: CAM.hfov, heat, smoke: (x, y, z) => smokeDensity(x, y, z, S.T)});
    aiOut.fresh = false;
    aiOut.est = null;
    if (S.teleop) {
      // driven from the control room: the operator's keys, dead man 0.5 s (link.teleKeys)
      while (link.taps.length) tapKey(link.taps.shift());
      const tk = link.teleKeys();
      manualCmd((a, b) => !!(tk[a] || (b && tk[b.toLowerCase()])));
    }
  }
  if (manual) S.T += DT;
  // onboard safety, whoever drives (autopilot, control room, local keys): never toward a hole the LiDAR has seen
  if (onGround(R) && R.cmd.v > 0 && dropAhead(S, 0.6)) R.cmd.v = 0;
  stepRobot(R, DT, VBOX);
  scanAcc += DT;
  if (scanAcc >= 1 / LID.hz) {
    scanAcc = 0;
    placeRobot();
    sense();
    const cp = wp('camera');
    camCache = {x: cp.x, y: cp.y, z: cp.z};
  }
  // a person confirmed: light its marker (when the confirmation matches a real victim) and keep a still
  if (S.lastConfirmed) {
    const v = S.lastConfirmed;
    S.lastConfirmed = null;
    const m = VIC.findIndex((t) => t.storey === v.s && Math.hypot(t.x - v.x, t.z - v.z) < 1.0);
    v.truth = m >= 0 ? VIC[m].id : null;
    if (m >= 0) site.victims[m].found = 1;
    if (frameShot) {
      const c = document.createElement('canvas');
      c.width = CAM.W;
      c.height = CAM.H;
      c.getContext('2d').drawImage($('cam'), 0, 0);
      shots.push({id: v.id, url: c.toDataURL('image/jpeg', 0.8)});
    }
    // victim report to the control room: ID, time, storey + position on OUR map, confidence, camera still
    link.victim({id: v.id, s: v.s, x: v.x, y: v.y, z: v.z, err: v.err, p: v.p, t: v.t, air: !!v.air, snapshot: shots.find((q) => q.id === v.id)?.url ?? null});
  }
  if (S.done && !reported && ((R.node === 'drive' && !R.to) || R.crash)) {
    reported = true;
    showReport();
  }
}

function updateUI() {
  $('ph-name').textContent = manual ? 'MANUAL DRIVE' : S.teleop ? `DRIVEN FROM THE CONTROL ROOM${link.tele.operator ? ` · ${link.tele.operator}` : ''}` : S.phase;
  $('ph-why').textContent = manual ? R.msg : `${S.why} · ${R.msg}`;
  $('st-t').textContent = `${S.T.toFixed(0)} s`;
  $('st-mode').textContent = R.node === 'air' ? (R.alt > 0.05 ? `FLY ${R.alt.toFixed(1)} m` : 'FLY') : R.to ? 'TRANSFORM' : R.node.toUpperCase();
  $('st-floor').textContent = `${storeyNow(R)} / ${STOREY.n - 1}`;
  $('st-link').textContent = !link.enabled ? 'OFF' : !link.server ? 'NO SERVER' : link.radio.ok ? `${link.radio.dbm.toFixed(0)} dBm` : 'LOST';
  $('st-link').parentElement.classList.toggle('bad', link.enabled && (!link.server || !link.radio.ok));
  $('st-smoke').textContent = `${(smokeDensity(R.x, R.y + 0.45, R.z, S.T) * 100).toFixed(0)} %`;
  $('st-heat').textContent = `${(heatNow() * 100).toFixed(0)} %`;
  $('st-bat').textContent = `${(soc(R) * 100).toFixed(0)} %`;
  $('st-found').textContent = `${S.victims.length}${showTruth ? ` / ${VIC.length}` : ''}`;
  const src = $('ai-src');
  const nets = ai.status === 'ready' && ai.useNets;
  src.textContent = nets ? 'LIVE · TRAINED NETWORKS' : ai.status === 'loading' ? 'LOADING NETWORKS…' : 'MODELLED STAND-IN';
  src.className = nets ? 'live' : 'mod';
  const r = aiOut.raw;
  gauge('g-imp', r?.pImp, aiOut.gateT, aiOut.latchedT);
  gauge('g-per', r?.pPerson, aiOut.gateP, aiOut.latchedP);
  $('ai-detail').textContent = nets
    ? `${ai.detail} · TerrainNet ${ai.ms.terrain.toFixed(0)} ms · PersonNet ${ai.ms.person.toFixed(0)} ms · ${ai.frames} frames · gate: EMA 0.35, 4 frames, hysteresis 0.10`
    : ai.status === 'loading'
      ? ai.detail
      : ai.status === 'failed'
        ? ai.detail
        : 'networks switched off (I): MODELLED stand-ins from the scene geometry drive the robot';
  drawLog();
}

function showReport() {
  const el = $('report');
  const tp = S.victims.filter((v) => v.truth);
  const fp = S.victims.filter((v) => !v.truth);
  const missed = VIC.filter((t) => !S.victims.some((v) => v.truth === t.id));
  const ev = S.evals;
  const nets = ai.status === 'ready' && ai.useNets;
  const floors = MAP.floors.map((_, k) => `<tr><td>Floor ${k}</td><td>${(coverage(S, k) * 100).toFixed(0)} % seen</td><td>${S.floorNote[k] || (S.floorDone[k] ? 'done' : 'not reached')}</td><td>${S.victims.filter((v) => v.s === k).length} found / ${VIC.filter((v) => v.storey === k).length} hidden</td></tr>`).join('');
  el.innerHTML = `<h2>MISSION REPORT · seed ${seed}${R.crash ? ' · <span class="no">ROBOT FELL THROUGH A HOLE</span>' : ''}</h2>
  <div class="note">${SITE.name} · decisions by ${nets ? '<b>the trained networks (live, in the page)</b>' : '<b>MODELLED stand-ins</b> (networks not loaded or switched off)'} · camera feed: ${ai.degrade}</div>
  <table><tr><th>PERSON</th><th>FLOOR</th><th>POSITION (x, z, height)</th><th>±</th><th>PersonNet</th><th>FOUND AT</th><th>GROUND TRUTH</th><th>CAMERA</th></tr>
  ${S.victims.map((v) => `<tr><td><b>${v.id}</b></td><td>${v.s}</td><td>${v.x.toFixed(2)}, ${v.z.toFixed(2)}, ${v.y.toFixed(2)} m</td><td>${v.err.toFixed(2)} m</td><td>${(v.p * 100).toFixed(0)} %</td><td>${v.t.toFixed(0)} s${v.air ? ' (from the air)' : ''}</td><td class="${v.truth ? 'yes' : 'no'}">${v.truth ? `✓ real (${v.truth})` : '✗ false positive'}</td><td>${(shots.find((q) => q.id === v.id) || {}).url ? `<img src="${shots.find((q) => q.id === v.id).url}">` : ''}</td></tr>`).join('')}
  </table>
  <table><tr><th>FLOOR</th><th>SEARCHED</th><th>RESULT</th><th>PEOPLE</th></tr>${floors}</table>
  <table>
  <tr><td>People found / hidden</td><td><b>${tp.length} / ${VIC.length}</b>${missed.length ? ` · missed: ${missed.map((m) => `${m.id} (${m.label.toLowerCase()})`).join(', ')}` : ''}</td></tr>
  <tr><td>False alarms</td><td>${S.rejected.length} rejected by the second look · ${fp.length} confirmed wrongly</td></tr>
  <tr><td>Fly-over decisions (TerrainNet ≥ 85 %)</td><td>${ev.filter((e) => e.ok).length} confirmed → flew · ${ev.filter((e) => !e.ok).length} not confirmed → re-routed</td></tr>
  <tr><td>Flights · façade surveys</td><td>${S.flights} · ${S.surveyed.length}</td></tr>
  <tr><td>Time · distance · energy</td><td>${S.T.toFixed(0)} s · ${R.odo.toFixed(1)} m · ${R.wh.toFixed(1)} Wh (${(soc(R) * 100).toFixed(0)} % left)</td></tr>
  <tr><td>Fire</td><td>${S.heatMarks} hot-air flags (no-go zones marked) · peak heat ${(S.heatPeak * 100).toFixed(0)} % · ${S.heatSecs.toFixed(0)} s in warm air · peak smoke at the camera ${(peakSmoke * 100).toFixed(0)} %</td></tr>
  <tr><td>Operator commands</td><td>${S.opLog.length ? S.opLog.map((o) => `${o.t.toFixed(0)} s ${o.who}: ${o.type}`).join(' · ') : 'none'}</td></tr>
  <tr><td>Frames analysed</td><td>${nets ? `${ai.frames} · TerrainNet ${ai.ms.terrain.toFixed(0)} ms, PersonNet ${ai.ms.person.toFixed(0)} ms per frame (this PC, WebAssembly)` : 'modelled'}</td></tr>
  </table>
  <div class="note">Positions: camera bearing through the detector's box + LiDAR range along it, after a second look from ${MIS.victimMin}-${MIS.victimMax} m, on the robot's own map of that floor. Ground truth is shown only here and with G: the robot never reads it.</div>
  <p><button id="r-close">close</button> <button id="r-again">run this scenario again</button> <button id="r-new">new scenario</button></p>`;
  el.hidden = false;
  $('r-close').onclick = () => (el.hidden = true);
  $('r-again').onclick = () => newScenario(seed);
  $('r-new').onclick = () => newScenario(1 + Math.floor(Math.random() * 999));
}

// ------------------------------------------------------------ go
newScenario(seed);
updateKeys();
resize();
requestAnimationFrame(frame);
ai.load({fp32: Q.has('fp32'), int8: Q.has('int8')}).then(() => {
  log(S, ai.status === 'ready' ? `networks loaded in the page: ${ai.detail}` : ai.detail, ai.status === 'ready' ? 'ai' : 'warn');
});
// automated run, independent of the screen refresh: sim steps, then one analysed camera frame every 1/aiHz s of
// sim time (the networks' real outputs drive the robot). Used by tests/run_v4.mjs and for reproducible demos.
async function fastRun(sec = 900, aiHz = 5) {
  fast = true;
  const end = S.T + sec;
  try {
    while (S.T < end && !reported) {
      for (let i = 0; i < Math.round(60 / aiHz) && !reported; i++) simStep();
      placeRobot();
      await aiFrame();
    }
  } finally {
    fast = false;
    updateUI();
    drawMap();
  }
  return summary();
}
function summary() {
  return {
    seed,
    T: +S.T.toFixed(1),
    done: S.done,
    nets: ai.status === 'ready' && ai.useNets,
    found: S.victims.map((v) => ({id: v.id, s: v.s, truth: v.truth, x: +v.x.toFixed(2), z: +v.z.toFixed(2), y: +v.y.toFixed(2), p: +v.p.toFixed(2), t: +v.t.toFixed(0), air: v.air})),
    hidden: VIC.map((v) => ({id: v.id, s: v.storey, x: v.x, z: v.z, label: v.label})),
    floors: S.floorNote,
    crash: !!R.crash,
    rejected: S.rejected.length,
    evals: S.evals.map((e) => ({ok: e.ok, p: +e.p.toFixed(2), h: +e.h.toFixed(2)})),
    wh: +R.wh.toFixed(1),
    fire: {marks: S.heatMarks, peak: +S.heatPeak.toFixed(2), secs: +S.heatSecs.toFixed(0)},
    odo: +R.odo.toFixed(1),
    frames: ai.frames,
    ms: {terrain: +ai.ms.terrain.toFixed(0), person: +ai.ms.person.toFixed(0)},
    events: S.events.filter((e) => e.kind !== 'info' || /scout|ground search|landing/.test(e.msg)).map((e) => `${e.t.toFixed(1)} ${e.msg}`),
  };
}
window.__v5 = window.__v4 = {fastRun, link, get site() {return site;}, summary, newScenario: (s) => newScenario(s), renderer, scene, sun, get R() {return R;}, get S() {return S;}, get MAP() {return MAP;}, ai, get VIC() {return VIC;}, setSpeed, get aiOut() {return aiOut;}};
