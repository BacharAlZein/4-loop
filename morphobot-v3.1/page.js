// v3.1 page (v3.0 + the realism layer): the rescue simulation. Stage + collapsed building, the two LiDARs (rays, point clouds, map, side
// profile), the camera networks (onboard view with detections), the decision layer, legs & servos, telemetry.
// The sim steps the joints; the page poses the geometry, puts the body on the ground, scans, decides.
import * as THREE from 'three';
import {RoomEnvironment} from 'three/addons/environments/RoomEnvironment.js';
import {clamp, D2R, H as HT, LEGS, MODES, P, STATES} from './morph.js';
import {buildRobot} from './robot.js';
import {createPlacer} from './place.js';
import {clampSpeed, nextStop, SPEED_STOPS, subSteps} from './speed.js';
import {baro, battery, createBattery, createOdometry, floorOf, gnss, imu, odometry, positionSource} from './sensors.js';
import {createSim, setMode, setRealism} from './sim.js';
import {createCore, TICK} from './core.js';
import {runBatch} from './batch.js';
import {ellipse} from './ekf.js';
import {newSeed, REAL} from './realism.js';
import {insarag} from './report.js';
import {buildWorld} from './world.js';
import {BOXES, BUILD, FLOOR, RULES, rng, SCN, testbayAt, VICTIMS, victimPts} from './building.js';
import {O2} from './oxygen.js';
import {batteryHeatW, camVisibility, heatAt, lidarNoise, smokeDensity} from './fire.js';
import {insideDepth, setSolids} from './terrain.js';
import {createDecisionFilter, createProfile, createScanner, decide, LIDAR_HZ, measure, models, personConfidence, remember, sweep} from './perception.js';
import {stairsFilled, windowFit} from './explore.js';
import {cast} from './terrain.js';
import {FIRE} from './fire.js';

const W = 1600;
const H = 900;
const C = {bg: '#eef0f3', ink: '#1d2126', mute: '#8a9099', line: '#dde1e6', faint: '#c9ced5', panel: 'rgba(255,255,255,.94)', or: '#e3562a', top: '#2a72d6', front: '#0f9a8c', ok: '#1f8a4c'};
const smooth = (x) => {
  const u = clamp(x, 0, 1);
  return u * u * (3 - 2 * u);
};
const wrap = (d) => ((((d + 180) % 360) + 360) % 360) - 180;

const CSS = `
html,body{background:${C.bg};overflow:hidden;margin:0}
#app{position:absolute!important;left:0;top:0;width:${W}px;height:${H}px;transform-origin:0 0;font-family:Inter,system-ui,sans-serif;color:${C.ink};-webkit-font-smoothing:antialiased;font-variant-numeric:tabular-nums}
#gl{position:absolute;left:0;top:0;width:${W}px;height:${H}px;touch-action:none;cursor:grab}
#gl.drag{cursor:grabbing}
.ui{position:absolute;inset:0;pointer-events:none}
.mo{font-family:'JetBrains Mono',ui-monospace,monospace}
.cp{position:absolute;background:${C.panel};border:1px solid ${C.line};border-radius:8px;box-shadow:0 2px 12px rgba(30,40,60,.06)}
.ph{position:absolute;display:flex;align-items:center;gap:9px;font:700 10.5px 'JetBrains Mono',monospace;letter-spacing:1.8px}
.ph i{display:block;width:3px;height:13px;background:${C.or}}
.sm{font:500 9.5px 'JetBrains Mono',monospace;letter-spacing:1.3px;color:${C.mute};text-transform:uppercase;white-space:nowrap}
.bt{position:absolute;height:26px;padding:0 10px;display:flex;align-items:center;justify-content:center;border:1px solid ${C.faint};border-radius:5px;background:#fff;font:700 10px 'JetBrains Mono',monospace;letter-spacing:1.1px;color:${C.ink};white-space:nowrap;pointer-events:auto;cursor:pointer;user-select:none}
.bt:hover{border-color:${C.ink}}
.bt.on{background:${C.ink};color:#fff;border-color:${C.ink}}
.bt kbd{font:600 8.5px 'JetBrains Mono',monospace;color:${C.mute};margin-right:6px}
.bt.on kbd{color:#aab}
.md{position:absolute;left:36px;width:276px;height:26px;border-radius:6px;display:flex;align-items:center;gap:10px;padding:0 10px;box-sizing:border-box;pointer-events:auto;cursor:pointer;border:1px solid transparent}
.md:hover{border-color:${C.faint}}
.md kbd{display:inline-flex;align-items:center;justify-content:center;width:20px;height:20px;border-radius:4px;border:1px solid ${C.faint};font:700 10px 'JetBrains Mono',monospace;color:${C.ink};background:#fff}
.md b{font:700 11px 'JetBrains Mono',monospace;letter-spacing:1.2px}
.md span{margin-left:auto;font:500 8.6px 'JetBrains Mono',monospace;letter-spacing:.6px;color:${C.mute}}
.md.on{background:${C.or};color:#fff}
.md.on span{color:#ffe0d6}
.md.on kbd{border-color:#fff;color:${C.or}}
.st{position:absolute;left:36px;width:276px;height:21px;display:flex;align-items:center;gap:8px;padding:0 10px;box-sizing:border-box;font:700 9.2px 'JetBrains Mono',monospace;letter-spacing:.9px;color:${C.mute};border-radius:5px}
.st b{display:inline-block;width:16px;font-weight:500;color:${C.faint}}
.st{white-space:nowrap}
.st span{display:none;margin-left:auto;font:500 8.2px 'JetBrains Mono',monospace;letter-spacing:.3px;color:#aeb4bd}
.st.on span{display:block}
.st.on{background:${C.ink};color:#fff}
.st.done{color:${C.ink}}
.rd{position:absolute;display:flex;justify-content:space-between;align-items:baseline;font:600 12px 'JetBrains Mono',monospace}
.rd span{font:500 9.5px 'JetBrains Mono',monospace;letter-spacing:1.2px;color:${C.mute}}
.rule{position:absolute;left:1292px;width:268px;height:24px;display:grid;grid-template-columns:1fr 70px 58px;white-space:nowrap;align-items:center;font:600 11px 'JetBrains Mono',monospace;border-bottom:1px solid #eef0f2}
.rule span{font:500 9px 'JetBrains Mono',monospace;letter-spacing:.9px;color:${C.mute}}
.rule i{font-style:normal;text-align:right;font:700 9px 'JetBrains Mono',monospace;letter-spacing:.8px}
.tb{position:absolute;display:grid;grid-template-columns:34px 40px 40px 1fr 1fr;font:600 11px 'JetBrains Mono',monospace;align-items:center}
.tb.h{font:500 8.8px 'JetBrains Mono',monospace;letter-spacing:1.2px;color:${C.mute}}
.tb div:nth-child(n+4){text-align:right}
.bar{position:absolute;height:8px;background:#edf0f3;border-radius:4px;overflow:hidden}
.bar i{display:block;height:100%;background:${C.ink};border-radius:4px}
.call{position:absolute;white-space:nowrap;background:rgba(255,255,255,.93);padding:4px 7px;border-radius:4px;border:1px solid ${C.line}}
.call b{display:flex;align-items:center;gap:6px;font:700 10px 'JetBrains Mono',monospace;letter-spacing:1px;color:${C.ink}}
.call b i{display:block;width:6px;height:6px;background:${C.or}}
.call span{display:block;font:500 8.6px 'JetBrains Mono',monospace;letter-spacing:.5px;color:${C.mute};margin-top:2px}
.tag{position:absolute;white-space:nowrap;transform:translate(-50%,-100%);padding:3px 7px;border-radius:4px;background:${C.ink};color:#fff;font:700 9.5px 'JetBrains Mono',monospace;letter-spacing:1px}
.tag span{font-weight:500;color:#c3c8cf;margin-left:6px}
.pip{position:absolute;border-radius:6px;border:1px solid ${C.ink};box-shadow:0 4px 18px rgba(20,25,35,.18);overflow:hidden}
.toast{position:absolute;left:50%;transform:translateX(-50%);top:150px;padding:9px 16px;border-radius:6px;background:${C.or};color:#fff;font:700 12px 'JetBrains Mono',monospace;letter-spacing:1.4px;text-align:center;line-height:1.55;box-shadow:0 6px 20px rgba(227,86,42,.25)}
.ui{transition:opacity .45s}
.ui.off{opacity:0}
.ui.off *{pointer-events:none!important}
.tr{position:absolute;left:1292px;width:268px;height:16px;display:grid;grid-template-columns:1fr 64px 64px;align-items:center;font:600 9.6px 'JetBrains Mono',monospace;border-radius:3px;padding:0 5px;box-sizing:border-box;color:${C.mute}}
.tr span{white-space:nowrap;overflow:hidden;letter-spacing:.3px}
.tr b{text-align:right;font-weight:600}
.tr i{font-style:normal;text-align:right;font-weight:700;letter-spacing:.6px}
.tr.on{background:#eef0f3;color:${C.ink}}
.tr.act{background:${C.ink};color:#fff}
.tr.act i{color:#ffb79e}
.sn{position:absolute;height:38px;display:flex;flex-direction:column;justify-content:center;gap:3px;padding:0 10px;box-sizing:border-box;border-left:3px solid ${C.line};pointer-events:auto;cursor:pointer}
.sn:hover{border-left-color:${C.ink}}
.sn.live{border-left-color:${C.or}}
.sn span{font:700 8.4px 'JetBrains Mono',monospace;letter-spacing:1.1px;color:${C.mute};white-space:nowrap}
.sn b{font:600 10.4px 'JetBrains Mono',monospace;color:${C.ink};white-space:nowrap}
.hint{position:absolute;right:24px;bottom:20px;padding:7px 12px;border-radius:6px;background:rgba(29,33,38,.85);color:#fff;font:700 10px 'JetBrains Mono',monospace;letter-spacing:1.4px;cursor:pointer;transition:opacity .4s;z-index:5}
.toast span{display:block;font-weight:500;font-size:10.5px;letter-spacing:.8px;color:#ffe7df}
`;
const el = (h) => {
  const d = document.createElement('div');
  d.innerHTML = h.trim();
  return d.firstElementChild;
};

const VIEWS = {
  hero: {tx: 0.15, ty: 0.3, tz: 0, az: -36, el: 20, d: 4.8},
  side: {tx: 0.5, ty: 0.35, tz: 0, az: 0, el: 7, d: 5.0},
  front: {tx: 0, ty: 0.3, tz: 0, az: 90, el: 10, d: 2.6},
  top: {tx: 0.5, ty: 0, tz: 0, az: 0, el: 80, d: 4.6},
  arm: {az: 55, el: 22, d: 1.3, follow: 'motor'},
  wide: {fixed: true, x: 0.6, y: 6.3, z: 0, az: -20, el: 6, d: 36},
  section: {fixed: true, followX: true, floorRel: true, x: 0, y: 1.5, z: 0, az: 0, el: 4, d: 17},
  climb: {tx: 0.2, ty: 0.35, tz: 0, az: -24, el: 10, d: 4.6, followY: true},
  focus: {az: 40, el: 24, d: 0.95, follow: 'gnss'},
};
const VIEW_KEYS = ['hero', 'side', 'front', 'top', 'arm', 'wide', 'section', 'climb'];
// the auto director: which view tells each mission phase best (used while the visitor is hands-off)
const DIRECTOR = ['hero', 'hero', 'wide', 'side', 'climb', 'section', 'section', 'hero'];
const LABELS = [
  ['lidar', 'TOP LIDAR · HORIZONTAL', 'T-mini Plus · walls + map', 1],
  ['lidarF', 'FRONT LIDAR · VERTICAL', 'T-mini Plus · floor + overhead', 1],
  ['camera', 'CAMERA → JETSON NANO', 'MobileNetV2 + person det.', 1],
  ['wheel', 'WHEEL · SPINS ON A BEARING', 'printed · Ø400 · 3 spokes', 2],
  ['motor', 'MAD 5010 EEE 370KV', 'Ø56 × 32.7 mm · 162 g', 2],
  ['servoB', 'ROLL SERVO · 45 kg', 'J2 · wheel ⇄ thruster 90°', 2],
  ['servoA', 'HIP PITCH SERVO · 45 kg', 'J1 · crouch + kneel swing', 2],
  ['enc', 'N20 ENCODER MOTOR', 'drives the rim · odometry', 3],
  ['arm', 'MAIN ARM', 'CF-PLA · L 235 mm (CAD)', 3],
  ['gnss', 'HGLRC M100-5883', 'GNSS + compass → EKF', 2],
  ['jetson', 'JETSON NANO', 'camera networks', 3],
  ['pi', 'RASPBERRY PI 5', 'ROS 2 · decision layer', 3],
  ['battery', '6S LIPO 22.2 V', '≈155×48×50 mm', 4],
  ['feet', 'LANDING FEET ×4', 'kneel pads · 220 mm', 4],
  ['prop', '14″ 3-BLADE PROP', 'Ø356 · inside the shroud', 4],
  ['fc', 'FLIGHT CONTROLLER', 'IMU + barometer · EKF', 3],
  ['pico', 'RASPBERRY PI PICO', 'servo + N20 driver', 4],
  ['esc', 'ESC ×4', 'MAD 5010 drivers', 4],
];
// example ENU origin at the building entrance (report eq. 10-11 project it back to lat / lon)
const ORIGIN = {lat: 33.8886, lon: 35.4955, x: SCN.door};
const R_EARTH = 6378137;

export function run() {
  const style = document.createElement('style');
  style.textContent = CSS;
  document.head.appendChild(style);
  const app = document.getElementById('app');
  const canvas = document.createElement('canvas');
  canvas.id = 'gl';
  app.appendChild(canvas);

  // ------------------------------------------------------------ stage
  const renderer = new THREE.WebGLRenderer({canvas, antialias: true, preserveDrawingBuffer: true});
  renderer.toneMapping = THREE.NeutralToneMapping;
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  const scene = new THREE.Scene();
  const studioBg = new THREE.Color(C.bg);
  const studioFog = new THREE.Fog(C.bg, 9, 20);
  const skyBg = (() => {
    const c = document.createElement('canvas');
    c.width = 4;
    c.height = 256;
    const g = c.getContext('2d');
    const gr = g.createLinearGradient(0, 0, 0, 256);
    gr.addColorStop(0, '#b9c6d3');
    gr.addColorStop(0.55, '#d9d6cf');
    gr.addColorStop(1, '#e6dccb');
    g.fillStyle = gr;
    g.fillRect(0, 0, 4, 256);
    const t = new THREE.CanvasTexture(c);
    t.colorSpace = THREE.SRGBColorSpace;
    return t;
  })();
  const hazeFog = new THREE.Fog('#d8d1c4', 14, 46);
  scene.background = studioBg;
  scene.fog = studioFog;
  const pm = new THREE.PMREMGenerator(renderer);
  scene.environment = pm.fromScene(new RoomEnvironment(), 0.04).texture;
  scene.environmentIntensity = 0.75;
  const camera = new THREE.PerspectiveCamera(30, W / H, 0.02, 60);
  const sun = new THREE.DirectionalLight('#ffffff', 2.2);
  sun.castShadow = true;
  Object.assign(sun.shadow.camera, {left: -3.6, right: 3.6, top: 3.6, bottom: -3.6, near: 0.5, far: 24});
  sun.shadow.mapSize.set(2048, 2048);
  sun.shadow.radius = 4;
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.01;
  scene.add(sun, sun.target, new THREE.HemisphereLight('#ffffff', '#cfd4da', 0.5));
  const ground = new THREE.Mesh(new THREE.PlaneGeometry(80, 80), new THREE.MeshStandardMaterial({color: '#e2e5e9', roughness: 0.95}));
  ground.rotation.x = -Math.PI / 2;
  ground.position.y = -0.021;
  ground.receiveShadow = true;
  scene.add(ground);
  const grid = new THREE.GridHelper(40, 80, '#cdd2d8', '#d8dce1');
  grid.position.y = -0.02;
  scene.add(grid);
  const world = buildWorld(renderer);
  scene.add(world.root, world.testbay);
  let inWorld = false; // rescue scenario shown (else the empty test bay)
  let lastSolids = null;
  let tbX = 0.4; // where the test-bay block strip starts (manual crawl)
  let speed = 1; // sim sub-steps per frame
  const robot = buildRobot();
  scene.add(robot.root);
  const S = createSim();
  // v3.1: ?seed=123 picks the seed, ?realism=0 starts in the ideal world (N toggles, G draws a new seed)
  {
    const q = new URLSearchParams(location.search);
    const sd = Number(q.get('seed'));
    setRealism(S, {on: q.get('realism') !== '0', seed: Number.isFinite(sd) && q.has('seed') ? sd : S.realism.seed});
  }

  // ------------------------------------------------------------ LiDAR in 3D: rays (fan) + returns (points)
  const N = 360;
  const mkScan = (color) => {
    const pts = new THREE.BufferGeometry();
    pts.setAttribute('position', new THREE.BufferAttribute(new Float32Array(N * 3), 3));
    pts.setAttribute('color', new THREE.BufferAttribute(new Float32Array(N * 3), 3));
    const points = new THREE.Points(pts, new THREE.PointsMaterial({size: 4, sizeAttenuation: false, vertexColors: true, depthWrite: false, transparent: true}));
    const fanG = new THREE.BufferGeometry();
    fanG.setAttribute('position', new THREE.BufferAttribute(new Float32Array(N * 6), 3));
    const fan = new THREE.LineSegments(fanG, new THREE.LineBasicMaterial({color, transparent: true, opacity: 0.16, depthWrite: false}));
    const sweepG = new THREE.BufferGeometry();
    sweepG.setAttribute('position', new THREE.BufferAttribute(new Float32Array(6), 3));
    const sweep = new THREE.Line(sweepG, new THREE.LineBasicMaterial({color, transparent: true, opacity: 0.9}));
    points.frustumCulled = fan.frustumCulled = sweep.frustumCulled = false;
    points.renderOrder = fan.renderOrder = sweep.renderOrder = 5;
    scene.add(points, fan, sweep);
    return {points, fan, sweep, color: new THREE.Color(color)};
  };
  const vizTop = mkScan(C.top);
  const vizFront = mkScan(C.front);
  const orC = new THREE.Color(C.or);
  const blueC = new THREE.Color('#5b8fe0');
  const greyC = new THREE.Color('#9aa3ad');

  // ------------------------------------------------------------ onboard camera (picture-in-picture)
  const PIP = {x: 970, y: 556, w: 288, h: 162};
  const camBot = new THREE.PerspectiveCamera(64, PIP.w / PIP.h, 0.03, 30);

  // ------------------------------------------------------------ console
  const ui = el(`<div class="ui"></div>`);
  app.appendChild(ui);
  const add = (h) => {
    const n = el(h);
    ui.appendChild(n);
    return n;
  };
  const panel = (x, y, w, h, title, note = '') => {
    add(`<div class="cp" style="left:${x}px;top:${y}px;width:${w}px;height:${h}px"></div>`);
    add(`<div class="ph" style="left:${x + 16}px;top:${y + 15}px"><i></i>${title}</div>`);
    if (note) add(`<div class="sm" style="position:absolute;right:${W - x - w + 16}px;top:${y + 17}px">${note}</div>`);
  };
  add(`<div style="position:absolute;left:0;top:0;width:12px;height:96px;background:${C.or}"></div>`);
  add(`<div class="sm" style="position:absolute;left:34px;top:22px;letter-spacing:2.4px">BAU · ECE · FINAL YEAR PROJECT II</div>`);
  add(`<div style="position:absolute;left:33px;top:38px;font-size:30px;font-weight:700;letter-spacing:-.5px;line-height:1">Multi-Modal Morphobot <span style="color:${C.or};font-weight:400">/</span> Rescue Simulation v3.1</div>`);
  add(`<div class="mo" style="position:absolute;left:34px;top:76px;font-size:11px;letter-spacing:2px;color:#5d646d">DRIVE · CROUCH · CRAWL · FLY UP · WHEELIE SCOUT · 2 × LIDAR · MOBILENETV2 · PERSON DETECTOR</div>`);
  add(`<div class="sm" style="position:absolute;right:24px;top:14px;padding:5px 8px;border-radius:5px;background:rgba(238,240,243,.9);text-align:right;line-height:1.7">SCENARIO: ${SCN.name}<br>STAIRS COLLAPSED · GAS FIRE ON FLOOR 3 · 3 SURVIVORS<br><span style="color:${C.or}">⚠ LAYOUT ASSUMED · AI OUTPUTS MODELLED · [A] = ASSUMED VALUE</span></div>`);
  const qualEl = add(`<div class="sm" style="position:absolute;right:24px;top:82px">QUALITY HIGH · AUTO</div>`);
  // v3.1 item 8: radio link to the base station in the street, and the store-and-forward queue
  const linkEl = add(`<div id="link" class="mo" style="position:absolute;right:24px;top:116px;padding:2px 7px;border-radius:4px;font-size:9px;font-weight:700;letter-spacing:1px;color:#fff;background:${C.ink}">--</div>`);
  const realEl = add(`<div id="realism" class="mo" style="position:absolute;right:24px;top:96px;padding:2px 7px;border-radius:4px;font-size:9px;font-weight:700;letter-spacing:1px;color:#fff;background:${C.ink}">--</div>`);
  const status = add(`<div class="mo" style="position:absolute;left:50%;transform:translateX(-50%);top:112px;padding:6px 14px;border-radius:5px;background:${C.ink};color:#fff;font-size:11px;font-weight:700;letter-spacing:1.6px;white-space:nowrap">READY</div>`);
  const toast = add(`<div class="toast" style="opacity:0">VICTIM LOCATED<span>--</span></div>`);

  // modes
  const modeKeys = Object.keys(MODES);
  panel(24, 112, 300, 40 + modeKeys.length * 28, 'MODES', 'CLICK OR KEY');
  const modeRows = {};
  modeKeys.forEach((k, i) => {
    const m = MODES[k];
    const r = add(`<div class="md" style="top:${140 + i * 28}px"><kbd>${m.key}</kbd><b>${m.label}</b><span>${m.note}</span></div>`);
    r.addEventListener('click', () => {
      touch();
      setMode(S, k);
    });
    modeRows[k] = r;
  });
  // mission
  const my = 112 + 40 + modeKeys.length * 28 + 10;
  panel(24, my, 300, 46 + STATES.length * 22, 'RESCUE MISSION', 'STATE · RPi 5');
  const stRows = STATES.map(([s, n], i) => add(`<div class="st" style="top:${my + 38 + i * 22}px"><b>${String(i + 1).padStart(2, '0')}</b>${s}<span>${n}</span></div>`));
  // AI models
  const ay = my + 46 + STATES.length * 22 + 10;
  panel(24, ay, 300, 150, 'AI MODELS', 'JETSON NANO');
  const aiBlock = (y, name, gate, note) => {
    add(`<div class="sm" style="position:absolute;left:40px;top:${y}px;color:${C.ink};font-weight:700">${name}</div>`);
    const val = add(`<div class="mo" style="position:absolute;right:${W - 308}px;top:${y - 4}px;font-size:15px;font-weight:700">--</div>`);
    const bar = add(`<div class="bar" style="left:40px;top:${y + 18}px;width:268px;height:8px"><i style="width:0%"></i></div>`);
    add(`<div style="position:absolute;left:${40 + 268 * gate}px;top:${y + 14}px;width:2px;height:16px;background:${C.or}"></div>`);
    const nt = add(`<div class="sm" style="position:absolute;left:40px;top:${y + 31}px;font-size:8.6px">${note}</div>`);
    return {val, bar, nt};
  };
  const aiImp = aiBlock(ay + 40, 'MOBILENETV2 · P(IMPASSABLE)', RULES.impGate, 'FYP1 MODEL · GATE 85 %');
  const aiPer = aiBlock(ay + 90, 'PERSON DETECTOR · P(PERSON)', RULES.personGate, 'FYP2 ADDITION · GATE 80 %');
  add(`<div class="sm" style="position:absolute;left:40px;top:${ay + 138}px;font-size:8px;color:#a3a9b1">MODELLED OUTPUTS · STAND-IN FOR THE NETS</div>`);

  // survivors log: one row per victim (a snapshot of the onboard camera when it was located) + the oxygen module
  const VP = {x: 24, y: ay + 160, w: 300, h: 822 - (ay + 160)};
  panel(VP.x, VP.y, VP.w, VP.h, 'SURVIVORS', 'CAM | THERM* | CO2* | MIC*');
  const vRows = VICTIMS.map((v, i) => {
    const row = add(`<div class="vr" style="position:absolute;left:40px;top:${VP.y + 30 + i * 16}px;width:268px;height:15px;display:flex;align-items:center;gap:6px;font:600 9.2px 'JetBrains Mono',monospace;color:${C.mute};white-space:nowrap`+`"><canvas width="64" height="36" style="width:32px;height:18px;border-radius:2px;background:#e7eaee"></canvas><span style="flex:1">${v.id} · not yet located</span><canvas width="128" height="20" style="width:64px;height:10px;border-radius:2px;background:#e7eaee"></canvas></div>`);
    return {id: v.id, row, cv: row.children[0], tx: row.children[1], ev: row.children[2]};
  });
  const o2Row = add(`<div id="o2row" class="sm" style="position:absolute;left:40px;top:${VP.y + 30 + 3 * 16 + 4}px;width:268px;color:${C.ink};font-weight:700;letter-spacing:.8px">--</div>`);
  add(`<div class="sm" style="position:absolute;left:40px;top:${VP.y + 30 + 3 * 16 + 4}px;width:268px;text-align:right;font-size:8px;color:${C.or};font-weight:700">* PROPOSED HARDWARE</div>`);
  const snapPending = new Set();
  const snapSeen = new Set();

  // LiDAR panel: map per floor + side profile
  panel(1276, 112, 300, 212, 'LIDAR', '2 × T-MINI PLUS · 10 Hz');
  const mapHead = add(`<div class="sm" style="position:absolute;left:1292px;top:140px"><span style="color:${C.top}">■</span> TOP · MAP · <b style="color:${C.ink}">GROUND FLOOR</b></div>`).querySelector('b');
  const mapC = add(`<canvas width="536" height="112" style="position:absolute;left:1292px;top:156px;width:268px;height:56px;border-radius:4px;background:#f6f7f9"></canvas>`);
  add(`<div class="sm" style="position:absolute;left:1292px;top:220px"><span style="color:${C.front}">■</span> FRONT · VERTICAL · SIDE PROFILE</div>`);
  const lidQ = add(`<div id="lidq" class="sm" style="position:absolute;right:${W - 1558}px;top:238px;padding:1px 4px;border-radius:3px;background:rgba(255,255,255,.9);font-size:8px;font-weight:700">--</div>`);
  const profC = add(`<canvas width="536" height="200" style="position:absolute;left:1292px;top:236px;width:268px;height:80px;border-radius:4px;background:#f6f7f9"></canvas>`);
  const mapX = (x) => ((x - (SCN.start - 0.6)) / (SCN.end - SCN.start + 0.8)) * 536;
  const mapZ = (z) => 56 - z * 36;
  const trail = [];

  // decision tree (the RPi 5 rules, the active branch lit)
  panel(1276, 334, 300, 216, 'DECISION TREE', 'RPi 5 · ROS 2');
  const actEl = add(`<div id="act" class="mo" style="position:absolute;left:1292px;top:360px;font-size:20px;font-weight:700;letter-spacing:-.3px">DRIVE</div>`);
  const why = add(`<div class="sm" style="position:absolute;left:1292px;top:385px;width:268px;font-size:8.6px;letter-spacing:.5px;color:${C.ink};white-space:nowrap;overflow:hidden;text-overflow:ellipsis">--</div>`);
  const TREE = [
    ['person', 'P(PERSON) ≥ 80 %', 'STOP'],
    ['step', 'OBSTACLE ≤ 5 cm', 'DRIVE'],
    ['gap', '└ GAP ≥ CROUCH + 3 cm', 'CROUCH'],
    ['crawl', 'OBSTACLE 5–12 cm', 'CRAWL'],
    ['imp', '> 12 cm · P(IMP.) ≥ 85 %', '…'],
    ['open', '└ OPENING ≥ 1.19 m', 'FLY UP'],
    ['over', '└ CLEAR ABOVE ≥ 0.80 m', 'FLY OVER'],
    ['scout', '└ ELSE: LOOK OVER', 'SCOUT'],
  ].map(([id, label, act], i) => {
    const e = add(`<div class="tr" style="top:${404 + i * 17}px"><span>${label}</span><b>--</b><i>${act}</i></div>`);
    return {id, el: e, v: e.children[1], act};
  });

  // bottom-right panel: the ROUTE PLANNER during the mission, LEGS & BALANCE while crawling / in the test bay (P switches)
  const BP = {x: 1276, y: 560, w: 300, h: 262};
  add(`<div class="cp" style="left:${BP.x}px;top:${BP.y}px;width:${BP.w}px;height:${BP.h}px"></div>`);
  const bpHead = add(`<div class="ph" style="left:${BP.x + 16}px;top:${BP.y + 15}px"><i></i>ROUTE PLANNER</div>`);
  const bpNote = add(`<div class="sm" style="position:absolute;right:${W - BP.x - BP.w + 16}px;top:${BP.y + 17}px">LIVE · P SWITCHES</div>`);
  const plG = [];
  const lgG = [];
  const addP = (h) => {
    const n = add(h);
    plG.push(n);
    return n;
  };
  const addL = (h) => {
    const n = add(h);
    lgG.push(n);
    return n;
  };
  // planner: the map graph (floors as rows), the route, the cost, the rejected links, the latest events
  const plC = addP(`<canvas id="plgraph" width="536" height="248" style="position:absolute;left:1292px;top:588px;width:268px;height:124px;border-radius:4px;background:#f6f7f9"></canvas>`);
  const plRoute = addP(`<div id="plroute" class="mo" style="position:absolute;left:1292px;top:717px;width:268px;font-size:9px;font-weight:700;color:${C.ink};white-space:nowrap;overflow:hidden;text-overflow:ellipsis">--</div>`);
  const plCost = addP(`<div id="plcost" class="sm" style="position:absolute;left:1292px;top:731px;width:268px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis">--</div>`);
  const plRej = [0, 1, 2].map((i) => addP(`<div class="rj" style="position:absolute;left:1292px;top:${747 + i * 13}px;width:268px;font:600 8.6px 'JetBrains Mono',monospace;color:#c0392b;white-space:nowrap;overflow:hidden;text-overflow:ellipsis">&nbsp;</div>`));
  const plLog = [0, 1].map((i) => addP(`<div class="lg" style="position:absolute;left:1292px;top:${790 + i * 13}px;width:268px;font:500 8.4px 'JetBrains Mono',monospace;color:${C.mute};white-space:nowrap;overflow:hidden;text-overflow:ellipsis">&nbsp;</div>`));
  // legs & balance
  addL(`<div class="tb h" style="left:1292px;width:268px;top:588px"><div>LEG</div><div>J1</div><div>J2</div><div>J1 kg·cm</div><div>J2 kg·cm</div></div>`);
  const legRows = LEGS.map((l, i) => {
    const r = addL(`<div class="tb" style="left:1292px;width:268px;top:${604 + i * 17}px"><div>${l.name}</div><div>--</div><div>--</div><div>--</div><div>--</div></div>`);
    return [...r.children];
  });
  const loadVal = addL(`<div class="rd" style="left:1292px;width:268px;top:676px"><span>PEAK SERVO LOAD · LIMIT 45</span><b>--</b></div>`).querySelector('b');
  const marginVal = addL(`<div class="rd" style="left:1292px;width:268px;top:694px"><span>BALANCE MARGIN (CG IN FEET)</span><b>--</b></div>`).querySelector('b');
  const wheelsVal = addL(`<div class="rd" style="left:1292px;width:268px;top:712px"><span>WHEELS</span><b>--</b></div>`).querySelector('b');
  const scrubVal = addL(`<div class="rd" style="left:1292px;width:268px;top:730px"><span>WHEEL SCRUB</span><b>--</b></div>`).querySelector('b');
  let tabPref = null;
  let tabPrefT = -1e9;

  // camera PiP frame
  const pipEl = add(`<div class="pip" style="left:${PIP.x}px;top:${PIP.y}px;width:${PIP.w}px;height:${PIP.h}px"></div>`);
  const pipHead = add(`<div class="mo" style="position:absolute;left:${PIP.x}px;top:${PIP.y - 20}px;padding:2px 6px;border-radius:3px;background:rgba(255,255,255,.92);font-size:9px;font-weight:700;letter-spacing:1.3px;color:${C.ink}">● ONBOARD CAMERA → JETSON</div>`);
  const pipCls = add(`<div class="mo" style="position:absolute;left:${PIP.x + 6}px;top:${PIP.y + 6}px;padding:2px 6px;border-radius:3px;background:rgba(29,33,38,.82);color:#fff;font-size:9px;font-weight:700;letter-spacing:1px">--</div>`);
  const detBox = add(`<div style="position:absolute;border:2px solid ${C.or};border-radius:2px;opacity:0"></div>`);
  const detLbl = add(`<div class="mo" style="position:absolute;padding:1px 5px;background:${C.or};color:#fff;font-size:9px;font-weight:700;letter-spacing:.8px;opacity:0">person</div>`);

  // buttons: views on one row, toggles and controls on the next
  const btn = {};
  let bx = 340;
  VIEW_KEYS.forEach((v, i) => {
    btn[v] = add(`<div class="bt" style="left:${bx}px;top:752px"><kbd>${i + 1}</kbd>${v.toUpperCase()}</div>`);
    bx += v.length * 7.4 + 38;
  });
  // v3.1: batch trials (item 11) and the [A]/[S] info panel, on the views row
  btn.trials = add(`<div class="bt" style="left:${bx + 12}px;top:752px;border-color:${C.or}"><kbd>T</kbd>RUN 100 TRIALS</div>`);
  btn.info = add(`<div class="bt" style="left:${bx + 12 + 168}px;top:752px"><kbd>I</kbd>NUMBERS [A]/[S]</div>`);
  const OV = `position:absolute;left:50%;top:120px;transform:translateX(-50%);max-height:600px;overflow:auto;padding:14px 18px;border-radius:8px;background:rgba(255,255,255,.97);border:1px solid ${C.faint};box-shadow:0 10px 30px rgba(0,0,0,.18);font:500 10px 'JetBrains Mono',monospace;color:${C.ink};letter-spacing:.4px;pointer-events:auto;display:none;z-index:5`;
  const trialsEl = add(`<div id="trials" style="${OV};width:760px"></div>`);
  const infoEl = add(`<div id="info" style="${OV};width:1100px"></div>`);
  const esc = (t) => String(t).replace(/[&<>]/g, (c) => ({'&': '&amp;', '<': '&lt;', '>': '&gt;'})[c]);
  const fmtV = (v) => (Array.isArray(v) ? v.join(' … ') : typeof v === 'object' ? Object.entries(v).map(([a, b]) => `${a} ${b}`).join(', ') : v);
  infoEl.innerHTML = `<div style="display:flex;justify-content:space-between;font-weight:700;font-size:12px;letter-spacing:1.2px;margin-bottom:6px"><span>v3.1 REALISM · EVERY NEW NUMBER</span><span style="color:${C.mute}">I / ESC CLOSES</span></div>
    <div style="margin-bottom:8px;color:${C.mute}">[S] = from a source · [A] = assumption, to be replaced by a test or a datasheet. Thermal camera, CO2 sensor and microphone are <b style="color:${C.or}">PROPOSED HARDWARE</b> (not in the FYP1 build or budget).</div>
    <table style="border-collapse:collapse;width:100%">${Object.entries(REAL)
      .map(([k, e]) => `<tr style="border-top:1px solid ${C.faint}"><td style="padding:2px 6px;font-weight:700">${k}</td><td style="padding:2px 6px;white-space:nowrap">${esc(fmtV(e.v))} ${esc(e.u)}</td><td style="padding:2px 6px;font-weight:700;color:${e.tag === 'S' ? '#2e7d4f' : C.or}">[${e.tag}]</td><td style="padding:2px 6px">${esc(e.what)}</td><td style="padding:2px 6px;color:${C.mute}">${esc(e.src)}</td></tr>`)
      .join('')}</table>`;
  const showInfo = (on = infoEl.style.display === 'none') => {
    infoEl.style.display = on ? 'block' : 'none';
    if (on) trialsEl.style.display = 'none';
  };
  // item 11: N headless trials in Web Workers (seed, seed+1, …), the same code as the live run
  let trialsBusy = false;
  const pct = (x) => `${(x * 100).toFixed(1)} %`;
  const runTrials = async (n = REAL.trials.v) => {
    if (trialsBusy) return void (trialsEl.style.display = 'block');
    trialsBusy = true;
    infoEl.style.display = 'none';
    trialsEl.style.display = 'block';
    const seed0 = S.realism.seed;
    const on = S.realism.on;
    const head = `<div style="font-weight:700;font-size:12px;letter-spacing:1.2px;margin-bottom:6px">RUN ${n} TRIALS · SEEDS ${seed0}–${seed0 + n - 1} · REALISM ${on ? 'ON' : 'OFF'} · HEADLESS, IN WEB WORKERS</div>`;
    trialsEl.innerHTML = head + 'starting workers…';
    const t0 = performance.now();
    try {
      const out = await runBatch({seed0, n, on, onProgress: (d, nn, r) => {
        const el2 = (performance.now() - t0) / 1000;
        trialsEl.innerHTML = head + `<div>${d} / ${nn} done · ${el2.toFixed(0)} s · about ${((el2 / d) * (nn - d)).toFixed(0)} s left · last: seed ${r.seed} ${r.ok ? '✓' : '✗ ' + esc(r.fail || '')}</div><div style="margin-top:6px;height:6px;border-radius:3px;background:${C.faint}"><div style="height:6px;border-radius:3px;width:${(100 * d) / nn}%;background:${C.or}"></div></div>`;
      }});
      const sm = out.summary;
      const rs = out.results;
      const m = (f) => rs.reduce((a, r) => a + (f(r) || 0), 0) / rs.length;
      const causes = Object.entries(sm.causes);
      trialsEl.innerHTML = head + `<div style="font-size:22px;font-weight:700;margin:4px 0">${sm.k} / ${sm.n} SUCCESS · ${pct(sm.rate)}</div>
        <div style="font-size:13px;font-weight:700;color:${C.or}">WILSON 95 % LOWER BOUND ${pct(sm.wilsonLo)} <span style="color:${C.mute};font-weight:500">(upper ${pct(sm.wilsonHi)})</span></div>
        <div style="margin-top:6px">MEAN TIME ${sm.meanT ? sm.meanT.toFixed(1) : '—'} s · MEAN ENERGY ${sm.meanWh ? sm.meanWh.toFixed(2) : '—'} Wh <span style="color:${C.mute}">(successful runs; all runs ${sm.meanTAll.toFixed(1)} s · ${sm.meanWhAll.toFixed(2)} Wh)</span></div>
        <div>LINK LOSSES / RUN ${m((r) => r.linkDowns).toFixed(1)} · REPORTS STILL QUEUED AT THE END ${rs.filter((r) => r.queued).length} RUNS · FALSE POSITIVES REJECTED ${rs.reduce((a, r) => a + (r.fpRejected || 0), 0)} / ${on ? n : 0}</div>
        <div style="margin-top:8px;font-weight:700">FAILURES BY CAUSE</div>
        ${causes.length ? causes.map(([c, sd]) => `<div>${sd.length} × ${esc(c)} <span style="color:${C.mute}">· seeds ${sd.join(', ')}</span></div>`).join('') : '<div>none</div>'}
        <div style="margin-top:8px;color:${C.mute}">${out.workers} workers · ${(out.ms / 1000).toFixed(0)} s wall time · any seed replays live with ?seed=N (G draws a new one) · T runs again · ESC closes</div>`;
      console.log('[v3.1] trials summary', sm);
      console.table(rs.map((r) => ({seed: r.seed, ok: r.ok, t: r.mT, wh: r.wh, fail: r.fail, linkDowns: r.linkDowns, queued: r.queued})));
      window.SIM.lastTrials = out;
    } catch (err) {
      trialsEl.innerHTML = head + `<div style="color:${C.or}">batch failed: ${esc(err.message)}</div>`;
    }
    trialsBusy = false;
  };
  bx = 340;
  for (const [k, l, kb, w] of [['rays', 'RAYS', 'Y', 66], ['pip', 'CAMERA', 'V', 80], ['labels', 'LABELS', 'L', 80], ['explode', 'EXPLODE', 'E', 88], ['xray', 'X-RAY', 'X', 70], ['auto', 'AUTO CAM', 'A', 96], ['details', 'HIDE DETAILS', 'H', 124], ['quality', 'QUALITY AUTO', 'Q', 120]]) {
    btn[k] = add(`<div class="bt" style="left:${bx}px;top:790px"><kbd>${kb}</kbd><span>${l}</span></div>`);
    bx += w;
  }

  // speed slider (log scale 0.5x..16x; [ and ] step through the stops)
  const fmtSpeed = (v) => (Number.isInteger(v) ? v : v.toFixed(1)) + '×';
  const speedBox = add(`<div class="bt" style="left:1072px;top:790px;width:196px;gap:6px"><kbd>[ ]</kbd><span>SPEED</span><input id="spd" type="range" min="-1" max="4" step="0.02" value="0" style="width:78px;accent-color:${C.or}"><span id="spdv" style="min-width:42px;text-align:right">1×</span></div>`);
  const speedEl = speedBox.querySelector('#spd');
  const speedVal = speedBox.querySelector('#spdv');
  speedEl.addEventListener('input', () => {
    speed = clampSpeed(2 ** Number(speedEl.value));
  });
  speedEl.addEventListener('change', () => speedEl.blur());

  // sensors strip (only the robot's own hardware); click a cell to see the part
  add(`<div class="cp" style="left:24px;top:836px;width:1552px;height:46px"></div>`);
  const SNC = [
    ['gnss', 'GNSS · HGLRC M100-5883', 'gnss'],
    ['imu', 'IMU · FLIGHT CONTROLLER', 'fc'],
    ['baro', 'BAROMETER · FLIGHT CONTROLLER', 'fc'],
    ['enc', '4 × N20 ENCODERS', 'enc'],
    ['batt', '6S · 5000 mAh [A] · R 20 mΩ [A]', 'battery'],
    ['pos', 'POSITION ESTIMATE', 'lidar'],
  ].map(([id, title, part], j) => {
    const e = add(`<div class="sn" style="left:${34 + j * 257}px;top:840px;width:${j === 5 ? 275 : 250}px"><span>${title}</span><b>--</b></div>`);
    return {id, part, el: e, v: e.children[1]};
  });
  const SN = Object.fromEntries(SNC.map((c) => [c.id, c]));
  const horizon = add(`<canvas width="88" height="44" style="position:absolute;left:${34 + 257 + 200}px;top:843px;width:44px;height:22px;border-radius:3px;background:#f6f7f9"></canvas>`);
  // v3.1 item 4: pack voltage (orange) and resting OCV (grey) over the last 40 s: the dip at spin-up / hover shows
  const vSpark = add(`<canvas id="vspark" width="104" height="44" style="position:absolute;left:${34 + 4 * 257 + 194}px;top:843px;width:52px;height:22px;border-radius:3px;background:#f6f7f9"></canvas>`);

  // labels layer (robot callouts) + scenario tags
  const svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
  Object.assign(svg.style, {position: 'absolute', left: 0, top: 0, width: `${W}px`, height: `${H}px`, pointerEvents: 'none'});
  ui.appendChild(svg);
  const callouts = LABELS.map(([key, t, s, pri]) => {
    const d = add(`<div class="call"><b><i></i>${t}</b><span>${s}</span></div>`);
    const ln = document.createElementNS('http://www.w3.org/2000/svg', 'polyline');
    ln.setAttribute('fill', 'none');
    ln.setAttribute('stroke', C.ink);
    svg.appendChild(ln);
    const dot = document.createElementNS('http://www.w3.org/2000/svg', 'circle');
    dot.setAttribute('r', '2.5');
    dot.setAttribute('fill', C.or);
    svg.appendChild(dot);
    return {key, d, ln, dot, pri, w: 0, h: 0};
  });
  const TAGS = world.tags.map((g) => ({...g, d: add(`<div class="tag">${g.t}<span>${g.s}</span></div>`)}));

  // ------------------------------------------------------------ 3D overlays: balance triangle + CG, ceiling opening
  const supGeo = new THREE.BufferGeometry();
  supGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(12), 3));
  const supLine = new THREE.LineLoop(supGeo, new THREE.LineBasicMaterial({color: C.ok, transparent: true, depthTest: false}));
  const cgDot = new THREE.Mesh(new THREE.SphereGeometry(0.016, 16, 10), new THREE.MeshBasicMaterial({color: C.ok, depthTest: false, transparent: true}));
  const op = SCN.opening;
  const openGeo = new THREE.BufferGeometry().setFromPoints([[op.x0, op.z0], [op.x1, op.z0], [op.x1, op.z1], [op.x0, op.z1]].map(([x, z]) => new THREE.Vector3(x, FLOOR.clear - 0.01, z)));
  const openLine = new THREE.LineLoop(openGeo, new THREE.LineBasicMaterial({color: C.top, depthTest: false}));
  // v3.1 item 3: the EKF's 95 % position ellipse, drawn on the floor under the robot
  const ellGeo = new THREE.BufferGeometry().setFromPoints(Array.from({length: 64}, (_, k) => new THREE.Vector3(Math.cos((k / 64) * Math.PI * 2), 0, Math.sin((k / 64) * Math.PI * 2))));
  const ellLine = new THREE.LineLoop(ellGeo, new THREE.LineBasicMaterial({color: C.or, transparent: true, opacity: 0.9, depthTest: false}));
  for (const o3 of [supLine, cgDot, openLine, ellLine]) {
    o3.renderOrder = 7;
    o3.frustumCulled = false;
    o3.visible = false;
    scene.add(o3);
  }

  // ------------------------------------------------------------ fit
  let scale = 1;
  let prCap = 2;
  const fit = () => {
    scale = Math.min(innerWidth / W, innerHeight / H);
    app.style.transform = `translate(${(innerWidth - W * scale) / 2}px, ${(innerHeight - H * scale) / 2}px) scale(${scale})`;
    renderer.setPixelRatio(clamp((devicePixelRatio || 1) * scale, 0.75, prCap));
    renderer.setSize(W, H, false);
  };
  fit();
  addEventListener('resize', fit);

  // ------------------------------------------------------------ controls
  let T = 0;
  let paused = false;
  let view = 'hero';
  let lookCam = null; // test hook: a fixed camera
  let renderInfo = {calls: 0, triangles: 0};
  let lastTouch = -1e9; // never touched: the director runs
  let autoCam = true;
  const touch = () => {
    lastTouch = T;
  };
  const tog = {explode: {on: 0, t: -9}, labels: {on: 0, t: -9}, xray: {on: 0, t: -9}, rays: {on: 1, t: -9}, pip: {on: 1, t: -9}};
  const eased = (k, dur = 0.8) => {
    const x = smooth((T - tog[k].t) / dur);
    return tog[k].on ? x : 1 - x;
  };
  const toggle = (k) => {
    tog[k].on = tog[k].on ? 0 : 1;
    tog[k].t = T;
  };
  const off = {az: 0, el: 0, k: 1};
  const setView = (v, user = true) => {
    if (user) touch();
    view = v;
    if (user) Object.assign(off, {az: 0, el: 0, k: 1});
  };
  // hide details (H): every panel, label, tag and the camera window fade out; the 3D scene stays
  let detailsOn = true;
  let hintT = -9;
  let nearCorner = false;
  const hint = el(`<div class="hint" style="opacity:0">H · SHOW DETAILS</div>`);
  app.appendChild(hint);
  const setDetails = (on) => {
    detailsOn = on;
    ui.classList.toggle('off', !on);
    if (!on) hintT = T;
  };
  // speed (S): 1x -> 2x -> 4x
  const cycleSpeed = () => {
    speed = nextStop(speed, 1);
  };
  // quality (Q): AUTO -> HIGH -> MED -> LOW -> AUTO. AUTO starts HIGH and steps down when frames get slow, never up.
  const TIERS = {HIGH: {shadow: 2048, pr: 2, redraw: 1}, MED: {shadow: 1024, pr: 1.25, redraw: 1}, LOW: {shadow: 1024, pr: 1, redraw: 2}};
  let tier = 'HIGH';
  let autoQ = true;
  let slowT = 0;
  let ftAvg = 16;
  const applyTier = (t) => {
    tier = t;
    const q = TIERS[t];
    if (sun.shadow.mapSize.x !== q.shadow) {
      sun.shadow.mapSize.set(q.shadow, q.shadow);
      if (sun.shadow.map) {
        sun.shadow.map.dispose();
        sun.shadow.map = null;
      }
    }
    world.setQuality(t);
    prCap = q.pr;
    fit();
  };
  const cycleQuality = () => {
    if (autoQ) {
      autoQ = false;
      applyTier('HIGH');
    } else if (tier === 'HIGH') applyTier('MED');
    else if (tier === 'MED') applyTier('LOW');
    else {
      autoQ = true;
      slowT = 0;
      applyTier('HIGH');
    }
  };
  // click a sensor: the camera goes to that part and it glows
  let focusKey = null;
  let focusT = -9;
  const focus = (key) => {
    touch();
    focusKey = key;
    focusT = T;
    VIEWS.focus.follow = key;
    setView('focus');
  };
  for (const v of VIEW_KEYS) btn[v].addEventListener('click', () => setView(v));
  btn.trials.addEventListener('click', () => runTrials());
  btn.info.addEventListener('click', () => showInfo());
  for (const k of Object.keys(tog))
    btn[k].addEventListener('click', () => {
      touch();
      toggle(k);
    });
  btn.auto.addEventListener('click', () => {
    autoCam = !autoCam;
    if (autoCam) lastTouch = -1e9;
  });
  btn.details.addEventListener('click', () => setDetails(false));
  btn.quality.addEventListener('click', cycleQuality);
  hint.addEventListener('click', () => setDetails(true));
  for (const c of SNC) c.el.addEventListener('click', () => focus(c.part));
  addEventListener('pointermove', (e) => {
    const r = app.getBoundingClientRect();
    nearCorner = e.clientX > r.right - 140 * scale && e.clientY > r.bottom - 140 * scale;
  });
  addEventListener('keydown', (e) => {
    if (e.altKey || e.ctrlKey || e.metaKey) return;
    const k = e.key.toLowerCase();
    const mode = Object.entries(MODES).find(([, m]) => m.key.toLowerCase() === k);
    const v = VIEW_KEYS[Number(k) - 1];
    if (mode) {
      touch();
      setMode(S, mode[0]);
    } else if (v) setView(v);
    else if (k === 'n') setRealism(S, {on: !S.realism.on});
    else if (k === 'g') setRealism(S, {seed: newSeed()});
    else if (k === 't') {
      if (!trialsBusy && trialsEl.style.display === 'block') trialsEl.style.display = 'none';
      else runTrials();
    } else if (k === 'i') showInfo();
    else if (k === 'escape') {
      infoEl.style.display = 'none';
      if (!trialsBusy) trialsEl.style.display = 'none';
    }
    else if (k === 'e') toggle('explode');
    else if (k === 'l') toggle('labels');
    else if (k === 'x') toggle('xray');
    else if (k === 'y') toggle('rays');
    else if (k === 'v') toggle('pip');
    else if (k === 'h') setDetails(!detailsOn);
    else if (k === 's') cycleSpeed();
    else if (k === 'p') {
      tabPref = tabPref === null ? (S.mode !== 'rescue' || S.node === 'gait' ? 'planner' : 'legs') : tabPref === 'legs' ? 'planner' : 'legs';
      tabPrefT = T;
    }
    else if (k === ']') speed = nextStop(speed, 1);
    else if (k === '[') speed = nextStop(speed, -1);
    else if (k === 'q') cycleQuality();
    else if (k === 'a') {
      autoCam = !autoCam;
      if (autoCam) lastTouch = -1e9;
    } else if (k === ' ') paused = !paused;
    else return;
    if (k !== 'a') touch();
    e.preventDefault();
  });
  let dragCam = null;
  canvas.addEventListener('pointerdown', (e) => {
    touch();
    dragCam = {x: e.clientX, y: e.clientY};
    canvas.setPointerCapture(e.pointerId);
    canvas.classList.add('drag');
  });
  canvas.addEventListener('pointermove', (e) => {
    if (!dragCam) return;
    touch();
    off.az -= ((e.clientX - dragCam.x) / scale) * 0.3;
    off.el = clamp(off.el + ((e.clientY - dragCam.y) / scale) * 0.2, -30, 70);
    dragCam = {x: e.clientX, y: e.clientY};
  });
  const endDrag = () => {
    dragCam = null;
    canvas.classList.remove('drag');
  };
  canvas.addEventListener('pointerup', endDrag);
  canvas.addEventListener('pointercancel', endDrag);
  canvas.addEventListener('wheel', (e) => {
    e.preventDefault();
    touch();
    off.k = clamp(off.k * Math.exp(e.deltaY * 0.0012), 0.3, 2.5);
  }, {passive: false});

  // ------------------------------------------------------------ placing the body on the terrain (place.js)
  const root = robot.root;
  let placer = null;
  const place = (o) => placer.place(S, o);
  const rollWheels = (reset) => placer.rollWheels(S, reset);
  const loads = () => placer.loads(S);
  const wheelieThrust = () => placer.wheelieThrust(S);

  // ------------------------------------------------------------ v3.1: sensing + the fixed-step tick live in core.js
  const core = createCore(robot, S);
  const {sc, prof, wp, camPose} = core;
  placer = core.placer;
  // how far any robot part is inside the building (test probe): body corners, wheel rims, prop rims, feet
  const V = (x, y, z) => new THREE.Vector3(x, y, z);
  const penetration = () => {
    const pts = [];
    for (const sx of [-1, 1]) for (const sy of [-1, 1]) for (const sz of [-1, 1]) pts.push(['body', robot.lift.localToWorld(V(sx * 0.18, -0.02 + sy * 0.055, sz * 0.065))]);
    for (let i = 0; i < 4; i++) {
      const w = robot.wheelLow(i);
      const pc = robot.propCentre(i);
      const u = V(1, 0, 0).addScaledVector(w.axis, -w.axis.x);
      if (u.lengthSq() < 1e-6) u.set(0, 1, 0).addScaledVector(w.axis, -w.axis.y);
      u.normalize();
      const v = V(0, 0, 0).crossVectors(w.axis, u);
      for (let k = 0; k < 12; k++) {
        const a = (k / 12) * Math.PI * 2;
        pts.push(['wheel', w.centre.clone().addScaledVector(u, (P.wheelR - 0.004) * Math.cos(a)).addScaledVector(v, (P.wheelR - 0.004) * Math.sin(a))]);
        pts.push(['prop', pc.clone().addScaledVector(u, P.propR * Math.cos(a)).addScaledVector(v, P.propR * Math.sin(a))]);
      }
    }
    for (const p of robot.footPoints()) pts.push(['foot', p.clone().setY(p.y + 0.004)]);
    let best = {depth: 0, what: ''};
    for (const [what, p] of pts) {
      const d = insideDepth(p.x, p.y, p.z);
      if (d.depth > best.depth) best = {depth: d.depth, what: `${what} in ${d.kind}`};
    }
    return best;
  };
  const drawScan3D = (viz, arr, stride, o, sweepA, colorOf) => {
    const pos = viz.points.geometry.attributes.position.array;
    const col = viz.points.geometry.attributes.color.array;
    const fan = viz.fan.geometry.attributes.position.array;
    for (let i = 0; i < N; i++) {
      const hit = arr[i * stride + stride - 1];
      const x = hit ? arr[i * stride] : o.x;
      const y = hit ? arr[i * stride + 1] : o.y;
      const z = hit ? arr[i * stride + 2] : o.z;
      pos[i * 3] = x;
      pos[i * 3 + 1] = y;
      pos[i * 3 + 2] = z;
      const c = colorOf(i);
      // fade returns behind the sweep (spinning head, shown at 1 rev / 1.2 s)
      const age = (((sweepA - (i / N) * Math.PI * 2) % (Math.PI * 2)) + Math.PI * 2) % (Math.PI * 2);
      const k = 0.35 + 0.65 * Math.exp(-age * 0.9);
      col[i * 3] = 1 - (1 - c.r) * k;
      col[i * 3 + 1] = 1 - (1 - c.g) * k;
      col[i * 3 + 2] = 1 - (1 - c.b) * k;
      const f = i % 3 === 0 && hit;
      fan[i * 6] = o.x;
      fan[i * 6 + 1] = o.y;
      fan[i * 6 + 2] = o.z;
      fan[i * 6 + 3] = f ? x : o.x;
      fan[i * 6 + 4] = f ? y : o.y;
      fan[i * 6 + 5] = f ? z : o.z;
    }
    viz.points.geometry.attributes.position.needsUpdate = true;
    viz.points.geometry.attributes.color.needsUpdate = true;
    viz.fan.geometry.attributes.position.needsUpdate = true;
    const si = Math.floor(((((sweepA / (Math.PI * 2)) % 1) + 1) % 1) * N) % N;
    const sw = viz.sweep.geometry.attributes.position.array;
    const sh = arr[si * stride + stride - 1];
    sw[0] = o.x;
    sw[1] = o.y;
    sw[2] = o.z;
    sw[3] = sh ? arr[si * stride] : o.x;
    sw[4] = sh ? arr[si * stride + 1] : o.y;
    sw[5] = sh ? arr[si * stride + 2] : o.z;
    viz.sweep.geometry.attributes.position.needsUpdate = true;
  };

  // 2D plots: the top-LiDAR map (one layer per floor) and the front-LiDAR side profile (heights above that floor)
  const mapCtx = mapC.getContext('2d');
  const mapLayers = [0, 1, 2, 3].map(() => {
    const c = document.createElement('canvas');
    c.width = 536;
    c.height = 112;
    return c;
  });
  let mapFloor = 0;
  const drawMap = (fresh) => {
    const fl = clamp(Math.round(S.floorY / FLOOR.h), 0, 3);
    if (fl !== mapFloor) {
      mapFloor = fl;
      trail.length = 0;
    }
    if (fresh) {
      for (const l of mapLayers) l.getContext('2d').clearRect(0, 0, 536, 112);
      trail.length = 0;
    }
    if (sc.top && inWorld) {
      const mctx = mapLayers[fl].getContext('2d');
      mctx.fillStyle = 'rgba(42,114,214,.22)';
      for (let i = 0; i < N; i++) if (sc.T[i * 4 + 3]) mctx.fillRect(mapX(sc.T[i * 4]) - 1, mapZ(sc.T[i * 4 + 2]) - 1, 2, 2);
    }
    const c = mapCtx;
    c.clearRect(0, 0, 536, 112);
    c.drawImage(mapLayers[fl], 0, 0);
    if (!trail.length || Math.abs(trail[trail.length - 1] - S.x) > 0.05) trail.push(S.x);
    c.strokeStyle = C.ink;
    c.lineWidth = 2;
    c.setLineDash([4, 4]);
    c.beginPath();
    c.moveTo(mapX(trail[0]), mapZ(0));
    c.lineTo(mapX(S.x), mapZ(0));
    c.stroke();
    c.setLineDash([]);
    c.fillStyle = C.or;
    c.beginPath();
    c.arc(mapX(S.x), mapZ(S.bz ?? 0), 6, 0, Math.PI * 2);
    c.fill();
    if (S.ekf && inWorld) {
      const el2 = ellipse(S.ekf);
      c.strokeStyle = C.or;
      c.lineWidth = 2;
      c.beginPath();
      c.ellipse(mapX(S.x), mapZ(S.bz ?? 0), Math.max(3, mapX(S.x + el2.ax) - mapX(S.x)), Math.max(3, el2.az * 36), 0, 0, Math.PI * 2);
      c.stroke();
    }
    if (S.mode === 'rescue')
      for (const v of S.victims) {
        if (v.floor !== fl) continue;
        c.fillStyle = C.or;
        c.font = '700 18px JetBrains Mono';
        c.fillText('✚', mapX(v.x) - 7, mapZ(v.z) + 6);
      }
    c.fillStyle = C.mute;
    c.font = '500 15px JetBrains Mono';
    c.fillText(inWorld ? 'BUILT LIVE FROM THE TOP LIDAR' : 'TEST BAY · NO MAP', 8, 104);
    mapHead.textContent = inWorld ? (fl ? `FLOOR ${fl}` : 'GROUND FLOOR') : 'TEST BAY';
  };
  const profCtx = profC.getContext('2d');
  const PX = {x0: -1.1, x1: 2.3, y1: 1.55};
  const px = (dx) => ((dx - PX.x0) / (PX.x1 - PX.x0)) * 536;
  const py = (y) => 200 - (y / PX.y1) * 192 - 4;
  const drawProfile = () => {
    const c = profCtx;
    c.clearRect(0, 0, 536, 200);
    if (!sc.front) return;
    const {F, Fk, front} = sc;
    const m = S.sense.m;
    const f0 = S.floorY ?? 0;
    c.fillStyle = 'rgba(15,154,140,.06)';
    c.fillRect(px(0.05), 0, px(RULES.look) - px(0.05), 200);
    const ref = (y, txt, col, below = false) => {
      c.strokeStyle = col;
      c.setLineDash([6, 5]);
      c.lineWidth = 1.5;
      c.beginPath();
      c.moveTo(0, py(y));
      c.lineTo(536, py(y));
      c.stroke();
      c.setLineDash([]);
      c.fillStyle = col;
      c.font = '600 14px JetBrains Mono';
      c.fillText(txt, 330, below ? py(y) + 15 : py(y) - 4);
    };
    ref(HT.drive + RULES.margin, `DRIVE H+3cm ${(HT.drive + RULES.margin).toFixed(2)}`, '#9aa3ad');
    ref(HT.crouch + RULES.margin, `CROUCH H+3cm ${(HT.crouch + RULES.margin).toFixed(2)}`, '#b9a07f', true);
    c.strokeStyle = '#c9ced5';
    c.lineWidth = 2;
    c.beginPath();
    c.moveTo(0, py(0));
    c.lineTo(536, py(0));
    c.stroke();
    for (let i = 0; i < N; i++) {
      if (!F[i * 5 + 4]) continue;
      const dx = F[i * 5] - front.x;
      const y = F[i * 5 + 1] - f0;
      if (dx < PX.x0 || dx > PX.x1 || y > PX.y1 || y < -0.1) continue;
      const inLook = dx > 0.05 && dx < RULES.look;
      const over = y > front.y - f0 + 0.005 && Fk[i] !== 'floor';
      c.fillStyle = Fk[i] === 'floor' && Math.abs(y) < 0.01 ? '#aab1ba' : inLook ? (over ? '#2a72d6' : C.or) : '#6f7781';
      c.fillRect(px(dx) - 2.5, py(y) - 2.5, 5, 5);
    }
    c.fillStyle = C.front;
    c.beginPath();
    c.arc(px(0), py(front.y - f0), 6, 0, Math.PI * 2);
    c.fill();
    c.font = '700 15px JetBrains Mono';
    if (m.gap !== null) {
      c.fillStyle = '#2a72d6';
      c.strokeStyle = '#2a72d6';
      c.lineWidth = 2;
      const gx = px(m.dGap);
      c.beginPath();
      c.moveTo(gx, py(0));
      c.lineTo(gx, py(Math.min(m.gap, PX.y1)));
      c.stroke();
      c.fillText(`GAP ${m.gap.toFixed(2)} m`, Math.min(gx + 6, 400), py(Math.min(m.gap, PX.y1 - 0.1)) + 18);
    }
    if (m.opening) {
      // the opening is above the chart: mark its span on the top edge
      c.strokeStyle = C.top;
      c.lineWidth = 4;
      const x0 = px(Math.max(PX.x0, m.opening.d0));
      const x1 = px(Math.min(PX.x1, m.opening.d1));
      c.beginPath();
      c.moveTo(x0, 6);
      c.lineTo(x1, 6);
      c.stroke();
      c.fillStyle = C.top;
      c.fillText(`↑ OPENING ${m.opening.len.toFixed(2)} m`, Math.max(4, Math.min(x0, 330)), 26);
    }
    if (m.obs) {
      c.fillStyle = C.or;
      c.fillText(`OBSTACLE ${m.obs.h.toFixed(2)} m · ${m.obs.d0.toFixed(2)} m AHEAD`, 8, m.opening ? 46 : 22);
    } else if (m.gap === null && !m.opening) {
      c.fillStyle = C.ok;
      c.fillText('PATH CLEAR', 8, 22);
    }
  };

  // ------------------------------------------------------------ route planner + survivors panels
  const EDGE_NAME = {e_door: 'DOOR', e_hall: 'CORRIDOR', e_hall_stairs: 'TO STAIRWELL', e_stairs: 'STAIRWELL', e_win1: 'WINDOW 1', e_win2: 'WINDOW 2', e_win3: 'WINDOW 3', e_win2_in: 'WINDOW 2 ENTRY', e_win3_in: 'WINDOW 3 ENTRY', e_blocks: 'BLOCK FIELD', e_ha_hb: 'FLOOR 2 CORRIDOR', e_ha_up: 'HOLE A', e_hb_up: 'HOLE B', e_fire: 'FIRE CORRIDOR', e_closet_b: 'CLOSET DOOR', e_v3: 'TO V3'};
  const NODE_LABEL = {street: 'ST', door: 'DR', hall: 'HALL', stairs: 'STAIRS', win1: 'W1', win2: 'W2', win3: 'W3', f2_land: '', f2_holeA: 'A', f2_holeB: 'B', f3_landA: 'A', f3_landB: 'B', closet: 'CL', v3: 'V3'};
  const plX = (x) => 30 + ((x + 9.8) / 19.0) * 476;
  const plY = (f) => 222 - f * 62;
  const drawPlanner = () => {
    const c = plC.getContext('2d');
    c.clearRect(0, 0, 536, 248);
    c.strokeStyle = '#dde1e6';
    c.lineWidth = 1;
    c.fillStyle = C.mute;
    c.font = '500 12px JetBrains Mono';
    for (let f = 0; f <= 3; f++) {
      c.beginPath();
      c.moveTo(0, plY(f) + 12);
      c.lineTo(536, plY(f) + 12);
      c.stroke();
      c.fillText('F' + f, 4, plY(f) + 6);
    }
    if (S.mode !== 'rescue' || !S.P) {
      c.fillText('NO MISSION IN THIS MODE', 150, 124);
      return;
    }
    const snap = S.P.snapshot();
    const byId = new Map(snap.nodes.map((n) => [n.id, n]));
    const onRoute = new Set(S.plan?.edges ?? []);
    for (const e of snap.edges) {
      const a = byId.get(e.a);
      const b = byId.get(e.b);
      if (!a || !b) continue;
      const hot = onRoute.has(e.id) && !e.blocked;
      c.setLineDash(e.blocked ? [7, 5] : e.hazard >= 0.25 ? [2, 5] : []);
      c.lineWidth = hot ? 5 : 2;
      c.strokeStyle = e.blocked ? '#c0392b' : hot ? C.or : e.hazard >= 0.25 ? '#b9bfc7' : '#6f7781';
      c.beginPath();
      c.moveTo(plX(a.x), plY(a.floor));
      c.lineTo(plX(b.x), plY(b.floor));
      c.stroke();
      if (e.blocked) {
        c.setLineDash([]);
        c.fillStyle = '#c0392b';
        c.font = '700 16px JetBrains Mono';
        c.fillText('✗', (plX(a.x) + plX(b.x)) / 2 - 5, (plY(a.floor) + plY(b.floor)) / 2 + 5);
      }
    }
    c.setLineDash([]);
    for (const n of snap.nodes) {
      c.fillStyle = '#fff';
      c.strokeStyle = C.ink;
      c.lineWidth = 2;
      c.beginPath();
      c.arc(plX(n.x), plY(n.floor), 6, 0, Math.PI * 2);
      c.fill();
      c.stroke();
      const lb = NODE_LABEL[n.id];
      if (lb) {
        c.fillStyle = C.ink;
        c.font = '600 11px JetBrains Mono';
        c.fillText(lb, plX(n.x) - 5, plY(n.floor) - 10);
      }
    }
    for (const v of S.victims) {
      c.fillStyle = C.or;
      c.font = '700 18px JetBrains Mono';
      c.fillText('✚', plX(v.x) - 7, plY(v.floor) + 24);
    }
    c.fillStyle = C.or;
    c.beginPath();
    c.arc(plX(S.x), plY((S.floorY + S.alt) / FLOOR.h), 8, 0, Math.PI * 2);
    c.fill();
    // texts
    const p = S.plan;
    plRoute.textContent = p && p.path ? 'ROUTE ' + p.path.map((id) => NODE_LABEL[id] || id).join(' › ') : p ? 'NO SAFE ROUTE' : 'ROUTE --';
    plCost.textContent = p && p.path ? `COST ${p.cost.toFixed(0)} s · ${p.energyWh.toFixed(1)} Wh · BATTERY ${((S.battWh ?? 111) / 1.11).toFixed(0)} % · ${p.why}` : '--';
    const rej = snap.rejected.slice(-3);
    plRej.forEach((el, i) => {
      const r = rej[i];
      el.innerHTML = r ? `✗ ${EDGE_NAME[r.edge] ?? r.edge} · ${r.reason}` : '&nbsp;';
    });
    const lg = S.log.slice(-2);
    plLog.forEach((el, i) => {
      el.textContent = lg[i] ? lg[i].text : '\u00a0';
    });
  };
  const updateSurvivors = () => {
    if (!S.victims.length && snapSeen.size) {
      snapSeen.clear();
      snapPending.clear();
      for (const r of vRows) {
        r.cv.getContext('2d').clearRect(0, 0, 64, 36);
        delete r.cv.dataset.snap;
      }
    }
    for (const r of vRows) {
      const v = S.victims.find((x) => x.id === r.id);
      const txt = v ? `${r.id} · FL ${v.floor} · ${v.distDoor.toFixed(1)} ± ${v.err.toFixed(1)} m · ${v.ev ? v.ev.score.toFixed(2) : ''}` : `${r.id} · not yet located`;
      if (r.tx.textContent !== txt) {
        r.tx.textContent = txt;
        // v3.1 item 9: evidence bar, one segment per sensor (height = score); thermal/CO2/mic are proposed hardware
        const g = r.ev.getContext('2d');
        g.clearRect(0, 0, 128, 20);
        if (v && v.ev) {
          const e = v.ev;
          [e.cam, e.therm, e.co2, e.mic].forEach((q, k) => {
            g.fillStyle = k === 0 ? C.ink : C.or;
            g.globalAlpha = 0.25;
            g.fillRect(k * 32 + 1, 0, 30, 20);
            g.globalAlpha = 1;
            g.fillRect(k * 32 + 1, 20 - 20 * q, 30, 20 * q);
          });
          r.row.title = `${r.id} evidence ${e.score.toFixed(2)} (${e.ok ? 'CONFIRMED' : 'weak'}) · camera ${(e.cam * 100).toFixed(0)} % · thermal ΔT ${e.dT.toFixed(1)} K · CO2 ${e.ppm.toFixed(0)} ppm · mic SNR ${e.snr.toFixed(0)} dB · thermal camera, CO2 sensor and microphone are PROPOSED HARDWARE`;
        } else r.row.title = '';
      }
      r.row.style.color = v ? C.ink : C.mute;
      if (v && !snapSeen.has(r.id)) {
        snapSeen.add(r.id);
        snapPending.add(r.id);
      }
    }
    const o2 = S.o2.state === 'carried' ? `OXYGEN MODULE (PROPOSED) · CARRIED ${O2.massKg} kg` : 'OXYGEN DELIVERED TO V3 ✓';
    if (o2Row.textContent !== o2) o2Row.textContent = o2;
  };

  // ------------------------------------------------------------ labels
  const pv = new THREE.Vector3();
  const project = (v, cam = camera) => {
    pv.copy(v).project(cam);
    if (pv.z > 1) return null;
    return [(pv.x * 0.5 + 0.5) * W, (-pv.y * 0.5 + 0.5) * H];
  };
  const SAFE = {x0: 340, x1: 1262, y0: 140, y1: 778};
  const drawLabels = (alpha) => {
    const placed = [];
    const c = project(root.localToWorld(new THREE.Vector3())) || [800, 450];
    for (const co of [...callouts].sort((p, q) => p.pri - q.pri)) {
      const [obj, local] = robot.anchors[co.key];
      const p = alpha > 0.01 ? project(obj.localToWorld(new THREE.Vector3(...local))) : null;
      let show = !!p && p[0] > SAFE.x0 && p[0] < SAFE.x1 && p[1] > SAFE.y0 && p[1] < SAFE.y1;
      if (show) {
        if (!co.w) {
          co.w = co.d.offsetWidth;
          co.h = co.d.offsetHeight;
        }
        let dx = p[0] - c[0];
        let dy = p[1] - c[1];
        const n = Math.hypot(dx, dy) || 1;
        dx /= n;
        dy /= n;
        const r = 70 + co.pri * 16;
        const ly = clamp(p[1] + dy * r * 0.8 - co.h / 2, SAFE.y0, SAFE.y1 - co.h);
        const lx = clamp(dx < 0 ? p[0] + dx * r - co.w : p[0] + dx * r, SAFE.x0, SAFE.x1 - co.w);
        const b = [lx - 4, ly - 3, lx + co.w + 4, ly + co.h + 3];
        const pipBox = tog.pip.on && S.mode === 'rescue' ? [[PIP.x - 4, PIP.y - 22, PIP.x + PIP.w + 4, PIP.y + PIP.h + 4]] : [];
        if ([...placed, ...pipBox].some((q) => !(b[2] < q[0] || b[0] > q[2] || b[3] < q[1] || b[1] > q[3]))) show = false;
        else {
          placed.push(b);
          co.d.style.left = `${lx}px`;
          co.d.style.top = `${ly}px`;
          co.ln.setAttribute('points', `${p[0]},${p[1]} ${dx < 0 ? lx + co.w : lx},${ly + co.h / 2}`);
          co.dot.setAttribute('cx', p[0]);
          co.dot.setAttribute('cy', p[1]);
        }
      }
      const o = show ? alpha : 0;
      co.d.style.opacity = co.ln.style.opacity = co.dot.style.opacity = o;
    }
  };
  const drawTags = (on) => {
    const found = ['found', 'report'].includes(S.auto);
    for (const tg of TAGS) {
      if (tg.victim !== undefined) {
        const loc = (S.victims || []).some((v) => v.id === `V${tg.victim + 1}`) || (found && !S.victims);
        tg.d.lastChild.textContent = loc ? 'LOCATED · position sent' : 'not yet detected';
        tg.d.style.background = loc ? C.or : C.ink;
      }
      const p = on ? project(tg.p) : null;
      let show = !!p && p[0] > SAFE.x0 + 40 && p[0] < SAFE.x1 - 40 && p[1] > SAFE.y0 + 30 && p[1] < SAFE.y1;
      if (show && tog.pip.on && S.mode === 'rescue' && p[0] > PIP.x - 90 && p[1] > PIP.y - 10) show = false;
      tg.d.style.opacity = show ? 1 : 0;
      if (show) {
        tg.d.style.left = `${p[0]}px`;
        tg.d.style.top = `${p[1]}px`;
      }
    }
  };

  // ------------------------------------------------------------ frame
  const cam = {...VIEWS.hero, x: S.x};
  let peak = 0;
  let lastMode = S.mode;
  let lastAuto = S.auto;
  let frameNo = 0;
  let last = performance.now();
  // ------------------------------------------------------------ v3.1 fixed-step tick (core.js), paced by the frames
  const MAX_TICKS = 40; // per rendered frame; a slower frame simply advances less sim time
  let acc = 0;
  let jumpR = true; // the render side saw a restart / jump this frame (camera snap, map reset)
  core.onReset = () => {
    jumpR = true;
    acc = 0;
  };
  const yes = (b) => (b ? `<span style="color:${C.ok}">PASS</span>` : `<span style="color:${C.or}">FAIL</span>`);
  const frame = (now) => {
    // v3.1: while a trial batch runs the live view holds (the workers get the CPU; AUTO quality must not drop)
    if (trialsBusy) {
      last = now;
      requestAnimationFrame(frame);
      return;
    }
    const ms = Math.max(0, now - last);
    const dt = Math.min(0.05, ms / 1000);
    last = now;
    frameNo++;
    // AUTO quality: step down a tier after 2 s of slow frames (never back up)
    ftAvg = ftAvg * 0.95 + Math.min(200, ms) * 0.05;
    if (autoQ && T > 3) {
      slowT = ftAvg > 24 ? slowT + dt : 0;
      if (slowT > 2 && tier !== 'LOW') {
        applyTier(tier === 'HIGH' ? 'MED' : 'LOW');
        slowT = 0;
        ftAvg = 16;
      }
    }
    T += dt;
    const prevX = S.x;
    const want = S.mode === 'rescue';
    const solidsKey = want ? 'rescue' : S.mode === 'crawl' ? 'testbay' : 'none';
    // manual crawl: the block strip is laid 0.9 m ahead of the robot (level crawling first, then the blocks)
    const moveStrip = solidsKey === 'testbay' && (solidsKey !== lastSolids || S.jump || S.x > tbX + 3);
    if (solidsKey !== lastSolids || moveStrip) {
      lastSolids = solidsKey;
      if (moveStrip) {
        tbX = S.x + 0.9;
        world.testbay.position.x = tbX - 0.4;
      }
      setSolids(want ? BOXES : solidsKey === 'testbay' ? testbayAt(tbX) : []);
    }
    inWorld = want;
    world.root.visible = want;
    world.testbay.visible = solidsKey === 'testbay';
    ground.visible = grid.visible = !want;
    scene.background = want ? skyBg : studioBg;
    scene.fog = want ? hazeFog : studioFog;
    // v3.1: fixed-step physics on the sim clock (tick() below). Speed only changes how many ticks a frame runs, so the
    // same seed gives the same run at any speed, paused or not, and the 100-trial batch runs the very same ticks.
    const o = {hl: {}, xray: eased('xray')};
    core.inWorld = want;
    if (S.jump || !S.sense) core.resetRun();
    if (!paused) {
      acc += Math.min(dt * speed, MAX_TICKS * TICK);
      while (acc >= TICK - 1e-9) {
        core.tick();
        acc -= TICK;
      }
    }
    const ex = eased('explode', 1.1);
    const flying = S.alt > 0.002;
    const j1Moving = S.legs.some((l, i) => Math.abs(l.j1 - (S._j1 ? S._j1[i] : l.j1)) > 1e-3);
    const j2Moving = S.legs.some((l, i) => Math.abs(l.j2 - (S._j2 ? S._j2[i] : l.j2)) > 1e-3);
    S._j2 = S.legs.map((l) => l.j2);
    S._j1 = S.legs.map((l) => l.j1);
    const LD = core.lastLD;
    const ld = LD.j2;
    robot.pose(S, {...o, explode: ex});
    root.updateMatrixWorld(true);
    const found = S.mode === 'rescue' ? VICTIMS.map((v) => (S.victims.some((x) => x.id === v.id) ? 1 : 0)) : 0;
    world.update(T, found, S.mT);
    robot.setO2(S.o2.state === 'carried');

    // LiDAR in 3D
    const rays = eased('rays', 0.4) * (1 - ex);
    const sweepA = sc.a;
    const frO = sc.front;
    const m = S.sense.m;
    drawScan3D(vizTop, sc.T, 4, sc.top, sweepA, () => vizTop.color);
    drawScan3D(vizFront, sc.F, 5, frO, sweepA + 1.3, (i) => {
      const dx = sc.F[i * 5] - frO.x;
      const y = sc.F[i * 5 + 1];
      if (sc.Fk[i] === 'floor') return dx > 0.05 && dx < RULES.look ? vizFront.color : greyC;
      if (dx > 0.05 && dx < RULES.look) return y > frO.y + 0.005 ? blueC : orC;
      return vizFront.color;
    });
    for (const v of [vizTop, vizFront]) {
      v.points.visible = v.fan.visible = v.sweep.visible = rays > 0.02;
      v.points.material.opacity = rays;
      v.fan.material.opacity = 0.16 * rays;
      v.sweep.material.opacity = 0.9 * rays;
    }

    // director: hands-off -> pick the view for the phase
    if (autoCam && T - lastTouch > 25 && S.mode === 'rescue') {
      const want = DIRECTOR[S.state] ?? 'hero';
      if (view !== want) {
        view = want;
        Object.assign(off, {az: 0, el: 0, k: 1});
      }
    }
    // camera
    const v = lookCam ? {fixed: true, ...lookCam} : VIEWS[view];
    const k = lookCam ? 1 : 1 - Math.exp(-dt / 0.45);
    const jump = jumpR || Math.abs(S.x - prevX) > 1;
    cam.x += (S.x - cam.x) * (jump ? 1 : k);
    cam.az += wrap(v.az + off.az - cam.az) * k;
    cam.el += (clamp(v.el + off.el, -10, 85) - cam.el) * k;
    cam.d += (v.d * off.k * (1 + ex * 0.25) - cam.d) * k;
    let tx;
    let ty;
    let tz;
    if (v.follow) {
      const [obj, l] = robot.anchors[v.follow];
      const w = obj.localToWorld(new THREE.Vector3(...l));
      cam.f = cam.f && !jump ? cam.f.lerp(w, k) : w;
      ({x: tx, y: ty, z: tz} = cam.f);
    } else if (v.fixed) {
      cam.f = null;
      cam.fl = (cam.fl ?? S.floorY) + (S.floorY - (cam.fl ?? S.floorY)) * (jump ? 1 : k);
      const fy = v.y + (v.floorRel ? cam.fl : 0);
      cam.ty = fy;
      tx = v.followX ? cam.x : v.x;
      ty = fy;
      tz = v.z;
    } else {
      cam.f = null;
      const baseY = v.followY ? root.position.y : S.floorY + S.alt * 0.7;
      cam.ty = (cam.ty ?? v.ty) + (v.ty + baseY + ex * 0.25 - (cam.ty ?? v.ty)) * k;
      tx = cam.x + v.tx;
      ty = cam.ty;
      tz = v.tz;
    }
    const az = cam.az * D2R;
    const el2 = cam.el * D2R;
    camera.position.set(tx + cam.d * Math.cos(el2) * Math.sin(az), ty + cam.d * Math.sin(el2), tz + cam.d * Math.cos(el2) * Math.cos(az));
    camera.lookAt(tx, ty, tz);
    camera.updateMatrixWorld();
    if (inWorld) {
      // low afternoon sun from the open (camera) side, so light reaches under the slabs
      sun.target.position.set(root.position.x + 0.5, root.position.y - 0.4, 0);
      sun.position.set(root.position.x - 2.2, root.position.y + 3.0, 4.8);
    } else {
      sun.target.position.set(root.position.x + 0.5, 0, 0);
      sun.position.set(root.position.x - 1.8, 4.6, 2.6);
    }
    sun.target.updateMatrixWorld();
    renderer.setScissorTest(false);
    renderer.setViewport(0, 0, W, H);
    renderer.render(scene, camera);
    renderInfo = {calls: renderer.info.render.calls, triangles: renderer.info.render.triangles};

    // onboard camera
    const pipOn = !!tog.pip.on && S.mode === 'rescue' && detailsOn;
    pipEl.style.display = pipHead.style.display = pipCls.style.display = pipOn ? 'block' : 'none';
    let det = null;
    if (pipOn) {
      const cp = wp('camera');
      const fwd = new THREE.Vector3(1, 0, 0).applyQuaternion(root.quaternion);
      fwd.y -= 0.12;
      camBot.position.copy(cp).add(new THREE.Vector3(0.01, 0, 0));
      camBot.lookAt(cp.clone().add(fwd));
      camBot.updateMatrixWorld();
      const fanVis = [vizTop.fan.visible, vizFront.fan.visible];
      vizTop.fan.visible = vizFront.fan.visible = vizTop.sweep.visible = vizFront.sweep.visible = false;
      robot.root.visible = false;
      renderer.setScissorTest(true);
      renderer.setScissor(PIP.x, H - PIP.y - PIP.h, PIP.w, PIP.h);
      renderer.setViewport(PIP.x, H - PIP.y - PIP.h, PIP.w, PIP.h);
      renderer.render(scene, camBot);
      renderer.setScissorTest(false);
      renderer.setViewport(0, 0, W, H);
      // a still of the onboard camera for each survivor, taken the frame after it was located
      if (snapPending.size) {
        const pr = renderer.getPixelRatio();
        for (const id of [...snapPending]) {
          const r = vRows.find((x) => x.id === id);
          r.cv.getContext('2d').drawImage(renderer.domElement, PIP.x * pr, PIP.y * pr, PIP.w * pr, PIP.h * pr, 0, 0, 64, 36);
          r.cv.dataset.snap = '1';
          snapPending.delete(id);
        }
      }
      robot.root.visible = true;
      vizTop.fan.visible = vizTop.sweep.visible = fanVis[0];
      vizFront.fan.visible = vizFront.sweep.visible = fanVis[1];
      const ai = S.sense.ai;
      if (ai.person > 0.3) {
        const b = world.victimBox;
        let x0 = 1e9;
        let y0 = 1e9;
        let x1 = -1e9;
        let y1 = -1e9;
        let ok = true;
        for (let c = 0; c < 8; c++) {
          pv.set(c & 1 ? b.max.x : b.min.x, c & 2 ? b.max.y : b.min.y, c & 4 ? b.max.z : b.min.z).project(camBot);
          if (pv.z > 1) ok = false;
          x0 = Math.min(x0, pv.x);
          x1 = Math.max(x1, pv.x);
          y0 = Math.min(y0, pv.y);
          y1 = Math.max(y1, pv.y);
        }
        if (ok) det = {l: PIP.x + (clamp(x0, -1, 1) * 0.5 + 0.5) * PIP.w, r: PIP.x + (clamp(x1, -1, 1) * 0.5 + 0.5) * PIP.w, t: PIP.y + (-clamp(y1, -1, 1) * 0.5 + 0.5) * PIP.h, b: PIP.y + (-clamp(y0, -1, 1) * 0.5 + 0.5) * PIP.h};
      }
      // v3.1 item 7: the seeded false positive (a coat on the rubble) gets its own box in the camera view
      if (ai.fp) det = {l: PIP.x + 0.42 * PIP.w, r: PIP.x + 0.6 * PIP.w, t: PIP.y + 0.5 * PIP.h, b: PIP.y + 0.8 * PIP.h};
      const imp = ai.imp;
      pipCls.textContent = imp === null ? 'MOBILENETV2 · PAUSED IN FLIGHT' : imp >= 0.5 ? `MOBILENETV2 · IMPASSABLE ${(imp * 100).toFixed(0)} %` : `MOBILENETV2 · DRIVEABLE ${((1 - imp) * 100).toFixed(0)} %`;
      pipCls.style.background = imp !== null && imp >= RULES.impGate ? C.or : 'rgba(29,33,38,.82)';
    }
    if (det && det.r - det.l > 4) {
      const pc = S.sense.ai.fp ?? S.sense.ai.person;
      const strong = pc >= RULES.personGate;
      Object.assign(detBox.style, {left: `${det.l}px`, top: `${det.t}px`, width: `${det.r - det.l}px`, height: `${det.b - det.t}px`, opacity: 1, borderStyle: strong ? 'solid' : 'dashed'});
      Object.assign(detLbl.style, {left: `${det.l - 2}px`, top: `${det.t - 16}px`, opacity: 1});
      detLbl.textContent = S.sense.ai.fp ? `person? ${(pc * 100).toFixed(0)} %${strong ? ' · 2ND LOOK' : ' · REJECTED'}` : `person ${(pc * 100).toFixed(0)} %`;
    } else detBox.style.opacity = detLbl.style.opacity = 0;

    // ------------------------------------------------------------ sensors (only the robot's own hardware)
    // sensors: computed in tick() on the sim clock
    const sdt = paused ? 0 : dt * speed;
    const {gnss: gV, baro: bV, odo: odoV, batt: battV, pos: posSrc} = S.sensors;
    const eul = S.eul;
    const grounded = S.alt < 0.002;
    const lockedNow = Array.isArray(S.lockWheels) && S.lockWheels.some(Boolean);

    // parts glow while they work (and the one picked in the sensors strip)
    const pulse = 0.7 + 0.3 * Math.sin(T * 6);
    const gl = {};
    gl.lidar = gl.lidarF = 0.3 + 0.15 * Math.sin(T * 14);
    gl.camera = gl.jetson = S.sense.ai.imp !== null ? 0.55 * pulse : 0.1;
    gl.gnss = gV.fix === '3D' ? 0.55 : gV.sats > 0 && Math.sin(T * 8) > 0 ? 0.4 : 0;
    gl.fc = flying || Math.abs(eul.roll) > 3 || Math.abs(eul.pitch) > 3 ? 0.75 * pulse : 0.15;
    gl.enc = Math.abs(odoV.rpm[0]) > 4 ? 0.6 * pulse : 0;
    gl.servoA = j1Moving ? 0.8 * pulse : 0;
    gl.servoB = j2Moving ? 0.8 * pulse : 0;
    gl.pico = j1Moving || j2Moving || Math.abs(odoV.rpm[0]) > 4 ? 0.5 : 0.1;
    gl.battery = battV.I > 10 ? 0.75 * pulse : 0;
    gl.esc = gl.motor = gl.prop = S.legs.some((l) => l.thr > 0.05) ? 0.7 * pulse : 0;
    gl.pi = S.sense.dec.action !== 'DRIVE' ? 0.6 * pulse : 0.15;
    if (focusKey && T - focusT < 5) gl[focusKey] = 0.6 + 0.4 * Math.sin(T * 10);
    for (const key of robot.glowKeys) robot.glow(key, gl[key] ?? 0);

    // 3D overlays: balance triangle + CG while crawling, the ceiling opening when flying up is chosen
    const showSup = detailsOn && S.node === 'gait' && grounded;
    supLine.visible = cgDot.visible = showSup;
    if (showSup) {
      const sup = placer.support(S);
      const sp = placer.supports();
      const yG = Math.min(...sp.slice(0, 4).map((q) => q.p.y)) + 0.012;
      const pos = supGeo.attributes.position.array;
      const h = sup.hull.length ? sup.hull : [[0, 0]];
      for (let k = 0; k < 4; k++) {
        const q = h[Math.min(k, h.length - 1)];
        pos.set([q[0], yG, q[1]], k * 3);
      }
      supGeo.setDrawRange(0, Math.min(4, h.length));
      supGeo.attributes.position.needsUpdate = true;
      const col = sup.margin >= 0.01 ? C.ok : sup.margin >= 0 ? C.ink : C.or;
      supLine.material.color.set(col);
      cgDot.material.color.set(col);
      cgDot.position.set(sup.cg[0], yG, sup.cg[1]);
    }
    if (S.ekf && inWorld) {
      const el2 = ellipse(S.ekf);
      ellLine.visible = detailsOn;
      ellLine.position.set(root.position.x, (S.floorY ?? 0) + 0.012, root.position.z);
      ellLine.scale.set(Math.max(0.02, el2.ax), 1, Math.max(0.02, el2.az));
    } else ellLine.visible = false;
    openLine.visible = detailsOn && inWorld && S.floorY < 0.5 && (S.sense.dec.action === 'FLY UP' || ['blocked', 'align', 'lift'].includes(S.auto));

    // ------------------------------------------------------------ console
    const {ai, dec} = S.sense;
    const spd = speed !== 1 ? ` · ${fmtSpeed(speed)}` : '';
    if (S.mode === 'rescue') status.textContent = `RESCUE · ${STATES[S.state]?.[0] ?? ''} · ${S.msg}${spd}${paused ? ' · PAUSED' : ''}`;
    else status.textContent = `${MODES[S.mode].label} · ${S.msg} · TEST BAY${spd}${paused ? ' · PAUSED' : ''}`;
    for (const [mk, r] of Object.entries(modeRows)) r.classList.toggle('on', mk === S.mode);
    stRows.forEach((r, i) => {
      r.classList.toggle('on', S.mode === 'rescue' && i === S.state);
      r.classList.toggle('done', S.mode === 'rescue' && i < S.state);
      r.style.opacity = S.mode === 'rescue' ? 1 : 0.45;
    });
    const setAI = (blk, p, gate, idle) => {
      if (p === null) {
        blk.val.textContent = idle;
        blk.val.style.color = C.mute;
        blk.bar.firstChild.style.width = '0%';
        return;
      }
      blk.val.textContent = `${(p * 100).toFixed(1)} %`;
      blk.val.style.color = p >= gate ? C.or : C.ink;
      blk.bar.firstChild.style.width = `${p * 100}%`;
      blk.bar.firstChild.style.background = p >= gate ? C.or : C.ink;
    };
    setAI(aiImp, ai.imp, RULES.impGate, 'PAUSED');
    setAI(aiPer, inWorld ? ai.fp ?? ai.person : null, RULES.personGate, '--');
    aiImp.nt.textContent = ai.imp === null ? 'PAUSED WHILE TRANSFORMING / FLYING' : ai.imp >= RULES.impGate ? '≥ 85 % → HALT + TRANSFORM' : 'FYP1 MODEL · GATE 85 %';
    aiPer.nt.textContent = ai.fp ? (ai.fp >= RULES.personGate ? 'STOPPED · SECOND LOOK BEFORE LOGGING [A]' : 'SECOND LOOK BELOW GATE · FALSE POSITIVE REJECTED') : ai.person >= RULES.personGate && inWorld ? `≥ 80 % → STOP · LOCATE · ALERT (${(ai.vis * 100).toFixed(0)} % OF BODY IN VIEW)` : `FYP2 ADDITION · GATE 80 % · ${(ai.vis * 100).toFixed(0)} % OF BODY IN VIEW`;

    // decision tree
    const busy = flying ? 'IN FLIGHT' : ai.imp === null ? 'TRANSFORMING' : null;
    actEl.textContent = busy ?? dec.action;
    actEl.style.color = !busy && dec.action === 'DRIVE' ? C.ok : C.or;
    const r = dec.rules;
    const upper = S.sense.upper;
    const nearTxt = isFinite(r.near.v) ? `${r.near.v.toFixed(2)} m AHEAD · ACT AT ≤ ${r.near.at.toFixed(2)} m` : 'NOTHING IN THE NEXT 2 m';
    why.textContent = busy
      ? flying
        ? `ALT ${(S.floorY + S.alt).toFixed(2)} m · ${S.auto === 'scanwin' ? 'SCANNING THE WINDOW ON FLOOR ' + S.winK : S.auto === 'climb' ? 'CLIMBING THE FAÇADE' : upper && upper.flat ? 'FLOOR FLAT ✓ → LAND' : 'FLYING'}`
        : `SERVOS MOVING · ${S.msg}`
      : dec.action === 'CROUCH UNDER'
        ? `GAP ${m.gap.toFixed(3)} < DRIVE ${(HT.drive + RULES.margin).toFixed(3)} · ≥ CROUCH ${(HT.crouch + RULES.margin).toFixed(3)}`
        : dec.action === 'STOP · VICTIM'
          ? 'PERSON CONFIRMED · HOLD + REPORT POSITION'
          : nearTxt;
    const cm = (v) => `${(v * 100).toFixed(1)} cm`;
    const val = {
      person: inWorld ? `${(r.person.v * 100).toFixed(0)} %` : '—',
      step: cm(r.step.v),
      gap: r.gap.v === null ? 'none' : `${r.gap.v.toFixed(2)} m`,
      crawl: cm(r.crawl.v),
      imp: r.imp.v === null ? 'paused' : `${(r.imp.v * 100).toFixed(0)} %`,
      open: r.open.v === null ? 'none' : `${r.open.v.toFixed(2)} m`,
      over: r.over.v === null ? '—' : `${r.over.v.toFixed(2)} m`,
      scout: '',
    };
    const lastNode = {drive: 'step', crouch: 'gap', person: 'person', crawl: 'crawl', open: 'open', over: 'over', scout: 'scout', imp: 'imp', gap: 'gap'}[dec.branch[dec.branch.length - 1]];
    for (const t of TREE) {
      t.v.textContent = val[t.id];
      const lit = !busy && (dec.branch.includes(t.id) || (t.id === 'step' && dec.branch.includes('drive')) || (t.id === 'imp' && dec.branch.includes('tall')));
      t.el.classList.toggle('on', lit);
      t.el.classList.toggle('act', lit && t.id === lastNode);
    }

    // legs & balance
    S.legs.forEach((l, i) => {
      const rr = legRows[i];
      rr[1].textContent = `${l.j1.toFixed(0)}°`;
      rr[2].textContent = `${l.j2.toFixed(0)}°`;
      rr[3].textContent = LD.j1[i].toFixed(1);
      rr[4].textContent = LD.j2[i].toFixed(1);
      rr[3].style.color = LD.j1[i] > 45 ? C.or : C.ink;
      rr[4].style.color = LD.j2[i] > 45 ? C.or : C.ink;
    });
    const mx = Math.max(...LD.j1, ...LD.j2);
    if (S.mode !== lastMode || jumpR) {
      peak = 0;
      placer.resetScrub();
      lastMode = S.mode;
      drawMap(true);
    }
    if (!paused && T > 1.5) peak = Math.max(peak, mx);
    loadVal.textContent = `${peak.toFixed(1)} kg·cm`;
    loadVal.style.color = peak > 45 ? C.or : C.ink;
    if (S.node === 'gait' && grounded) {
      const mg = placer.support(S).margin;
      marginVal.textContent = `${(mg * 1000).toFixed(0)} mm${mg < 0 ? ' · ROCKING' : ''}`;
      marginVal.style.color = mg >= 0.01 ? C.ok : mg >= 0 ? C.ink : C.or;
    } else {
      marginVal.textContent = '— (crawl only)';
      marginVal.style.color = C.mute;
    }
    wheelsVal.textContent = !grounded ? 'IN THE AIR' : lockedNow ? 'LOCKED · USED AS FEET' : 'FREE · ROLLING';
    scrubVal.textContent = `${(placer.scrub * 1000).toFixed(1)} mm`;
    S.ld = LD.j2;
    S.peak = peak;
    S.scrubMM = placer.scrub * 1000;
    S.ldAll = LD;

    // sensors strip
    const e = S.x - ORIGIN.x;
    const lon = ORIGIN.lon + e / (R_EARTH * Math.cos(ORIGIN.lat * D2R)) / D2R;
    const lq = S.rnd.on ? `σ ${(REAL.lidarSigma.v * 100).toFixed(0)} cm [A] · ${(100 * (S.sense.m.valid ?? 1)).toFixed(0)} % RETURNS` : 'IDEAL · NO NOISE';
    if (lidQ.textContent !== lq) lidQ.textContent = lq;
    lidQ.style.color = S.rnd.on && (S.sense.m.valid ?? 1) < REAL.slowScan.v ? C.or : C.mute;
    SN.gnss.v.textContent = gV.fix === '3D' ? `${gV.degraded ? 'DEGRADED FIX · WINDOW' : '3D FIX'} · ${gV.sats} SAT · HDOP ${gV.hdop}` : `NO FIX · ${gV.sats} SAT · INDOORS`;
    SN.imu.v.textContent = `ROLL ${eul.roll.toFixed(1)}° · PITCH ${eul.pitch.toFixed(1)}°`;
    SN.baro.v.textContent = `${bV.hPa.toFixed(2)} hPa · ${bV.alt >= 0 ? '+' : ''}${bV.alt.toFixed(2)} m · FLOOR ${floorOf(bV.alt)}`;
    const rpm = (odoV.rpm.reduce((s2, v2) => s2 + Math.abs(v2), 0) / 4) * (sdt > 0 ? 1 : 0);
    SN.enc.v.textContent = !grounded ? `IN THE AIR · ODO ${odoV.dist.toFixed(2)} m` : lockedNow ? `LOCKED (CRAWL) · ODO ${odoV.dist.toFixed(2)} m` : `${rpm.toFixed(0)} rpm · N20 ${(rpm * P.gear).toFixed(0)} · ODO ${odoV.dist.toFixed(2)} m`;
    SN.batt.v.textContent = `${battV.V.toFixed(1)} V · ${battV.I.toFixed(1)} A · ${(battV.pct * 100).toFixed(0)} %${battV.pct < REAL.reserve.v ? ' · LAND' : ''}`;
    const vHist = core.vHist;
    if (frameNo % 4 === 0 && vHist.length > 1) {
      const vc = vSpark.getContext('2d');
      vc.clearRect(0, 0, 104, 44);
      let lo = Infinity;
      let hi = -Infinity;
      for (const [, v, o] of vHist) {
        lo = Math.min(lo, v);
        hi = Math.max(hi, o);
      }
      if (hi - lo < 0.4) lo = hi - 0.4;
      const sx = (t) => 104 - ((S.mT - t) / 40) * 104;
      const sy = (v) => 40 - ((v - lo) / (hi - lo)) * 36;
      vc.lineWidth = 2;
      vc.strokeStyle = C.faint;
      vc.beginPath();
      vHist.forEach(([t, , o], k) => (k ? vc.lineTo(sx(t), sy(o)) : vc.moveTo(sx(t), sy(o))));
      vc.stroke();
      vc.strokeStyle = C.or;
      vc.beginPath();
      vHist.forEach(([t, v], k) => (k ? vc.lineTo(sx(t), sy(v)) : vc.moveTo(sx(t), sy(v))));
      vc.stroke();
    }
    const e95 = S.ekf ? ellipse(S.ekf) : {ax: 0, az: 0};
    SN.pos.v.textContent = `${gV.fix === '3D' ? 'EKF · GNSS' : 'EKF · DEAD RECKONING'} · ±${Math.max(e95.ax, e95.az).toFixed(2)} m (95 %)`;
    SN.gnss.el.classList.toggle('live', gV.fix === '3D');
    SN.imu.el.classList.toggle('live', gl.fc > 0.2);
    SN.baro.el.classList.toggle('live', flying);
    SN.enc.el.classList.toggle('live', gl.enc > 0);
    SN.batt.el.classList.toggle('live', battV.I > 10);
    if (frameNo % TIERS[tier].redraw === 0) {
      // artificial horizon
      const hc = horizon.getContext('2d');
      hc.clearRect(0, 0, 88, 44);
      hc.save();
      hc.translate(44, 22);
      hc.rotate(-eul.roll * D2R);
      hc.fillStyle = '#c9b79a';
      hc.fillRect(-80, eul.pitch * 1.2, 160, 60);
      hc.strokeStyle = C.ink;
      hc.lineWidth = 2;
      hc.beginPath();
      hc.moveTo(-80, eul.pitch * 1.2);
      hc.lineTo(80, eul.pitch * 1.2);
      hc.stroke();
      hc.restore();
      hc.strokeStyle = C.or;
      hc.lineWidth = 3;
      hc.beginPath();
      hc.moveTo(28, 22);
      hc.lineTo(60, 22);
      hc.stroke();
    }

    // victim report: doorway GNSS fix + the offset measured indoors (report eq. 10-11) + the floor from the barometer
    const vE = SCN.victim.x - ORIGIN.x;
    const vLon = ORIGIN.lon + vE / (R_EARTH * Math.cos(ORIGIN.lat * D2R)) / D2R;
    const vLat = ORIGIN.lat - SCN.victim.z / R_EARTH / D2R;
    toast.style.opacity = S.auto === 'report' && S.mode === 'rescue' ? 1 : 0;
    toast.innerHTML = S.report && S.report.fail
      ? `⚠ ${S.report.fail} · HOLDING POSITION<span>${S.log.slice(-2).map((l) => l.text).join(' · ')}</span>`
      : `✚ ${S.victims.length} SURVIVORS LOCATED · OXYGEN ${S.o2.state === 'delivered' ? 'DELIVERED' : 'NOT DELIVERED'}<span style="text-align:left;font-size:9.5px">${insarag(S).join('<br>')}</span><span>${S.log.filter((l) => /✗/.test(l.text)).length} ROUTES REJECTED · DOORWAY GNSS FIX + ODOMETRY + BAROMETER FLOOR · INSARAG-STYLE MARKING [S]</span>`;

    updateSurvivors();
    if (tabPref !== null && T - tabPrefT > 20) tabPref = null;
    const showLegs = (tabPref ?? (S.mode !== 'rescue' || S.node === 'gait' ? 'legs' : 'planner')) === 'legs';
    for (const el of plG) el.style.display = showLegs ? 'none' : '';
    for (const el of lgG) el.style.display = showLegs ? '' : 'none';
    bpHead.lastChild.nodeValue = showLegs ? 'LEGS & BALANCE' : 'ROUTE PLANNER';
    bpNote.textContent = 'P · SWITCH';
    for (const vk of VIEW_KEYS) btn[vk].classList.toggle('on', vk === view);
    for (const t of Object.keys(tog)) btn[t].classList.toggle('on', !!tog[t].on);
    btn.auto.classList.toggle('on', autoCam && T - lastTouch > 25);
    if (document.activeElement !== speedEl) speedEl.value = Math.log2(speed);
    speedVal.textContent = fmtSpeed(speed);
    btn.quality.lastChild.textContent = `QUALITY ${autoQ ? 'AUTO' : tier}`;
    let rl = `${S.realism.on ? 'REALISM ON · SEEDED NOISE' : 'REALISM OFF · IDEAL SENSORS'} · SEED ${S.realism.seed} · N / G`;
    // v3.1 item 5/6: wind at the façade and ground effect, shown while they act
    if (S.realism.on && Math.abs(S.windV || 0) > 0.05) rl += ` · WIND ${S.windV.toFixed(1)} m/s · DRIFT ${((S.wz || 0) * 100).toFixed(0)} cm · TILT ${(S.tilt || 0).toFixed(0)}°`;
    if ((S.ge || 1) > 1.005) rl += ` · GROUND EFFECT +${((S.ge - 1) * 100).toFixed(0)} % THRUST`;
    if (realEl.textContent !== rl) realEl.textContent = rl;
    const lnk = S.comms;
    const lk = !lnk || S.mode !== 'rescue' ? '' : lnk.rssi === null ? `LINK · IDEAL · ${lnk.sent.length} SENT` : `LINK ${lnk.up ? 'UP' : 'DOWN'} · ${lnk.rssi.toFixed(0)} dBm · ${lnk.walls} WALL${lnk.walls === 1 ? '' : 'S'} · ${lnk.floors} FLOOR${lnk.floors === 1 ? '' : 'S'} · ${lnk.queue.length} QUEUED · ${lnk.sent.length} SENT`;
    if (linkEl.textContent !== lk) linkEl.textContent = lk;
    linkEl.style.display = lk ? '' : 'none';
    linkEl.style.background = lnk && !lnk.up ? C.or : C.ink;
    realEl.style.background = S.realism.on ? C.or : C.ink;
    qualEl.textContent = `QUALITY ${tier}${autoQ ? ' · AUTO' : ''} · ${(1000 / ftAvg).toFixed(0)} FPS`;
    hint.style.opacity = !detailsOn && (T - hintT < 3 || nearCorner) ? 1 : 0;
    hint.style.pointerEvents = !detailsOn ? 'auto' : 'none';
    drawLabels(eased('labels', 0.5));
    drawTags(S.mode === 'rescue' && eased('labels', 0.5) < 0.5);
    if (frameNo % TIERS[tier].redraw === 0) {
      drawMap(false);
      drawProfile();
      drawPlanner();
    }
    jumpR = false;
    requestAnimationFrame(frame);
  };
  requestAnimationFrame(frame);
  window.SIM = {
    S,
    runHeadless: (seed, on, limit) => core.runHeadless(seed, on, limit),
    REAL, // read/override the realism table for checks (main thread only)
    core,
    batch: (o) => runBatch(o),
    // seek: run the live sim forward without rendering (until the predicate holds, or sec seconds)
    advance(sec, until = null) {
      core.inWorld = S.mode === 'rescue';
      if (core.inWorld && lastSolids !== 'rescue') {
        setSolids(BOXES); // no frame may have run yet (hidden tab)
        lastSolids = 'rescue';
      }
      const n = Math.round(sec / TICK);
      for (let k = 0; k < n && !(until && until(S)); k++) core.tick();
      jumpR = true; // snap the camera to where the robot is now
      return {mT: S.mT, auto: S.auto, floorY: S.floorY, x: S.x};
    },
    realism: (o) => setRealism(S, o),
    set(opts = {}) {
      if (opts.mode) setMode(S, opts.mode);
      if (opts.view) setView(opts.view);
      if ('paused' in opts) paused = !!opts.paused;
      if (opts.speed) speed = clampSpeed(opts.speed);
      if ('details' in opts) setDetails(!!opts.details);
      if (opts.quality) {
        autoQ = opts.quality === 'AUTO';
        applyTier(autoQ ? 'HIGH' : opts.quality);
      }
      for (const kk of Object.keys(tog))
        if (kk in opts) {
          tog[kk].on = opts[kk] ? 1 : 0;
          tog[kk].t = -99;
        }
    },
    loads: () => placer.loads(S),
    penetration,
    support: () => placer.support(S),
    minClearance: () => placer.minClearance(S),
    supports: () => placer.supports(),
    camPose: () => camPose(),
    settleInfo: () => placer.settleInfo(),
    footprint() {
      const c = [0, 1, 2, 3].map((i) => robot.propCentre(i));
      const xs = c.map((v) => v.x);
      const zs = c.map((v) => v.z);
      return {len: Math.max(...xs) - Math.min(...xs) + 2 * P.propR, wid: Math.max(...zs) - Math.min(...zs) + 2 * P.propR};
    },
    look(c) {
      lookCam = c;
    },
    info() {
      return {...renderInfo, tier, auto: autoQ, fps: 1000 / ftAvg, details: detailsOn, speed};
    },
    focus: (key) => focus(key),
    anchor: (key) => wp(key).toArray(),
    camTarget: () => (cam.f ? cam.f.toArray() : null),
    bbox() {
      const b = new THREE.Box3().setFromObject(root);
      return {min: b.min.toArray(), max: b.max.toArray()};
    },
  };
}
