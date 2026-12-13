// v4.0 robot state in 3D: position (x, z) on the plane, heading (yaw), height (y), joint angles, thrust, battery.
// v5.0: y is ABSOLUTE (multi-storey). The slab under the robot holds it up (site.groundAt); alt = height above it.
// A robot that drives its centre over a hole falls to the floor below: R.crash is set and the mission ends.
// Pose changes walk the v3.0 mode tree (kneel & flip, crouch): every servo moves at its rated speed.
//
//   drive ── kneel ── flipped ── flat ── spun ── air     (fly)
//     └── crouch                                         (crouch)
//
// Ground motion is skid-steer (non-holonomic: forward speed v + yaw rate w, eq. 12-14 of the FYP1 report).
// Flight is a quad X: velocity commands in x, z, y and yaw (holonomic), with acceleration limits; the body tilts
// with the acceleration like a real multirotor.
import {approach, clamp, D2R, wrapPi} from './lib.js';
import {LEGS, P} from './morph.js';
import {collides, FACT, groundAt, storeyOf} from './site.js';

const K = 90; // kneel swing (deg)
export const NODES = {
  drive: {parent: null, pose: () => ({k: 0, r: 90})},
  crouch: {parent: 'drive', pose: (i) => ({k: LEGS[i].fx * 60, r: 90})},
  kneel: {parent: 'drive', pose: (i) => ({k: LEGS[i].fx * K, r: 90})},
  flipped: {parent: 'kneel', pose: (i) => ({k: LEGS[i].fx * K, r: 0})},
  flat: {parent: 'flipped', pose: () => ({k: 0, r: 0})},
  spun: {parent: 'flat', pose: () => ({k: 0, r: 0}), thr: true},
  air: {parent: 'spun', pose: () => ({k: 0, r: 0}), thr: true, alt: true},
};
export const STEP_MSG = {
  'drive>kneel': 'KNEEL · WHEELS ROLL OUT, BODY ONTO ITS FEET',
  'kneel>flipped': 'FLIP · ARMS TO THRUSTER POSITION',
  'flipped>flat': 'LEVEL · PROPS FLAT',
  'flat>spun': 'SPIN UP ON ITS FEET',
  'spun>air': 'TAKE OFF',
  'air>spun': 'TOUCH DOWN ON ITS FEET',
  'spun>flat': 'SPIN DOWN',
  'flat>flipped': 'SWING ARMS DOWN',
  'flipped>kneel': 'FLIP ARMS BACK TO WHEELS',
  'kneel>drive': 'STAND UP · WHEELS ROLL IN',
  'drive>crouch': 'CROUCH · LEGS OUT 60°, BODY 10 CM LOWER',
  'crouch>drive': 'STAND UP FROM CROUCH',
};
const chain = (n) => {
  const c = [];
  for (let x = n; x; x = NODES[x].parent) c.unshift(x);
  return c;
};
export function nextNode(from, to) {
  if (from === to) return null;
  const a = chain(from);
  const b = chain(to);
  let i = 0;
  while (i < a.length && i < b.length && a[i] === b[i]) i++;
  return i < a.length ? a[a.length - 2] : b[i];
}

// [A] numbers of the v4.0 motion model (see README)
export const MOT = {
  vDrive: 1.0, // m/s (v3.x mode speed; N20 limit 2.09 m/s)
  vCrouch: 0.5,
  wMax: 1.1, // rad/s skid-steer yaw rate
  aDrive: 1.2, // m/s²
  vFly: 1.2, // m/s horizontal
  vClimb: 0.6, // m/s
  aFly: 1.5, // m/s²
  wFly: 1.4, // rad/s
  track: 0.3, // m between the left and right tyre contact lines
  pDrive: 28, // W drive (4 × N20 + electronics)
  pIdle: 14, // W electronics (Pi 5, LiDARs, camera)
  pHover: 440, // W hover: 3.9 kg on 4 × 14" props at ~9 g/W [A] — needs the thrust test (elec-1)
  wh: 111, // Wh: 6S 5000 mAh [A]
};

export function createRobot(start) {
  return {
    x: start.x,
    z: start.z,
    yaw: start.yaw,
    y: groundAt(start.x, start.z), // ABSOLUTE height of the lowest support point
    alt: 0, // height above the slab under the robot (flight)
    floorY: groundAt(start.x, start.z),
    v: 0, // forward speed (ground)
    w: 0, // yaw rate
    vel: [0, 0, 0], // world velocity in flight
    tilt: [0, 0], // pitch, roll (rad), drawn
    node: 'drive',
    goal: 'drive',
    to: null,
    msg: 'READY',
    legs: LEGS.map(() => ({j1: 0, j2: 90, wheel: 0, thr: 0, spin: 0})),
    cmd: {v: 0, w: 0, vx: 0, vz: 0, vy: 0, altT: 0},
    wh: 0,
    odo: 0,
    bump: null,
    T: 0,
  };
}

export const onGround = (R) => R.node !== 'air' && R.alt < 0.005;
export const storeyNow = (R) => storeyOf(R.y);
export const ready = (R) => R.node === R.goal && !R.to;
export const flying = (R) => R.node === 'air' && R.alt > 0.05;

// one fixed step. extra = victim bodies (solid for the bumper)
export function stepRobot(R, dt, extra) {
  R.T += dt;
  const L = R.legs;
  const hv = P.hover;
  const stopped = Math.abs(R.v) < 0.01 && Math.hypot(R.vel[0], R.vel[2]) < 0.05;
  R.to = stopped || R.node === R.goal ? nextNode(R.node, R.goal) : null;
  // in flight, only come down from 'air' once landed
  if (R.node === 'air' && R.to && R.alt > 0.005) R.to = null;
  const n = R.to ?? R.node;
  const N = NODES[n];
  L.forEach((l, i) => {
    const t = N.pose(i);
    l.j1 = approach(l.j1, t.k, P.servoRate, dt);
    l.j2 = approach(l.j2, t.r, P.servoRate, dt);
  });
  // thrust
  L.forEach((l) => {
    const want = N.thr || R.alt > 0.002 ? hv + (R.node === 'air' ? clamp(R.cmd.vy * 0.1, -0.08, 0.1) : 0) : 0;
    l.thr = approach(l.thr, want, 0.6, dt);
    l.spin += (l.thr / hv) * 2 * Math.PI * 6 * dt;
  });
  if (R.to) {
    R.msg = STEP_MSG[`${R.node}>${R.to}`] ?? '';
    const near = (a, b) => Math.abs(a - b) < 0.3;
    const done = L.every((l, i) => {
      const t = NODES[R.to].pose(i);
      const thrOk = NODES[R.to].thr ? l.thr > 0.9 * hv : l.thr < 0.03;
      return near(l.j1, t.k) && near(l.j2, t.r) && thrOk;
    });
    if (done) R.node = R.to;
  } else R.msg = {drive: 'DRIVING', crouch: 'DRIVING CROUCHED', air: 'FLYING'}[R.node] ?? 'READY';

  const air = R.node === 'air';
  const floor = groundAt(R.x, R.z, R.y + 0.02);
  let px = R.x;
  let pz = R.z;
  let yNew = R.y;
  if (air) {
    // altitude: only climbs once the props are at hover
    const lift = L.every((l) => l.thr > 0.85 * hv);
    const vy = lift ? clamp(R.cmd.vy, -MOT.vClimb, MOT.vClimb) : 0;
    yNew = Math.max(floor, R.y + vy * dt);
    R.vel[1] = vy;
    const up = yNew - floor > 0.15;
    const tvx = up ? R.cmd.vx : 0;
    const tvz = up ? R.cmd.vz : 0;
    const ax = clamp((tvx - R.vel[0]) / 0.4, -MOT.aFly, MOT.aFly);
    const az = clamp((tvz - R.vel[2]) / 0.4, -MOT.aFly, MOT.aFly);
    R.vel[0] += ax * dt;
    R.vel[2] += az * dt;
    const sp = Math.hypot(R.vel[0], R.vel[2]);
    if (sp > MOT.vFly) {
      R.vel[0] *= MOT.vFly / sp;
      R.vel[2] *= MOT.vFly / sp;
    }
    px = R.x + R.vel[0] * dt;
    pz = R.z + R.vel[2] * dt;
    R.w = approach(R.w, clamp(R.cmd.w, -MOT.wFly, MOT.wFly), 3, dt);
    // body tilt follows the acceleration (body frame: forward = (cos yaw, -sin yaw))
    const f = [Math.cos(R.yaw), -Math.sin(R.yaw)];
    const aF = ax * f[0] + az * f[1];
    const aS = -ax * f[1] + az * f[0];
    R.tilt[0] = approach(R.tilt[0], -Math.atan(aF / 9.81) - 0.08 * (R.vel[0] * f[0] + R.vel[2] * f[1]), 1.5, dt);
    R.tilt[1] = approach(R.tilt[1], Math.atan(aS / 9.81), 1.5, dt);
    R.v = 0;
    // vertical bump: the props may not climb into a ceiling or sink into a slab edge
    // forced landing (mission's last resort): only the 0.3 m core under the body is checked on the way down
    const vh = R.forceLand && yNew < R.y ? collides(R.x, R.z, R.yaw, 0.3, 0, yNew, yNew + 0.1, extra) : collides(R.x, R.z, R.yaw, 0.62, 0, yNew, yNew + 0.25, extra);
    if (vh && !collides(R.x, R.z, R.yaw, 0.62, 0, R.y, R.y + 0.25, extra)) {
      yNew = R.y;
      R.vel[1] = 0;
      R.bumpV = vh;
    } else R.bumpV = null;
  } else {
    R.vel = [0, 0, 0];
    R.tilt[0] = approach(R.tilt[0], 0, 1, dt);
    R.tilt[1] = approach(R.tilt[1], 0, 1, dt);
    const canDrive = (R.node === 'drive' || R.node === 'crouch') && !R.to && !R.estop;
    const vmax = R.node === 'crouch' ? MOT.vCrouch : MOT.vDrive;
    const vT = canDrive ? clamp(R.cmd.v, -vmax, vmax) : 0;
    R.v = approach(R.v, vT, R.estop ? 6 : MOT.aDrive, dt);
    R.w = approach(R.w, canDrive ? clamp(R.cmd.w, -MOT.wMax, MOT.wMax) : 0, 4, dt);
    px = R.x + R.v * Math.cos(R.yaw) * dt;
    pz = R.z - R.v * Math.sin(R.yaw) * dt;
    // wheels: skid steer, left legs (side +1) run faster when turning left
    L.forEach((l, i) => {
      const vs = R.v - (LEGS[i].side * R.w * MOT.track) / 2;
      l.wheel += (vs / P.wheelR) * dt;
    });
  }
  // bumper: the body may not enter a solid (drive and crouch heights; in flight the whole envelope)
  const yaw2 = wrapPi(R.yaw + R.w * dt);
  const crouch = R.node === 'crouch';
  const a = air ? 0.62 : crouch ? 0.6 : FACT.bodyA;
  const w = air ? 0 : crouch ? 0.3 : FACT.bodyW;
  const y0 = air ? yNew : floor;
  const y1 = y0 + (air ? 0.25 : crouch ? 0.443 : 0.535);
  const hit = collides(px, pz, yaw2, a, w, y0, y1, extra);
  if (hit && !collides(R.x, R.z, R.yaw, a, w, y0, y1, extra)) {
    R.bump = hit;
    R.v = 0;
    R.vel[0] = R.vel[2] = 0;
  } else {
    R.bump = null;
    R.odo += Math.hypot(px - R.x, pz - R.z);
    R.x = px;
    R.z = pz;
    R.yaw = yaw2;
  }
  const under = groundAt(R.x, R.z, (air ? yNew : R.y) + 0.02);
  if (air) {
    R.y = Math.max(under, yNew);
    R.alt = R.y - under;
    R.floorY = under;
  } else {
    // the floor went from under the wheels' centre: it falls to whatever is below (a hole in the slab)
    if (under < R.y - 0.15 && !R.crash) R.crash = {t: R.T, x: R.x, z: R.z, from: R.y, to: under};
    R.y = under;
    R.floorY = under;
    R.alt = 0;
  }
  // energy
  const thr = L.reduce((s, l) => s + l.thr, 0) / 4;
  const pw = MOT.pIdle + (Math.abs(R.v) > 0.01 || Math.abs(R.w) > 0.05 ? MOT.pDrive : 0) + MOT.pHover * (thr / hv) ** 1.5;
  R.wh += ((pw + (R.extraW || 0)) * dt) / 3600; // extraW: heat losses near a fire (set by the page)
  R.power = pw;
}

export const soc = (R) => clamp(1 - R.wh / MOT.wh, 0, 1);
export {D2R};
