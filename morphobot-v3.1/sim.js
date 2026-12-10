// v3.0 mode engine + the rescue autopilot (autopilot section below).
// J1 = hip PITCH (legs swing fore/aft), J2 = roll (wheel <-> thruster). Every pose change is a walk along one tree:
//
//   drive ── kneel ── flipped ── flat ── spun ── air          (fly)
//     │        └──── wf1 ── wf2 ── wf3 ── wr ── wp            (wheelie)
//     ├── crouch                                              (crouch)
//     └── gait                                                (crawl: creep gait, gait.js)
//
// Flight altitude is measured from the floor the robot took off from (S.floorY); when the footprint is over the
// next floor the reference moves up a storey. All four arms move together except in the gait.
import {clamp, H, LEGS, P, smooth} from './morph.js';
import {BUILD, FLOOR, FOOTPRINT, RULES, SCN, VICTIMS} from './building.js';
import {createPlanner} from './planner.js';
import {fitReason, learnFire, learnHole, learnStairs, learnWindow, NODE, seedPlan} from './explore.js';
import {FIRE, smokeDensity} from './fire.js';
import {createOxygen, hoverScale, O2, payloadKg, release} from './oxygen.js';
import {createGait, gaitInitPose, sideOffset, stepGait} from './gait.js';
import {heightAt} from './perception.js';
import {createRealism, gauss, REAL} from './realism.js';
import {createComms, sendReport} from './comms.js';
import {evidence} from './evidence.js';
const evTxt = (e) => `cam ${(e.cam * 100).toFixed(0)} % · thermal* ΔT ${e.dT.toFixed(1)} K · CO2* ${e.ppm.toFixed(0)} ppm · mic* ${e.snr.toFixed(0)} dB SNR → evidence ${e.score.toFixed(2)} (*proposed hardware)`;

const D2R = Math.PI / 180;
const approach = (v, t, rate, dt) => v + clamp(t - v, -rate * dt, rate * dt);
const near = (a, b, e = 0.3) => Math.abs(a - b) < e;
const K = 90; // kneel swing
const TESTBAY_X = -2.0; // manual modes start here
// hover throttle: higher while the oxygen bottle is carried; lower in ground effect (thrust ∝ throttle², so ÷√k)
const hv = (S) => (P.hover * hoverScale(S.o2)) / Math.sqrt(S.ge || 1);

const F = (i) => LEGS[i].fx > 0;
const NODES = {
  drive: {parent: null, pose: () => ({k: 0, r: 90})},
  gait: {parent: 'drive', pose: (i, S) => gaitInitPose(i, S.gaitG.phi)},
  // crouch: legs swing out 60 deg, the wheels roll and the body drops 10 cm; it still drives
  crouch: {parent: 'drive', pose: (i) => ({k: LEGS[i].fx * 60, r: 90})},
  kneel: {parent: 'drive', pose: (i) => ({k: LEGS[i].fx * K, r: 90})},
  flipped: {parent: 'kneel', pose: (i) => ({k: LEGS[i].fx * K, r: 0})},
  flat: {parent: 'flipped', pose: () => ({k: 0, r: 0})},
  spun: {parent: 'flat', pose: () => ({k: 0, r: 0}), thr: (i, S) => hv(S)},
  air: {parent: 'spun', pose: () => ({k: 0, r: 0}), thr: (i, S) => hv(S), alt: true},
  wf1: {parent: 'kneel', pose: (i) => (F(i) ? {k: K, r: 0} : {k: -K, r: 90})},
  wf2: {parent: 'wf1', pose: (i) => (F(i) ? {k: 0, r: 0} : {k: -K, r: 90})},
  wf3: {parent: 'wf2', pose: (i) => (F(i) ? {k: 0, r: 0} : {k: -K, r: 90}), thr: (i, S) => (F(i) ? S.balThr : 0)},
  wr: {parent: 'wf3', pose: (i) => (F(i) ? {k: 0, r: 0} : {k: 0, r: 90}), thr: (i, S) => (F(i) ? S.balThr : 0)},
  wp: {parent: 'wr', pose: (i) => (F(i) ? {k: 0, r: 0} : {k: 0, r: 90}), thr: (i, S) => (F(i) ? S.balThr : 0), pitch: P.wheelieDeg},
};
const GOAL = {crouch: 'crouch', drive: 'drive', crawl: 'gait', fly: 'air', wheelie: 'wp'};
const STEP_MSG = {
  'drive>kneel': 'KNEELING · WHEELS ROLL OUT, BODY ONTO ITS FEET',
  'kneel>drive': 'STANDING UP · WHEELS ROLL IN',
  'kneel>flipped': 'FLIPPING ARMS · WHEELS IN THE AIR',
  'flipped>kneel': 'FLIPPING ARMS BACK TO WHEELS',
  'flipped>flat': 'SWINGING ARMS LEVEL · PROPS FLAT',
  'flat>flipped': 'SWINGING ARMS DOWN',
  'flat>spun': 'SPINNING UP ON ITS FEET',
  'spun>flat': 'SPINNING DOWN',
  'spun>air': 'TAKING OFF',
  'air>spun': 'LANDING ON ITS FEET',
  'drive>crouch': 'CROUCHING · WHEELS ROLL OUT, BODY DROPS',
  'crouch>drive': 'STANDING UP · WHEELS ROLL IN',
  'drive>gait': 'LOCKING WHEELS · LEGS TO THE CRAWL STANCE',
  'gait>drive': 'LEGS BACK · WHEELS FREE',
  'kneel>wf1': 'FLIPPING FRONT ARMS',
  'wf1>kneel': 'FRONT ARMS BACK TO WHEELS',
  'wf1>wf2': 'FRONT ARMS LEVEL · PROPS FLAT',
  'wf2>wf1': 'FRONT ARMS DOWN',
  'wf2>wf3': 'FRONT PROPS SPIN UP',
  'wf3>wf2': 'FRONT PROPS SPIN DOWN',
  'wf3>wr': 'REAR LEGS STAND UP · NOSE ON THRUST',
  'wr>wf3': 'REAR LEGS KNEEL',
  'wr>wp': 'NOSE UP · CAMERA RAISED',
  'wp>wr': 'NOSE DOWN',
};
const ancestors = (n) => {
  const a = [];
  for (let c = n; c; c = NODES[c].parent) a.push(c);
  return a;
};
function nextNode(cur, goal) {
  if (cur === goal) return null;
  if (ancestors(goal).includes(cur)) {
    let n = goal;
    while (NODES[n].parent !== cur) n = NODES[n].parent;
    return n;
  }
  return NODES[cur].parent;
}

// everything the mission learns and decides lives in S (reset by restart): planner map, plan, log, victims, payload
function freshMission() {
  const P = createPlanner();
  seedPlan(P);
  return {P, plan: null, log: [], victims: [], o2: createOxygen(), learned: {}, crouchSpan: null, spanLo: Infinity, spanHi: -Infinity, winK: 3, p1: false, targetFloorY: null, report: null, mT: 0, under: false, vT: 0};
}

export function createSim() {
  const S = {
    ...freshMission(),
    mode: 'rescue',
    cfg: 'drive',
    node: 'drive',
    to: null,
    x: SCN.start,
    v: 0,
    alt: 0,
    floorY: 0,
    flyTarget: 0.6,
    bz: 0,
    pitch: 0,
    legs: LEGS.map(() => ({j1: 0, j2: 90, wheel: 0, thr: 0, spin: 0})),
    gaitG: createGait(),
    gaitV: 0,
    lockWheels: false,
    p: null,
    auto: 'street',
    balThr: P.hover,
    holdNose: false,
    state: 0,
    pt: 0,
    msg: 'READY',
    T: 0,
    mT: 0, // mission clock (s): the fire and smoke age from the start of the run
    jump: true,
    realism: {on: true, seed: 1}, // v3.1: N toggles, G draws a new seed; survives restarts
  };
  restart(S);
  return S;
}

// instant restart of the rescue mission: drive pose in the street, ground floor. Everything a run depends on is reset
// here (and in the page's tick on S.jump), so the same seed always gives the same run.
export function restart(S) {
  Object.assign(S, {auto: 'street', cfg: 'drive', node: 'drive', to: null, x: SCN.start, v: 0, alt: 0, floorY: 0, flyTarget: 0.6, bz: 0, pitch: 0, state: 0, pt: 0, jump: true, crossed: false, gaitG: createGait(), lockWheels: false, T: 0, gaitV: 0, holdNose: false, balThr: P.hover, sense: null, ...freshMission()});
  S.legs.forEach((l) => Object.assign(l, {j1: 0, j2: 90, thr: 0, wheel: 0, spin: 0}));
  S.rnd = createRealism(S.realism);
  Object.assign(S, {wz: 0, wvz: 0, wI: 0, gust: 0, windV: 0, tilt: 0, sillTries: 0, sillOk: false, fpView: 0, fpLog: []});
  S.comms = createComms();
  // v3.1 item 7: one seeded false positive for the person detector (a coat on the rubble), floor 2 between the
  // window landing and the block field. The first look says REAL.fpConf; the robot stops, a second look rejects it.
  const ev = S.rnd.event;
  S.ghost = S.rnd.on ? {floorY: 2 * FLOOR.h, x: -6.0 + 1.6 * ev(), conf2: 0.06 + 0.14 * ev(), what: ['a coat on the rubble', 'a mannequin torso', 'a rolled carpet'][Math.floor(ev() * 3)], done: false} : null;
}
// v3.1: realism on/off and the seed; restarts the rescue run so the whole run is seeded
export function setRealism(S, {on, seed} = {}) {
  if (on !== undefined) S.realism.on = !!on;
  if (seed !== undefined) S.realism.seed = seed >>> 0;
  if (S.mode !== 'rescue') S.mode = 'rescue';
  restart(S);
}
// manual modes run in the empty test bay, from the pose the robot is in (airborne -> standing on its feet)
function toTestBay(S) {
  Object.assign(S, {x: TESTBAY_X, v: 0, alt: 0, floorY: 0, to: null, jump: true, gaitG: createGait()});
  if (S.node === 'air') S.node = 'spun';
}

export function setMode(S, m) {
  if (S.mode === m) {
    if (m === 'rescue') restart(S);
    return;
  }
  const wasRescue = S.mode === 'rescue';
  S.mode = m;
  if (m === 'rescue') return restart(S);
  S.cfg = m;
  S.flyTarget = 0.6;
  if (m === 'crawl') S.gaitG = createGait();
  if (wasRescue) toTestBay(S);
}

export function step(S, dt) {
  S.T += dt;
  S.mT += dt;
  const L = S.legs;
  const goal = GOAL[S.cfg];
  // only leave a node once the robot has stopped
  S.to = Math.abs(S.v) < 0.005 || S.node === goal ? nextNode(S.node, goal) : null;
  const n = S.to ?? S.node;
  const N = NODES[n];
  if (S.node === 'gait' && !S.to) {
    // the creep gait sets the joints itself (swing legs at their own rate); footholds from the remembered profile
    const prof = S.sense?.prof;
    const hip = LEGS.map((l) => S.x + l.fx * P.ax);
    const r = stepGait(S.gaitG, L, dt, prof ? (x) => heightAt(prof, x) : null, hip, S.imu?.pitch ?? 0, S.liftGuard ? (i) => S.liftGuard[i] : null, S.footC);
    S.lockWheels = r.lock;
    S.gaitV = r.dx / dt;
    S.bz = r.bz;
  } else {
    L.forEach((l, i) => {
      const t = N.pose(i, S);
      l.j1 = approach(l.j1, t.k, P.servoRate, dt);
      l.j2 = approach(l.j2, t.r, P.servoRate, dt);
    });
    S.lockWheels = false;
    // stepping into / out of the gait: the stance rolls slide the body across (feet stay put)
    if (S.node === 'drive' || S.node === 'gait' || S.node === 'crouch') {
      const d = L.reduce((s, l, i) => s + (90 - l.j2) * LEGS[i].side, 0) / 4;
      S.bz = sideOffset(d);
    } else S.bz = approach(S.bz, 0, 0.05, dt);
  }
  // thrust, altitude, pitch
  const altT = N.alt ? S.flyTarget : 0;
  const climb = clamp((altT - S.alt) * 0.25, -0.05, 0.08);
  L.forEach((l, i) => {
    let t = N.thr ? N.thr(i, S) : 0;
    if (S.alt > 0.002 || N.alt) t = hv(S) + climb;
    l.thr = approach(l.thr, t, 0.6, dt);
    l.spin += (l.thr / hv(S)) * 2 * Math.PI * 6 * dt;
  });
  if (N.alt ? L.every((l) => l.thr > 0.9 * hv(S)) : true) S.alt = Math.max(0, approach(S.alt, altT, 0.06 + 0.5 * smooth(Math.abs(altT - S.alt) / 0.3), dt));
  const pitchT = S.alt > 0.01 ? -10 * (S.v / 1.0) : (N.pitch ?? 0);
  S.pitch = approach(S.pitch, pitchT, 20, dt);
  S.holdNose = ['wf3', 'wr', 'wp'].includes(S.node);
  // reached?
  if (S.to) {
    S.msg = STEP_MSG[`${S.node}>${S.to}`] ?? '';
    const done =
      L.every((l, i) => {
        const t = N.pose(i, S);
        const tt = N.thr ? N.thr(i, S) : 0;
        return near(l.j1, t.k) && near(l.j2, t.r) && (tt > 0 ? l.thr > 0.9 * tt : l.thr < 0.03 || S.alt > 0);
      }) &&
      near(S.alt, altT, 0.01) &&
      near(S.pitch, N.pitch ?? 0, 0.5);
    if (done) S.node = S.to;
  } else
    S.msg =
      {
        drive: 'DRIVING',
        crouch: 'DRIVING CROUCHED · BODY 10 CM LOWER',
        gait: L.some((l) => l.j2 < 70) ? 'CRAWL · ONE FOOT UP · WHEELS LOCKED' : 'CRAWL · WEIGHT SHIFT · 4 FEET DOWN',
        air: 'FLYING',
        wp: 'BALANCING ON 2 WHEELS · CAMERA RAISED',
      }[S.node] ?? 'READY';

  // motion
  const ready = S.node === goal && !nextNode(S.node, goal);
  let vT = 0;
  if (S.mode !== 'rescue') {
    if (ready) vT = {drive: 1.0, crouch: 0.6, wheelie: 0.4, crawl: 0, fly: 1.0}[S.cfg];
  } else vT = autopilot(S, ready, dt);
  S.v = S.cfg === 'crawl' && S.node === 'gait' && !S.to ? S.gaitV : approach(S.v, vT, 1.5, dt);
  S.x += S.v * dt;
  wind(S, dt);
  if (S.mode !== 'rescue' && S.x > 3.5) {
    S.x -= 7;
    S.jump = true;
  }
}

// v3.1 item 5: lateral wind at the façade (realism ON, outdoors, airborne). Wind = steady + first-order low-pass
// filtered white noise (Dryden-style shaping, used here as "filtered gust noise" for hover). Side drag ½ρ·CdA·v|v|
// pushes the robot across (S.wz); a tilt-limited PID position loop (LiDAR-relative to the façade) pulls it back.
const RHO = 1.2; // kg/m³ [S] standard sea-level air
export function wind(S, dt) {
  const air = S.alt > 0.002;
  if (S.wz === undefined) Object.assign(S, {wz: 0, wvz: 0, wI: 0, gust: 0, windV: 0, tilt: 0});
  // exposure: full outside the façade, none once the front is 0.3 m inside
  const front = S.x + FOOTPRINT.len / 2;
  const expo = S.mode === 'rescue' && S.rnd?.on && S.floorY === 0 ? clamp((SCN.door + 0.3 - front) / 0.6, 0, 1) : 0;
  if (S.rnd?.on) {
    const tau = REAL.windTau.v;
    S.gust += (-S.gust / tau) * dt + REAL.windSigma.v * Math.sqrt((2 * dt) / tau) * gauss(S.rnd.wind);
  }
  S.windV = expo * (REAL.windMean.v + S.gust);
  if (!air) {
    Object.assign(S, {wz: 0, wvz: 0, wI: 0, tilt: 0});
    return;
  }
  const m = P.mass + payloadKg(S.o2);
  const rel = S.windV - S.wvz;
  const F = 0.5 * RHO * REAL.cdA.v * rel * Math.abs(rel);
  const kp = REAL.kpLat.v;
  const aMax = 9.81 * Math.tan((REAL.tiltMax.v * Math.PI) / 180);
  S.wI = clamp(S.wI + S.wz * dt, -2, 2);
  const ac = clamp(-kp * S.wz - 2.8 * S.wvz - 0.6 * S.wI, -aMax, aMax);
  S.tilt = (Math.atan(ac / 9.81) * 180) / Math.PI;
  S.wvz += (F / m + ac) * dt;
  S.wz += S.wvz * dt;
}

// the remembered ground is flat floor (±1.5 cm, mostly seen) from the front tyres to RULES.flatRun past them; the
// rear tyres are then on top of the rough and can roll down off it on wheels
function flatAhead(S) {
  const prof = S.sense?.prof;
  if (!prof) return false;
  let seen = 0;
  let n = 0;
  for (let x = S.x + 0.3; x <= S.x + 0.3 + 0.6; x += 0.02) {
    n++;
    const h = heightAt(prof, x);
    if (h === null) continue;
    if (Math.abs(h - S.floorY) > 0.015) return false;
    seen++;
  }
  return seen >= 0.6 * n;
}
// RESCUE MISSION (v3.0): eight phases. Every decision comes from S.sense (perception.js: LiDAR scans, camera, AI models)
// and from the route planner (planner.js + explore.js: the building plan corrected by what the sensors measure).
//   0 street   GNSS fix, drive to the doorway
//   1 ground   beam (crouch) → stairwell scanned → V1 found
//   2 plan     V1 located: re-plan to V3 (stairwell collapsed → outside route)
//   3 out      back along its own map (reverse, crouch under the beam) to the street
//   4 fly      up the façade, scan the windows, enter the one the planner chooses
//   5 floor 2  block field (crawl) · holes scanned · fallen wall (wheelie) → V2
//   6 floor 3  back to hole B, fly up past the fire, closet door (crouch) → V3
//   7 deliver  oxygen released next to V3, report
// S.state (the phase shown) only moves forward in a run.
const PH = {
  rescan: 0, look2: 0, // v3.1 side states: the phase shown does not change
  street: 0, enter: 1, overhang: 1, crouch: 1, stand: 1, found1: 1,
  plan1: 2,
  reverse1: 3, recrouch: 3, reverse2: 3, stand2: 3, reverse3: 3,
  takeoff: 4, climb: 4, scanwin: 4, enter_win: 4, backoff: 4, landw: 4,
  search2: 5, rough: 5, crawl: 5, wheels: 5, scout0: 5, scout: 5, found2: 5, plan2: 5, align2: 5,
  lift2: 6, cross2: 6, land3: 6, search3: 6, found3: 6,
  approach3: 7, deliver: 7, report: 7,
};
const STREET_OUT_X = -9.2; // where it takes off outside the façade
const winAlt = (k) => k * FLOOR.h + 1.16; // flight altitude that centres the 0.98 m tall robot in storey k's window (sill 0.9 .. top 2.4)
const HOLES = {A: (SCN.holeA.x0 + SCN.holeA.x1) / 2, B: (SCN.holeB.x0 + SCN.holeB.x1) / 2};
const V = (id) => VICTIMS.find((v) => v.id === id);

export const note = (S, text) => {
  S.log.push({t: S.mT, text});
  if (S.log.length > 60) S.log.shift();
};
// run the planner from → to with the current knowledge; keeps the result and the reasons for the panel
function replan(S, from, to, why) {
  const ctx = {batteryWh: S.battWh ?? 100, payloadKg: payloadKg(S.o2)};
  const r = S.P.plan(from, to, ctx);
  S.plan = r
    ? {from, to, path: r.path, edges: r.edges, cost: r.cost, energyWh: r.energyWh, rejected: r.rejected, why, t: S.mT}
    : {from, to, path: null, edges: [], cost: 0, energyWh: 0, rejected: S.P.lastRejected(), why, t: S.mT};
  note(S, r ? `PLAN ${from} → ${to}: ${r.path.join(' › ')} · ${r.cost.toFixed(0)} s · ${r.energyWh.toFixed(1)} Wh (${why})` : `NO SAFE ROUTE ${from} → ${to} (${why})`);
  for (const j of S.plan.rejected) note(S, `   ✗ ${j.edge}: ${j.reason}`);
  return r;
}
const windowOfPlan = (S) => {
  const e = S.plan?.edges?.find((id) => /^e_win\d$/.test(id));
  return e ? Number(e.slice(5)) : null;
};
function logVictim(S, id) {
  if (S.victims.some((v) => v.id === id)) return;
  const v = V(id);
  // v3.1 item 3: the reported position is the robot's ESTIMATE (truth + its EKF error) with a 95 % radius
  const E = S.ekf;
  const ex = E ? E.ex : 0;
  const ez = E ? E.ez : 0;
  const err = E ? 2.45 * Math.sqrt(Math.max(E.sx2, E.sz2)) : 0;
  // v3.1 item 9: evidence from the camera and the proposed thermal / CO2 / microphone
  const ev = evidence({id, x: v.x, y: v.base, z: v.z}, S.sense?.ai?.person ?? 0.9, Math.abs(v.x - S.x), S.mT, S.rnd.on ? S.rnd.evid : null);
  S.victims.push({id, floor: v.floor, x: v.x + ex, z: v.z + ez, distDoor: v.x + ex - SCN.door, err, trueErr: Math.hypot(ex, ez), moving: true, t: S.mT, ev});
  note(S, `EVIDENCE ${id}: ${evTxt(ev)}${ev.ok ? ' · CONFIRMED' : ' · WEAK (camera only)'}`);
  sendReport(S, {kind: 'victim', id});
  note(S, `VICTIM ${id} LOCATED · floor ${v.floor} · ${(v.x + ex - SCN.door).toFixed(1)} ± ${err.toFixed(1)} m from the door (95 %) · seen moving`);
}
// drive toward x (either direction) at up to vmax, braking to a stop; true when settled
function driveTo(S, xT, vmax) {
  const dx = xT - S.x;
  S.vT = clamp(dx * 1.5, -vmax, vmax);
  return Math.abs(dx) < 0.02 && Math.abs(S.v) < 0.02;
}

// what the sensors just showed that the map does not know yet
function observe(S) {
  const sn = S.sense;
  if (!sn) return;
  const grounded = S.alt < 0.01;
  // the stairwell behind the far wall (top LiDAR through the breach)
  if (grounded && S.floorY === 0 && sn.stairs && sn.stairs.hits >= 6 && !S.learned.stairs) {
    S.learned.stairs = true;
    learnStairs(S.P, sn.stairs);
    note(S, `STAIRWELL scanned: ${sn.stairs.hits} returns just behind the breach → ${sn.stairs.collapsed ? 'rubble fills the shaft · COLLAPSED' : 'open'}`);
    replan(S, NODE.HALL, NODE.V3, 'stairwell scanned');
  }
  // ceiling openings on floor 2 (front LiDAR, rays that pass the ceiling plane)
  if (grounded && S.floorY === 6 && sn.m.opening) {
    const op = sn.m.opening;
    const xc = S.x + 0.2 + (op.d0 + op.d1) / 2;
    for (const [which, cx] of Object.entries(HOLES)) {
      // measure only when the whole opening is in view (its far end inside the look range), else its length is cut short
      if (S.learned[`h${which}`] || Math.abs(xc - cx) > 0.6 || op.d0 < 0.05 || op.d1 > RULES.look - 0.05) continue;
      S.learned[`h${which}`] = true;
      const need = FOOTPRINT.len + 2 * RULES.openMargin;
      const smoke = smokeDensity(cx, 9.6, 0, S.mT);
      const fit = {fits: op.len >= need, len: op.len, reason: fitReason(op.len, `hole ${which}`, need)};
      learnHole(S.P, which, fit, smoke);
      note(S, `HOLE ${which} in the ceiling: ${op.len.toFixed(2)} m long · ${fit.fits ? 'fits the flight footprint' : fit.reason} · smoke above ${(smoke * 100).toFixed(0)} %`);
      replan(S, NODE.F2L, NODE.V3, `hole ${which} measured`);
    }
  }
}

export function autopilot(S, ready, dt) {
  const sn = S.sense;
  if (!sn) return 0;
  const {m, dec} = sn;
  S.vT = 0;
  S.pt += dt;
  const go = (ph) => {
    S.auto = ph;
    S.pt = 0;
  };
  observe(S);
  // v3.1 item 4: land-now reserve. Below it the robot lands where it is (on its feet, or stops on wheels) and holds
  if (S.battPct !== undefined && S.battPct < REAL.reserve.v && S.auto !== 'report') {
    note(S, `BATTERY ${(S.battPct * 100).toFixed(0)} % < ${(REAL.reserve.v * 100).toFixed(0)} % RESERVE [A] · LAND NOW · holding for pickup`);
    S.cfg = 'drive';
    S.report = {fail: 'BATTERY RESERVE · LANDED', t: S.mT};
    go('report');
    return 0;
  }
  // driving: slow near anything being evaluated, act on the decision layer
  const drive = () => {
    if (!ready) return 0;
    const gh = S.ghost;
    if (gh && !gh.done && S.alt < 0.01 && Math.abs(S.floorY - gh.floorY) < 0.01 && S.x >= gh.x) {
      gh.done = true;
      S.resume = S.auto;
      S.fpView = REAL.fpConf.v;
      note(S, `PERSON? camera ${(REAL.fpConf.v * 100).toFixed(0)} % ≥ gate at x ${S.x.toFixed(1)} m · stop for a second look`);
      go('look2');
      return 0;
    }
    if (S.floorY > 0 && S.x > SCN.end - 0.9) {
      note(S, 'END OF THE FLOOR REACHED WITHOUT A VICTIM · holding');
      S.report = {fail: 'SEARCH INCOMPLETE', t: S.mT};
      go('report');
      return 0;
    }
    if (dec.action === 'CROUCH UNDER' && dec.near) go('overhang');
    else if (dec.action === 'CRAWL' && dec.near) go('rough');
    else if (dec.action === 'SCOUT' && dec.near) go('scout0');
    else if (dec.action === 'STOP · VICTIM') {
      const id = sn.vId;
      logVictim(S, id);
      go(id === 'V1' ? 'found1' : id === 'V2' ? 'found2' : 'found3');
    } else if (dec.action === 'BLOCKED' && dec.near) {
      // v3.1: a gap too low for the crouch on one scan: stop and look again before giving up (noise can do this)
      S.resume = S.auto;
      S.gapLog = [];
      go('rescan');
    } else {
      // v3.1 item 2: the scan is thinning (smoke dropout): slow down
      const thin = S.rnd.on && (m.valid < REAL.slowScan.v || (S.thin && m.valid < REAL.slowScan.v + 0.05)); // hysteresis
      if (thin && !S.thin) note(S, `SCAN THINNING: ${(100 * (1 - m.valid)).toFixed(0)} % of the LiDAR beams lost in the smoke · slowing to 0.5 m/s`);
      S.thin = thin;
      return Math.min(m.dObs, m.dGap) < 1.6 || thin ? 0.5 : 1.0;
    }
    return 0;
  };
  const swing = (v) => {
    S.vT = v;
  };
  switch (S.auto) {
    case 'street': // UGV drive, GNSS fix; the doorway is the origin
      if (!S.plan) {
        note(S, 'DISPATCH: building file loaded · survivors reported on floors 0–3, one in a closet on floor 3 · gas fire on floor 3');
        replan(S, NODE.STREET, NODE.V3, 'dispatch');
        note(S, 'PRIMARY SEARCH: ground floor first, then follow the plan');
      }
      if (ready && S.pt > 0.3) swing(1.0);
      if (S.x + 0.2 > SCN.door) go('enter');
      break;
    case 'enter':
    case 'stand':
    case 'wheels':
    case 'search2':
    case 'search3':
      if (S.auto !== 'enter' && !ready) break;
      swing(drive());
      break;
    case 'look2': // v3.1 item 7: stopped; a second look (closer frames, thermal if fitted) before logging anyone
      S.fpView = S.pt < 1.0 ? REAL.fpConf.v : S.ghost.conf2;
      if (S.pt < 2.0) break;
      S.ghost.ev = evidence({id: 'FP', x: S.x + 1.2, y: S.floorY, z: 0}, S.ghost.conf2, 1.2, S.mT, S.rnd.evid);
      note(S, `SECOND LOOK: ${evTxt(S.ghost.ev)} < ${REAL.evGate.v} · REJECTED · false positive (${S.ghost.what}) · not logged`);
      sendReport(S, {kind: 'false positive', id: 'FP'});
      S.fpLog.push({x: S.ghost.x, floor: 2, conf: REAL.fpConf.v, conf2: S.ghost.conf2, what: S.ghost.what, t: S.mT, ev: S.ghost.ev});
      S.fpView = 0;
      go(S.resume);
      break;
    case 'rescan': {
      // stopped: average the gap over 1.5 s of scans (15 revolutions) and decide on the mean
      if (Math.abs(S.v) > 0.005) break;
      if (m.gap !== null) S.gapLog.push(m.gap);
      if (S.pt < 1.5) break;
      const need = H.crouch + RULES.margin;
      const g = S.gapLog.length ? S.gapLog.reduce((a, b) => a + b, 0) / S.gapLog.length : 0;
      if (g >= need) {
        note(S, `RE-SCAN: gap ${g.toFixed(3)} m averaged over ${S.gapLog.length} scans ≥ crouch ${need.toFixed(3)} m → crouch under`);
        go('overhang');
      } else {
        note(S, `RE-SCAN: gap ${g.toFixed(3)} m averaged over ${S.gapLog.length} scans < crouch ${need.toFixed(3)} m · BLOCKED`);
        S.report = {fail: 'BLOCKED · GAP TOO LOW', t: S.mT};
        go('report');
      }
      break;
    }
    case 'overhang': // stop, then crouch
      if (Math.abs(S.v) < 0.005) {
        S.cfg = 'crouch';
        S.under = false;
        S.spanLo = Infinity;
        S.spanHi = -Infinity;
        go('crouch');
      }
      break;
    case 'crouch': // drive crouched until the low part has been overhead and is gone again
      if (dec.action === 'STOP · VICTIM' && sn.vId) {
        logVictim(S, sn.vId);
        go(sn.vId === 'V1' ? 'found1' : sn.vId === 'V2' ? 'found2' : 'found3');
        break;
      }
      if (ready) swing(0.6);
      if (m.lowOver) {
        S.under = true;
        S.spanLo = Math.min(S.spanLo, S.x);
        S.spanHi = Math.max(S.spanHi, S.x);
      }
      if (S.under && !m.lowOver && S.pt > 1) {
        if (S.floorY === 0) S.crouchSpan = {lo: S.spanLo, hi: S.spanHi};
        note(S, `LOW BEAM passed: under it from x ${S.spanLo.toFixed(2)} to ${S.spanHi.toFixed(2)} m (stored for the way back)`);
        S.cfg = 'drive';
        go('stand');
      }
      break;
    case 'rough': // stop, lock the wheels, step into the creep gait
      if (Math.abs(S.v) < 0.005) {
        S.cfg = 'crawl';
        S.gaitG = createGait();
        go('crawl');
      }
      break;
    case 'crawl': // walk until the ground is flat again under and ahead of the robot
      if (ready && S.pt > 3 && flatAhead(S)) {
        S.cfg = 'drive';
        go('wheels');
      }
      break;
    case 'scout0': // wall + ceiling too low to fly over: stop and stand on two wheels to look over it
      if (Math.abs(S.v) < 0.005) {
        S.cfg = 'wheelie';
        go('scout');
      }
      break;
    case 'scout':
      if (dec.action === 'STOP · VICTIM') {
        logVictim(S, sn.vId);
        go('found2');
      }
      break;
    // ---- V1 found: re-plan, then the way out
    case 'found1':
      if (S.pt > 1.5) go('plan1');
      break;
    case 'plan1': {
      if (!S.p1) {
        S.p1 = true;
        const r = replan(S, NODE.HALL, NODE.V3, 'V1 located · primary search of floor 0 done');
        if (!r) {
          S.report = {fail: 'NO SAFE ROUTE', t: S.mT};
          go('report');
          break;
        }
        note(S, 'DECISION: go back out through the door, fly up the façade, enter by a window');
      }
      if (S.pt > 2.0) go('reverse1');
      break;
    }
    case 'reverse1': // back along its own map; the beam needs the crouch again
      if (S.crouchSpan) {
        if (driveTo(S, S.crouchSpan.hi + 0.9, 0.6)) {
          S.cfg = 'crouch';
          go('recrouch');
        }
      } else go('reverse3');
      swing(S.vT);
      break;
    case 'recrouch':
      if (ready) go('reverse2');
      break;
    case 'reverse2':
      if (driveTo(S, S.crouchSpan.lo - 0.8, 0.5)) {
        S.cfg = 'drive';
        go('stand2');
      }
      swing(S.vT);
      break;
    case 'stand2':
      if (ready) go('reverse3');
      break;
    case 'reverse3':
      if (driveTo(S, STREET_OUT_X, 1.0)) go('takeoff');
      swing(S.vT);
      break;
    case 'takeoff': // kneel, flip, spin up (reached = hovering)
      if (S.cfg !== 'fly') {
        S.cfg = 'fly';
        S.winK = windowOfPlan(S) ?? 2;
        S.flyTarget = winAlt(S.winK);
      }
      if (ready) go('climb');
      break;
    case 'climb': // up the façade to the window the plan names
      S.flyTarget = winAlt(S.winK);
      if (Math.abs(S.alt - S.flyTarget) < 0.06 && S.pt > 0.6) go('scanwin');
      break;
    case 'scanwin': {
      if (S.pt < 1.1) break; // one full LiDAR revolution at the window
      const k = S.winK;
      const w = sn.win;
      if (!w) break;
      const fit = {...w};
      if (fit.fits && sn.fireSeen) Object.assign(fit, {fits: false, reason: 'flames in the corridor behind it'});
      learnWindow(S.P, k, fit);
      note(S, `WINDOW floor ${k}: ${w.width.toFixed(2)} × ${w.height.toFixed(2)} m · ${w.depth.toFixed(1)} m deep · ${fit.fits ? 'CLEAR · fits the flight footprint' : 'REJECTED · ' + fit.reason}`);
      if (sn.fireSeen && !S.learned.fire) {
        S.learned.fire = true;
        const d = Math.hypot(FIRE.sourceX - S.x, 9.6 - S.alt);
        learnFire(S.P, {heat: 0.7, dist: Math.max(2, FIRE.sourceX - SCN.door)});
        note(S, `FIRE: flames seen down the floor-3 corridor, ${d.toFixed(0)} m away · the corridor is no-go`);
      }
      const r = replan(S, NODE.STREET, NODE.V3, `window ${k} measured`);
      const next = windowOfPlan(S);
      if (!r || !next) {
        S.report = {fail: 'NO SAFE ROUTE', t: S.mT};
        S.cfg = 'drive';
        go('report');
      } else if (next === k && fit.fits) {
        S.targetFloorY = k * FLOOR.h;
        go('enter_win');
      } else {
        S.winK = next;
        go('climb');
      }
      break;
    }
    case 'enter_win': // forward through the window; when the LiDAR sees the storey's floor flat under the footprint, it is home
      // v3.1 item 5: at the window plane, the drifted robot must still clear the frame by REAL.sillMargin
      if (!S.sillOk && S.x + FOOTPRINT.len / 2 >= SCN.door - 0.1) {
        const W = BUILD.window;
        const side = (W.z1 - W.z0) / 2 - FOOTPRINT.wid / 2 - Math.abs(S.wz);
        if (side < REAL.sillMargin.v) {
          S.sillTries++;
          note(S, `WINDOW ENTRY ABORTED: gust drift ${(S.wz * 100).toFixed(0)} cm · frame clearance ${(side * 100).toFixed(0)} cm < ${(REAL.sillMargin.v * 100).toFixed(0)} cm [A] · try ${S.sillTries}/3`);
          if (S.sillTries >= 3) {
            S.report = {fail: 'WIND · WINDOW ENTRY ABORTED', t: S.mT};
            S.cfg = 'drive';
            go('report');
          } else go('backoff');
          break;
        }
        S.sillOk = true;
        note(S, `WINDOW PLANE: drift ${(S.wz * 100).toFixed(0)} cm · wind ${S.windV.toFixed(1)} m/s · frame clearance ${(side * 100).toFixed(0)} cm ✓`);
      }
      swing(0.5);
      if (S.floorY < S.targetFloorY - 0.01 && sn.upper && sn.upper.flat && S.x > SCN.door + 0.6) {
        S.floorY = S.targetFloorY;
        S.alt -= S.targetFloorY;
        S.flyTarget = 0.7;
        S.landX = S.x + 0.2;
        S.targetFloorY = null;
        go('landw');
      }
      break;
    case 'backoff': // back away from the façade, let the position loop settle, try again
      if (driveTo(S, SCN.door - 1.2, 0.4) && S.pt > 2.5) go('enter_win');
      swing(S.vT);
      break;
    case 'landw':
      if (S.x >= S.landX) {
        swing(0);
        if (Math.abs(S.v) < 0.005) {
          S.cfg = 'drive';
          note(S, 'LANDED on floor 2 · barometer agrees');
          go('search2');
        }
      } else swing(0.4);
      break;
    // ---- V2 found: back to hole B and up
    case 'found2':
      if (S.pt > 1.5) {
        S.cfg = 'drive';
        go('plan2');
      }
      break;
    case 'plan2': {
      if (!ready) break;
      const r = replan(S, NODE.HB, NODE.V3, 'V2 located · next: the closet on floor 3');
      if (!r) {
        S.report = {fail: 'NO SAFE ROUTE', t: S.mT};
        go('report');
      } else {
        note(S, `DECISION: ${r.edges.includes('e_hb_up') ? 'hole B (past the fire)' : 'hole A'}`);
        go('align2');
      }
      break;
    }
    case 'align2':
      if (driveTo(S, S.plan.edges.includes('e_hb_up') ? HOLES.B : HOLES.A, 0.5)) {
        S.cfg = 'fly';
        S.flyTarget = FLOOR.h + 0.7;
        S.crossed = false;
        S.targetFloorY = 9.0;
        go('lift2');
      }
      swing(S.vT);
      break;
    case 'lift2':
      if (ready) go('cross2');
      break;
    case 'cross2': // forward over floor 3; once the LiDAR sees that floor flat under the footprint, it is home
      swing(0.5);
      if (S.floorY < 9 - 0.01 && sn.upper && sn.upper.flat && S.x > HOLES.B + 0.3) {
        S.floorY += FLOOR.h;
        S.alt -= FLOOR.h;
        S.flyTarget = 0.7;
        S.landX = S.x + 0.2;
        S.targetFloorY = null;
      }
      if (S.floorY >= 9 - 0.01 && S.x >= S.landX) {
        swing(0);
        if (Math.abs(S.v) < 0.005) {
          S.cfg = 'drive';
          go('land3');
        }
      }
      break;
    case 'land3':
      if (ready) {
        note(S, 'LANDED on floor 3 · heat reading ' + (S.heat ?? 0).toFixed(2));
        go('search3');
      }
      break;
    // ---- V3 found: close in, release the oxygen
    case 'found3':
      if (S.pt > 1.0) go('approach3');
      break;
    case 'approach3':
      if (driveTo(S, V('V3').x - 1.3, 0.3)) go('deliver');
      swing(S.vT);
      break;
    case 'deliver':
      if (S.o2.state === 'carried') {
        const ok = release(S.o2, {x: S.x, floor: 3, personConf: sn.ai.person, victimId: 'V3'});
        if (ok) note(S, `OXYGEN BOTTLE RELEASED next to V3 · payload ${O2.massKg} kg gone`);
      }
      if (S.o2.state === 'delivered' && S.pt > 2.0) {
        S.report = {t: S.mT, victims: S.victims.slice(), delivered: true};
        note(S, 'REPORT TO BASE: 3 victims located, oxygen delivered');
        go('report');
      }
      break;
    case 'report': // held until R
      break;
  }
  S.state = Math.max(S.state, PH[S.auto]);
  return S.vT;
}
