// v3.1 simulation core: one fixed-step tick on the sim clock, shared by the live page and the batch workers.
//   tick = sim.js step → place.js placement → the two LiDARs + camera + decision layer → the robot's own sensors
// No DOM here (three.js is used only for the robot's pose math), so the same code runs in a Web Worker: a trial run
// in a worker is the same run, tick for tick, as the live view with that seed.
import * as THREE from 'three';
import {P} from './morph.js';
import {baro, battery, createBattery, createOdometry, floorOf, gnss, imu, odometry, positionSource} from './sensors.js';
import {note, setRealism, step} from './sim.js';
import {BOXES, BUILD, FLOOR, SCN, VICTIMS, victimPts} from './building.js';
import {batteryHeatW, camVisibility, FIRE, heatAt, smokeDensity} from './fire.js';
import {cast, setSolids} from './terrain.js';
import {createDecisionFilter, createProfile, createScanner, decide, LIDAR_HZ, measure, medianFront, models, personConfidence, remember, sweep} from './perception.js';
import {stairsFilled, windowFit} from './explore.js';
import {createPlacer} from './place.js';
import {REAL} from './realism.js';
import {anchorEKF, createEKF, stepEKF} from './ekf.js';
import {commsTick, sendReport} from './comms.js';
import {insarag} from './report.js';

export const TICK = 1 / 60; // s of sim time per physics step
const D2R = Math.PI / 180;
const CAM = {fovY: 64, aspect: 288 / 162}; // onboard camera (same as the picture-in-picture window)

export function createCore(robot, S) {
  const root = robot.root;
  const placer = createPlacer(robot);
  const sc = createScanner();
  const prof = createProfile();
  const decFilter = createDecisionFilter();
  const o0 = {};
  let profFloor = 0;
  let odo = createOdometry();
  let batt = createBattery();
  let prevEul = null;
  const C = {placer, sc, prof, vHist: [], inWorld: false, lastLD: {j1: [0, 0, 0, 0], j2: [0, 0, 0, 0]}, onReset: null};

  const place = () => placer.place(S, o0);
  const wp = (key, local) => {
    const [obj, l] = robot.anchors[key];
    return obj.localToWorld(new THREE.Vector3(...(local ?? l)));
  };
  // the onboard camera's pose: nose axis, tilted 7° down on its mount
  const camPose = () => {
    const p = wp('camera');
    const fwd = new THREE.Vector3(1, 0, 0).applyQuaternion(root.quaternion);
    fwd.y -= 0.12;
    fwd.normalize();
    const upV = new THREE.Vector3(0, 1, 0).applyQuaternion(root.quaternion);
    return {p: p.toArray(), fwd: fwd.toArray(), up: upV.toArray(), fovY: CAM.fovY, aspect: CAM.aspect};
  };

  // dA: how far the LiDAR heads turned this tick (LIDAR_HZ revolutions per second of sim time)
  const sense = (dA, full = false) => {
    let t = C.timing ? performance.now() : 0;
    const inWorld = C.inWorld;
    const top = wp('lidar', [0, 0.026, 0]);
    const fr = wp('lidarF', [0, 0.026, 0]);
    // smoke and heat at the robot (the fire and its smoke age with the mission clock)
    const dens = inWorld ? smokeDensity(top.x, top.y, top.z, S.mT) : 0;
    S.smoke = dens;
    S.heat = inWorld ? heatAt(top.x, top.y, top.z, S.mT) : 0;
    // v3.1 item 2 (realism ON): Gaussian range noise on every return and beam dropout that rises with the smoke,
    // drawn from the run's seeded LiDAR stream. The decision layer reads a median-filtered copy of the front scan
    // with robust (band-average) heights; the 3D view and the map show the raw, noisy scan.
    const on = S.rnd.on;
    const nz = on ? {r: S.rnd.lidar, sigma: REAL.lidarSigma.v, pDrop: Math.min(0.95, REAL.lidarDrop0.v + REAL.lidarDropK.v * dens)} : null;
    if (C.timing) t = tm('s.pre', t);
    sweep(sc, {x: top.x, y: top.y, z: top.z}, {x: fr.x, y: fr.y, z: fr.z, pitch: root.rotation.z}, dA, nz);
    if (C.timing) t = tm('s.sweep', t);
    // v3.1: the decision layer (ROS 2 scan callback on the Pi) and the camera detector run once per full LiDAR
    // revolution, 10 Hz, on the scan just completed; between scans the last result holds. (v3.0 ran them at 60 Hz.)
    C.senseK = full || !S.sense ? 0 : ((C.senseK ?? 0) + 1) % Math.round(1 / (LIDAR_HZ * TICK));
    if (C.senseK !== 0) return;
    const scD = on ? medianFront(sc, REAL.lidarMedian.v) : sc;
    const floorY = S.floorY ?? 0;
    if (floorY !== profFloor) {
      prof.bins.clear();
      profFloor = floorY;
    }
    // ground under the front wheels (from the wheel contacts) when standing
    const sup = placer.supports();
    const baseY = S.alt < 0.002 && sup ? Math.max(floorY, Math.min(sup[0].p.y, sup[1].p.y)) : floorY;
    const m = measure(scD, floorY, baseY, on);
    remember(prof, scD, floorY);
    if (C.timing) t = tm('s.measure', t);
    // the victim nearest the camera on this storey (the detector looks at one person at a time)
    const cp = camPose();
    let vN = null;
    for (const v of VICTIMS) {
      if (Math.abs(v.base - floorY) > 1.5) continue; // only the victim on this storey
      const dd = Math.hypot(v.x - cp.p[0], v.z - cp.p[2]);
      if (!vN || dd < vN.dd) vN = {v, dd};
    }
    const camSmoke = inWorld ? smokeDensity(cp.p[0], cp.p[1], cp.p[2], S.mT) : 0;
    const person = inWorld && vN ? personConfidence(cp, victimPts(vN.v), S.T, camVisibility(camSmoke)) : {conf: 0.03, vis: 0, d: 9};
    if (C.timing) t = tm('s.person', t);
    const ai = models(m, person, S.T, S.alt > 0.002 || !['drive', 'crouch', 'gait', 'wp'].includes(S.node));
    if (S.fpView) ai.fp = S.fpView; // v3.1 item 7: the false-positive look (shown, never fed to the decision tree)
    const dec = decFilter.update(decide(m, ai), S.mT, dens);
    // flying: is the floor a storey up flat under the footprint (where to land)?
    const upY = S.targetFloorY ?? floorY + FLOOR.h;
    const upper = S.alt > 0.002 ? measure(scD, upY, upY, on) : null;
    // outside, flying along the façade: what the window looks like, and whether flames show through it
    const outside = S.alt > 0.5 && floorY === 0 && top.x < SCN.door && inWorld;
    const win = outside ? windowFit(sc, SCN.door) : null;
    let fireSeen = false;
    if (outside) {
      const dx = FIRE.sourceX - top.x;
      const dy = 3 * FLOOR.h + 0.6 - top.y;
      const dz = FIRE.sourceZ - top.z;
      const dd = Math.hypot(dx, dy, dz);
      fireSeen = !cast(top.x, top.y, top.z, dx / dd, dy / dd, dz / dd, dd - 0.1);
    }
    // the stairwell breach, scanned from the corridor
    const stairs = inWorld && S.alt < 0.01 && floorY === 0 && top.x > -5.4 && top.x < -2.6 ? stairsFilled(sc, BUILD.stairs) : null;
    S.sense = {m, ai, dec, prof, upper, win, fireSeen, stairs, vId: vN ? vN.v.id : null};
  };

  // the robot's own sensors, on the sim clock
  // both corridor walls in the top scan (≥ 5 returns within 0.12 m of each wall face): cross-track is pinned
  const wallsSeen = () => {
    let l = 0;
    let r = 0;
    for (let i = 0; i < sc.T.length / 4; i++) {
      if (!sc.T[i * 4 + 3]) continue;
      const z = sc.T[i * 4 + 2];
      if (Math.abs(z - SCN.half) < 0.12) l++;
      else if (Math.abs(z + SCN.half) < 0.12) r++;
    }
    return l >= 5 && r >= 5;
  };
  const sensorsTick = (h) => {
    const gx = S.mode === 'rescue' ? S.x + 0.2 : -99;
    let gV = gnss(gx, SCN.door, S.T);
    // v3.1 item 3: inside, within REAL.windowReach of the façade (doorway on floor 0, window above), a degraded fix
    // survives through the opening; deeper inside there is none
    const din = gx - SCN.door;
    if (S.mode === 'rescue' && gV.fix !== '3D' && din > 0 && din < REAL.windowReach.v) gV = {fix: '3D', sats: 5, hdop: 3.5, degraded: true};
    const bV = baro(S.floorY + S.alt, S.T, S.heat || 0);
    const eul = {roll: root.rotation.x / D2R, pitch: root.rotation.z / D2R, yaw: 0};
    const imuV = imu(eul, prevEul, h);
    prevEul = eul;
    const grounded = S.alt < 0.002;
    const lockedNow = Array.isArray(S.lockWheels) && S.lockWheels.some(Boolean);
    const odoV = odometry(odo, S.legs.map((l) => l.wheel), h, grounded, lockedNow);
    // distance moved on the ground (wheels, or the crawl's leg kinematics)
    const dd = grounded && C.px !== undefined ? Math.abs(S.x - C.px) : 0;
    C.px = S.x;
    if (S.mode === 'rescue' && din > 0 && din < 0.4) anchorEKF(S.ekf, S.rnd.on ? S.rnd.odo : null);
    stepEKF(S.ekf, {dt: h, dd, grounded, flying: !grounded, gnss: gV, walls: grounded && din > 0 && C.inWorld && wallsSeen(), r: S.rnd.on ? S.rnd.odo : null});
    const LD = C.lastLD;
    const battV = battery(batt, {thr: S.legs.map((l) => l.thr), servoKgcm: [...LD.j1, ...LD.j2], driveW: grounded && !lockedNow && Math.abs(S.v) > 0.01 ? 4 : 0, heatW: batteryHeatW(S.heat || 0), dt: h});
    S.battWh = battV.whLeft;
    // pack voltage history (last 40 s, 10 Hz) for the sparkline
    const vh = C.vHist;
    if (!vh.length || S.mT - vh[vh.length - 1][0] >= 0.1) vh.push([S.mT, battV.V, battV.ocv]);
    while (vh.length && S.mT - vh[0][0] > 40) vh.shift();
    S.battPct = battV.pct;
    // v3.1 item 8: radio link at 10 Hz (antenna on the top deck, ~0.35 m above the floor it stands on)
    if (S.mode === 'rescue' && S.comms) {
      C.cT = (C.cT ?? 0) + h;
      if (C.cT >= 0.1 || h === 0) {
        const msg = commsTick(S, [S.x, (S.floorY ?? 0) + S.alt + 0.35, S.wz || 0], Math.max(C.cT, 0.1), S.rnd.comms);
        C.cT = 0;
        if (msg) note(S, msg);
      }
      if (S.report && !C.reportSent) {
        C.reportSent = true;
        sendReport(S, {kind: 'final report', id: 'END'});
      }
    }
    S.eul = eul;
    S.sensors = {gnss: gV, baro: bV, imu: imuV, odo: odoV, batt: battV, pos: positionSource(S, SCN.door), floor: floorOf(bV.alt)};
  };

  // everything per-run outside sim.js is reset here (sim.js restart() resets S), then the start pose is sensed
  const resetRun = () => {
    S.jump = false;
    S.tk = 0;
    S.hash = 2166136261;
    placer.resetY();
    prof.bins.clear();
    profFloor = S.floorY ?? 0;
    decFilter.reset();
    sc.a = 0;
    odo = createOdometry();
    // v3.1 item 4: realism ON draws the charge at dispatch and the pack health for this run
    const rb = S.rnd.on ? S.rnd.batt : null;
    const lerp = (a, u) => a[0] + (a[1] - a[0]) * u;
    batt = rb ? createBattery(lerp(REAL.socStart.v, rb()), lerp(REAL.health.v, rb())) : createBattery();
    prevEul = null;
    S.ekf = createEKF();
    C.vHist.length = 0;
    C.px = undefined;
    C.cT = 0;
    C.reportSent = false;
    place();
    S.imu = {pitch: root.rotation.z, roll: root.rotation.x};
    placer.rollWheels(S, true);
    C.lastLD = placer.loads(S);
    sense(Math.PI * 2, true);
    sensorsTick(0);
    if (C.onReset) C.onReset();
  };

  // v3.1 item 6: ground effect (Cheeseman & Bennett 1955) T_IGE/T_OGE = 1/(1-(R/4z)²), z = rotor height above
  // the floor below. Lowest of the four rotors counts; clamped at REAL.geClamp (the formula blows up as z → R/4).
  const groundEffect = () => {
    S.geZ = null;
    if (!S.rnd?.on || (S.node !== 'spun' && S.node !== 'air')) return void (S.ge = 1);
    let z = Infinity;
    for (let i = 0; i < 4; i++) z = Math.min(z, robot.propCentre(i).y - (S.floorY ?? 0));
    const q = Math.min(0.99, P.propR / (4 * Math.max(z, 0.01)));
    S.geZ = z;
    S.ge = Math.min(REAL.geClamp.v, 1 / (1 - q * q));
  };

  // optional per-stage timing (C.timing = {} to switch on): where the tick's time goes
  function tm(k, t0) {
    const t1 = performance.now();
    C.timing[k] = (C.timing[k] || 0) + t1 - t0;
    return t1;
  }
  const tick = () => {
    if (S.jump) resetRun();
    const x0 = S.x;
    let t = C.timing ? performance.now() : 0;
    step(S, TICK);
    if (C.timing) t = tm('step', t);
    place();
    if (C.timing) t = tm('place', t);
    S.imu = {pitch: root.rotation.z, roll: root.rotation.x};
    S.liftGuard = S.node === 'gait' ? placer.liftGuard() : null;
    S.footC = placer.supports() ? placer.supports().slice(0, 4).map((q) => q.c) : null;
    groundEffect();
    placer.rollWheels(S, Math.abs(S.x - x0) > 1);
    S.balThr = P.hover * Math.sqrt(Math.max(0.2, placer.wheelieThrust(S)) / (P.mass / 4));
    C.lastLD = placer.loads(S);
    if (C.timing) t = tm('loads', t);
    sense(Math.PI * 2 * LIDAR_HZ * TICK);
    if (C.timing) t = tm('sense', t);
    sensorsTick(TICK);
    if (C.timing) t = tm('sensors', t);
    // trajectory fingerprint: equal hashes = the same run, tick for tick
    S.tk++;
    S.hash = (Math.imul(S.hash ^ Math.round(S.x * 1e4), 16777619) ^ Math.round(S.alt * 1e4) ^ (S.state << 20)) >>> 0;
  };

  // ---- headless: one whole rescue mission, no rendering (batch workers, determinism checks)
  const startHeadless = (seed, on) => {
    setRealism(S, {on, seed});
    setSolids(BOXES); // the building, even before (or without) any rendered frame
    C.inWorld = true;
    resetRun();
  };
  const headlessDone = (limit) => S.auto === 'report' || S.mT >= limit;
  const headlessResult = (seed, on, ms) => ({
    seed,
    on,
    ok: S.auto === 'report' && !S.report?.fail && S.victims.length === VICTIMS.length && S.o2.state === 'delivered',
    auto: S.auto,
    state: S.state,
    mT: +S.mT.toFixed(2),
    ticks: S.tk,
    hash: S.hash,
    victims: S.victims.map((v) => v.id).join(''),
    o2: S.o2.state,
    fail: S.report?.fail ?? (S.auto === 'report' ? null : `TIME LIMIT · stuck in ${S.auto}`),
    wh: S.sensors ? +S.sensors.batt.wh.toFixed(2) : 0,
    socEnd: S.sensors ? +S.sensors.batt.pct.toFixed(3) : 0,
    vMin: S.sensors ? +S.sensors.batt.vMin?.toFixed(2) : 0,
    linkDowns: S.comms ? S.comms.downs : 0,
    queued: S.comms ? S.comms.queue.length : 0,
    maxDelay: S.comms ? +S.comms.maxDelay.toFixed(1) : 0,
    fpRejected: S.fpLog ? S.fpLog.length : 0,
    insarag: insarag(S),
    log: S.log.map((l) => `${l.t.toFixed(1)} ${l.text}`),
    ms: Math.round(ms),
  });
  const runHeadless = (seed, on = true, limit = REAL.timeLimit.v) => {
    startHeadless(seed, on);
    const t0 = performance.now();
    while (!headlessDone(limit)) tick();
    return headlessResult(seed, on, performance.now() - t0);
  };

  Object.assign(C, {wp, camPose, sense, tick, resetRun, runHeadless, place});
  return C;
}
