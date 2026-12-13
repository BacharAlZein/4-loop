// v5.0 autonomous search & rescue in a multi-storey building (v4.1 mission + v3.0 storeys). The robot does not know
// where the victims are, nor the rooms, holes or openings: it must FIND them with its own sensors. What the networks
// decide is unchanged from v4.0:
//
//   PersonNet  ≥ 80 % (gated)  → stop, estimate where the person is (camera bearing + LiDAR range along it), drive or
//                                fly to a point 1.0-1.6 m away, take a SECOND LOOK: confirmed → report with position
//                                (storey + x, z on our own map); not confirmed → logged as a rejected false alarm.
//   TerrainNet ≥ 85 % (gated)  → before any fly-over, facing the obstacle: impassable confirmed → transform and fly.
//
// Search plan, storey by storey (bottom up):
//   (1) on the current storey: drive to the viewpoint that shows the camera the most unseen floor per second of
//       travel and look around there, repeat; fly to scout pockets the wheels cannot reach; fly up to look on top of
//       raised surfaces;
//   (2) storey done → next storey. If the robot has no way in yet, it SURVEYS the façade from outside: it flies up
//       beside the building (open air, known from the outline [A]) and hovers facing it, so the LiDARs find the
//       openings and map the floor through them; a hole the front LiDAR looked through also leads up (or down);
//   (3) all storeys done (or no way in) → back to the start → final report.
// Operators (control room) can pause, resume, send it home, send it to a point, ask for a re-scan, draw no-go zones,
// stop it (e-stop) and drive it by hand (teleop). The robot's own obstacle checks always stay on.
import {approach, clamp, wrapPi} from './lib.js';
import {addCamera, markBody, clearBody, CAM_RANGE, CLS, COV, covIdx, covX, covZ, idx, lineOfSight, markDisc, markRect, RES, RULE} from './map.js';
import {heatFlag} from './fire.js';
import {backtrack, buildCost, gAt, groundOK, landOK, node, PCOST, search, waypoints} from './planner.js';
import {flying, MOT, onGround, ready, soc, storeyNow} from './robotsim.js';
import {STOREY, storeyOf} from './site.js';

export const MIS = {
  lookRate: 0.55, // rad/s turning in place while looking around (camera ~96° wide: a full turn in ~11 s)
  evalTimeout: 5, // s for TerrainNet to confirm an obstacle before re-routing
  confirmTimeout: 5, // s for the second look
  victimMin: 1.0, // stop this far from a found person (m) …
  victimMax: 1.6,
  dupR: 1.5, // detections within this distance (same storey) of a known / rejected one are the same
  hoverDist: 2.4, // aerial look: this far from the raised surface
  hoverAbove: 1.0, // and this high above it
  cruiseMargin: 0.6, // [A] fly this far above the highest thing under the route
  cruiseMax: 2.3, // [A] highest cruise above a storey's floor (2.8 m ceiling − 0.25 m body − 0.25 m)
  minGain: 3, // fewer unseen coverage cells than this: the storey's ground search is over
  timeLimit: 2400, // [A] s (four storeys; v4.x: 900 s for one). The battery reserve usually ends it first
  socReturn: 0.3, // go home below this state of charge
  maxAir: 60, // [A] s of continuous flight before giving up on that route (battery)
  maxProbes: 20, // [A] probes of top-LiDAR-only obstacles per mission
  surveyOut: 2.4, // façade survey: hover this far out from the outline …
  surveyAlt: 1.2, // … this high above the storey's floor
  surveyTime: 10, // s facing the façade
};

export function createMission(R, MM, site) {
  return {
    R,
    MM,
    site,
    C: null,
    state: 'start',
    phase: 'LOOK AROUND',
    why: 'first look around at the start point',
    path: null,
    k: 0,
    goal: null, // {s, cell, layer, kind, ...}
    look: 0, // radians left to turn
    T: 0,
    stT: 0,
    victims: [], // confirmed {id, s, x, y, z, p, t, err}
    rejected: [], // {s, x, z, t}
    events: [],
    flights: 0,
    evals: [],
    lastPlan: -9,
    aerialDone: [],
    surveyed: [],
    probed: new Set(),
    looked: [],
    descends: 0,
    heatMarks: 0,
    heatPeak: 0,
    heatSecs: 0,
    lastHeatLog: -99,
    probes: 0,
    cruise: 1.0,
    airY: 1.0, // absolute hover height while looking / confirming in the air
    bumpT: 0,
    done: false,
    camY: 0.45,
    gainLeft: null,
    searchFloor: 0,
    floorDone: new Array(STOREY.n).fill(false),
    floorNote: new Array(STOREY.n).fill(''),
    // operator side
    paused: false,
    estop: false,
    teleop: false,
    ops: [], // commands waiting for the next tick
    opLog: [],
  };
}

export const log = (S, msg, kind = 'info') => {
  S.evN = (S.evN || 0) + 1;
  S.events.push({t: S.T, msg, kind, n: S.evN});
  if (S.events.length > 400) S.events.shift();
};
const setState = (S, st, phase, why) => {
  S.state = st;
  S.stT = S.T;
  if (phase) S.phase = phase;
  if (why) S.why = why;
};
const Mof = (S, s) => S.MM.floors[s];
const H = STOREY.h;

function ensureCost(S) {
  const v = S.MM.version();
  if (!S.C || S.C.version !== v) S.C = buildCost(S.MM, S.C);
  return S.C;
}

// storey the robot is on (ground) or flying in
const sNow = (S) => storeyNow(S.R);

// ------------------------------------------------------------ goals
function startSearch(S) {
  const {R, MM} = S;
  const C = ensureCost(S);
  const s = sNow(S);
  const M = MM.floors[s];
  const c = idx(M, Math.min(M.x0 + M.nx * RES - 0.05, Math.max(M.x0 + 0.05, R.x)), Math.min(M.z0 + M.nz * RES - 0.05, Math.max(M.z0 + 0.05, R.z)));
  const opts = {noAir: soc(R) < MIS.socReturn};
  const res = search(MM, C, s, c, flying(R) ? 1 : 0, opts);
  // boxed in by margins (a local clearance maximum): plan again allowing tight moves near the robot
  return res.count < 60 ? search(MM, C, s, c, flying(R) ? 1 : 0, {...opts, escape: true}) : res;
}

// picture clarity at a point: smoke shortens the distance at which the detector can use a frame
export const visAt = (S, s, x, z, y = 0.45) => 1 - 0.6 * (S.smokeFn ? S.smokeFn(x, s * H + y, z) : 0);

// a coverage cell worth looking at from a ground camera on storey s
function interesting(S, s, c, camY) {
  const {site} = S;
  const M = Mof(S, s);
  const x = covX(M, c);
  const z = covZ(M, c);
  if (x < site.x0 + 0.2 || x > site.x1 - 0.2 || z < site.z0 + 0.2 || z > site.z1 - 0.2) return false;
  const i = idx(M, x, z);
  if (M.cls[i] === CLS.WALL || M.cls[i] === CLS.DROP) return false;
  if (s > 0 && M.prior[i] === 1) return false;
  return !(M.camTop[c] > camY - 0.3 && M.camTop[c] > 0.9);
}

// share of the storey's floor the camera has looked at (for the operators and the log)
export function coverage(S, s) {
  const M = Mof(S, s);
  const F = S.site.foot;
  let n = 0;
  let seen = 0;
  for (let c = 0; c < M.cam.length; c++) {
    const x = covX(M, c);
    const z = covZ(M, c);
    if (s > 0 && (x < F.x0 || x > F.x1 || z < F.z0 || z > F.z1)) continue;
    const i = idx(M, x, z);
    if (M.cls[i] === CLS.WALL || M.cls[i] === CLS.DROP) continue;
    if (s === 0 && (x < S.site.x0 || x > S.site.x1 || z < S.site.z0 || z > S.site.z1)) continue;
    n++;
    if (M.cam[c]) seen++;
  }
  return n ? seen / n : 0;
}

// best ground viewpoint on storey s: unseen coverage per unit cost
function pickViewpoint(S, res, s) {
  const M = Mof(S, s);
  const C = S.C;
  const camY = 0.45;
  let best = null;
  let total = 0;
  for (let c = 0; c < M.cam.length; c++) if (!M.cam[c] && interesting(S, s, c, camY)) total++;
  if (s === S.searchFloor) S.gainLeft = total;
  if (total < MIS.minGain) return null;
  const r2 = CAM_RANGE * 0.85;
  const cands = [];
  for (let z = S.site.z0 + 0.25; z < S.site.z1; z += 0.5)
    for (let x = S.site.x0 + 0.25; x < S.site.x1; x += 0.5) {
      const i = idx(M, x, z);
      if (i < 0 || !groundOK(C, s, i) || M.cls[i] !== CLS.FREE || S.looked.some((p) => p.s === s && Math.hypot(p.x - x, p.z - z) < 0.75)) continue;
      const g = gAt(res, s, i, 0);
      if (!Number.isFinite(g)) continue;
      let ub = 0;
      const rv = r2 * visAt(S, s, x, z);
      for (let dz = -rv; dz <= rv; dz += COV)
        for (let dx = -rv; dx <= rv; dx += COV) {
          if (dx * dx + dz * dz > rv * rv) continue;
          const c = covIdx(M, x + dx, z + dz);
          if (c >= 0 && !M.cam[c] && interesting(S, s, c, camY)) ub++;
        }
      if (ub >= MIS.minGain) cands.push({i, x, z, g, ub: ub / (g / MOT.vDrive + 14)});
    }
  cands.sort((a, b) => b.ub - a.ub);
  for (const {i, x, z, g} of cands.slice(0, 80)) {
    let gain = 0;
    const rv = r2 * visAt(S, s, x, z);
    for (let dz = -rv; dz <= rv; dz += COV)
      for (let dx = -rv; dx <= rv; dx += COV) {
        if (dx * dx + dz * dz > rv * rv) continue;
        const c = covIdx(M, x + dx, z + dz);
        if (c < 0 || M.cam[c] || !interesting(S, s, c, camY)) continue;
        if (lineOfSight(M, x, z, camY, covX(M, c), covZ(M, c))) gain++;
      }
    if (gain < MIS.minGain) continue;
    const score = gain / (g / MOT.vDrive + 14);
    if (!best || score > best.score) best = {s, cell: i, layer: 0, score, gain, kind: 'view', x, z};
  }
  return best;
}

// raised surfaces nobody has looked down on (storey s): cluster them, hover beside the biggest cluster
function pickAerial(S, res, s) {
  const M = Mof(S, s);
  const cells = [];
  for (let c = 0; c < M.cam.length; c++) {
    if (M.cam[c]) continue;
    const t = M.camTop[c];
    if (t > 0.9 && t <= RULE.flyMax && !S.aerialDone.some((a) => a.s === s && Math.hypot(a.x - covX(M, c), a.z - covZ(M, c)) < 1.5)) cells.push(c);
  }
  if (cells.length < 4) return null;
  const bestCl = biggestCluster(M, cells);
  if (!bestCl || bestCl.length < 4) return null;
  const cxm = bestCl.reduce((a, c) => a + covX(M, c), 0) / bestCl.length;
  const czm = bestCl.reduce((a, c) => a + covZ(M, c), 0) / bestCl.length;
  const top = Math.max(...bestCl.map((c) => M.camTop[c]));
  let best = null;
  for (let a = 0; a < 24; a++) {
    const ang = (a / 24) * Math.PI * 2;
    for (const d of [MIS.hoverDist, MIS.hoverDist + 0.6, MIS.hoverDist - 0.5]) {
      const x = cxm + Math.cos(ang) * d;
      const z = czm + Math.sin(ang) * d;
      const i = idx(M, x, z);
      if (i < 0) continue;
      const g = gAt(res, s, i, 1);
      if (Number.isFinite(g) && (!best || g < best.g)) best = {s, cell: i, layer: 1, g, kind: 'aerial', x, z, tx: cxm, tz: czm, alt: Math.min(MIS.cruiseMax, top + MIS.hoverAbove), n: bestCl.length};
    }
  }
  return best;
}
function biggestCluster(M, cells) {
  const set = new Set(cells);
  let bestCl = null;
  for (const c0 of cells) {
    if (!set.has(c0)) continue;
    const cl = [];
    const st = [c0];
    set.delete(c0);
    while (st.length) {
      const c = st.pop();
      cl.push(c);
      for (const d of [1, -1, M.cx, -M.cx]) if (set.has(c + d)) set.delete(c + d), st.push(c + d);
    }
    if (!bestCl || cl.length > bestCl.length) bestCl = cl;
  }
  return bestCl;
}

// unseen floor of storey s the wheels cannot reach (behind a ridge, or up a hole): fly there and look from 1.6 m up.
function pickScout(S, res, s) {
  const M = Mof(S, s);
  const cells = [];
  for (let c = 0; c < M.cam.length; c++) if (!M.cam[c] && interesting(S, s, c, 0.45)) cells.push(c);
  const set = new Set(cells);
  let best = null;
  for (const c0 of cells) {
    if (!set.has(c0)) continue;
    const cl = [];
    const st = [c0];
    set.delete(c0);
    while (st.length) {
      const c = st.pop();
      cl.push(c);
      for (const d of [1, -1, M.cx, -M.cx]) if (set.has(c + d)) set.delete(c + d), st.push(c + d);
    }
    if (cl.length < 4) continue;
    const cxm = cl.reduce((a, c) => a + covX(M, c), 0) / cl.length;
    const czm = cl.reduce((a, c) => a + covZ(M, c), 0) / cl.length;
    if (S.aerialDone.some((a) => a.s === s && Math.hypot(a.x - cxm, a.z - czm) < 1.5)) continue;
    const spots = cl.filter((_, k) => k % 3 === 0).map((c) => [covX(M, c), covZ(M, c)]);
    for (const d of [0.8, 1.4, 2.0, 2.6]) for (let a = 0; a < 16; a++) spots.push([cxm + Math.cos((a / 8) * Math.PI) * d, czm + Math.sin((a / 8) * Math.PI) * d]);
    for (const [x, z] of spots) {
      const i = idx(M, x, z);
      if (i < 0) continue;
      const g = gAt(res, s, i, 1);
      const c = covIdx(M, x, z);
      if (!Number.isFinite(g) || M.camTop[c] > 0.5 || !lineOfSight(M, x, z, 1.8, cxm, czm)) continue;
      if (s > 0 && (M.prior[i] === 1 || M.cls[i] === CLS.DROP)) continue; // look from inside, over floor: never hover over a hole
      const score = cl.length / (g + 20);
      if (!best || score > best.score) best = {s, cell: i, layer: 1, g, score, kind: 'scout', x, z, cx: cxm, cz: czm, alt: 1.6, n: cl.length};
    }
  }
  return best;
}

// façade survey for storey s: hover outside the outline facing it (south first: the yard side), cheapest first
function pickSurvey(S, res, s) {
  const F = S.site.foot;
  const M = Mof(S, s);
  const o = MIS.surveyOut;
  const spots = [
    [-6, F.z1 + o, -6, F.z1],
    [0, F.z1 + o, 0, F.z1],
    [6, F.z1 + o, 6, F.z1],
    [F.x0 - o, -2.5, F.x0, -2.5],
    [F.x1 + o, -2.5, F.x1, -2.5],
  ];
  let best = null;
  for (const [x, z, tx, tz] of spots) {
    if (S.surveyed.some((v) => v.s === s && Math.hypot(v.x - x, v.z - z) < 1)) continue;
    const i = idx(M, x, z);
    if (i < 0) continue;
    const g = gAt(res, s, i, 1);
    if (Number.isFinite(g) && (!best || g < best.g)) best = {s, cell: i, layer: 1, g, kind: 'survey', x, z, tx, tz, alt: MIS.surveyAlt};
  }
  return best;
}

// ground (or air) stand-off point next to a person
function pickVictimGoal(S, res, est) {
  const s = storeyOf(est.y - 0.4);
  const M = Mof(S, s);
  const rel = est.y - s * H;
  if (rel > 0.9) {
    // on a raised surface: look from the air
    let best = null;
    for (let a = 0; a < 24; a++) {
      const ang = (a / 24) * Math.PI * 2;
      const x = est.x + Math.cos(ang) * 2.0;
      const z = est.z + Math.sin(ang) * 2.0;
      const i = idx(M, x, z);
      if (i < 0) continue;
      const g = gAt(res, s, i, 1);
      if (Number.isFinite(g) && (!best || g < best.g)) best = {s, cell: i, layer: 1, g, kind: 'victim', x, z, tx: est.x, tz: est.z, alt: Math.min(MIS.cruiseMax, rel + 0.6)};
    }
    return best;
  }
  let best = null;
  for (let dz = -MIS.victimMax; dz <= MIS.victimMax; dz += RES)
    for (let dx = -MIS.victimMax; dx <= MIS.victimMax; dx += RES) {
      const d = Math.hypot(dx, dz);
      if (d < MIS.victimMin || d > MIS.victimMax) continue;
      const i = idx(M, est.x + dx, est.z + dz);
      if (i < 0 || M.cls[i] !== CLS.FREE) continue;
      const g = gAt(res, s, i, 0);
      if (Number.isFinite(g) && (!best || g < best.g)) best = {s, cell: i, layer: 0, g, kind: 'victim', x: est.x + dx, z: est.z + dz, tx: est.x, tz: est.z};
    }
  return best;
}

function goTo(S, res, goal) {
  const nodes = backtrack(res, node(S.MM, goal.s, goal.cell, goal.layer));
  S.goal = goal;
  S.path = waypoints(S.MM, nodes);
  S.k = 0;
  S.lastPlan = S.T;
  S.pathVersion = S.MM.version();
  S.airSegChecked = -1;
  S.trail = S.trail || [];
}

function replan(S) {
  if (!S.goal) return false;
  const res = startSearch(S);
  if (!Number.isFinite(gAt(res, S.goal.s, S.goal.cell, S.goal.layer))) return false;
  goTo(S, res, S.goal);
  return true;
}

// is the rest of the path still allowed on the current maps?
function pathValid(S) {
  const {path} = S;
  const C = ensureCost(S);
  for (let k = S.k; k < path.length; k++) {
    const p = path[k];
    const M = Mof(S, p.s);
    const c = M.cls[p.i];
    if (!p.air && (c === CLS.FLY || c === CLS.WALL || c === CLS.DROP || C.fl[p.s].dG[p.i] < 0.2)) return false;
    if (p.air && ((c === CLS.WALL && !M.unkH[p.i] && !M.block[p.i]) || M.noFly[p.i])) return false;
  }
  return true;
}

// ------------------------------------------------------------ path following (sets R.cmd and R.goal)
const vyTo = (R, yAbs, lim = MOT.vClimb) => clamp((yAbs - R.y) * 1.2, -lim, lim);

function follow(S, dt) {
  const {R, path} = S;
  const cmd = R.cmd;
  cmd.v = cmd.w = cmd.vx = cmd.vz = cmd.vy = 0;
  if (!path || S.k >= path.length) return 'arrived';
  const air = flying(R) || R.node === 'air';
  let p = path[S.k];
  // layer switch at this waypoint
  if (p.air !== air || (p.air && R.node !== 'air')) {
    if (p.air) {
      // take-off: an obstacle in the air segment needs the camera's confirmation first
      if (!onGround(R) && R.node !== 'spun' && R.node !== 'air') return 'busy';
      const obst = firstObstacle(S, S.k);
      if (obst && S.airSegChecked !== S.k) return {evaluate: obst};
      if (R.goal !== 'air' || R.alt < 0.1) S.cruise = cruiseAlt(S, S.k);
      R.goal = 'air';
      return 'transform';
    }
    // landing: hover over the spot and turn once so the side LiDAR profiles the footprint, then descend
    if (R.node === 'air') {
      holdXY(R, p.x, p.z, cmd);
      const yFloor = p.s * H;
      if (Math.abs(R.y - (yFloor + S.cruise)) > 0.6 && R.y - yFloor > 0.3 && S.landAt !== p.i) {
        // not yet at this storey's cruise height (came down a shaft or the façade): settle first
        cmd.vy = vyTo(R, yFloor + S.cruise);
        return 'climb';
      }
      if (S.landAt !== p.i) {
        S.landAt = p.i;
        S.landScan = Math.PI * 2;
      }
      if (S.landScan > 0 && R.alt > 0.3) {
        cmd.vy = vyTo(R, yFloor + S.cruise, 0.3);
        cmd.w = 1.2;
        S.landScan -= Math.abs(R.w) * dt;
        if (S.landScan <= 0) {
          if (!footprintFlat(S, p.s, p.x, p.z)) {
            log(S, 'landing scan: the footprint is not flat and clear → land somewhere else', 'warn');
            markDisc(Mof(S, p.s), 'noLand', p.x, p.z, 0.4);
            S.landAt = -1;
            if (!replan(S)) nextGoal(S);
            return 'busy';
          }
          log(S, `landing scan: footprint flat and clear (side LiDAR) → touch down on floor ${p.s}`, 'info');
        }
        return 'landscan';
      }
      cmd.vy = -clamp(R.alt * 1.2 + 0.1, 0.12, MOT.vClimb);
      if (R.alt < 0.01) R.goal = 'drive';
      return 'landing';
    }
    R.goal = 'drive';
    return ready(R) ? (S.k++, 'ok') : 'transform';
  }
  if (air) {
    // climb (or descend) to this waypoint's storey cruise height first, then cruise
    const yT = p.s * H + S.cruise;
    const altErr = yT - R.y;
    if (Math.abs(altErr) > 0.25) {
      const near = Math.hypot(p.x - R.x, p.z - R.z) < 0.6;
      holdXY(R, near ? p.x : R.x, near ? p.z : R.z, cmd);
      cmd.vy = vyTo(R, yT);
      if (R.bumpV && altErr > 0) {
        // the props touched a ceiling on the way up: the climb is not possible here
        markDisc(Mof(S, Math.min(STOREY.n - 1, p.s)), 'noFly', R.x, R.z, 0.5);
        log(S, 'props touched a ceiling while climbing: no way up here, re-plan', 'warn');
        if (!replan(S)) nextGoal(S);
      }
      return 'climb';
    }
    cmd.vy = vyTo(R, yT);
    // look before you cross: a wall of unknown height ahead on the route → hover, face it, let the front LiDAR
    // measure it (the route is re-planned if it is too tall)
    const unk = unknownAhead(S, 2.0);
    if (unk) {
      const e = wrapPi(Math.atan2(-(unk.z - R.z), unk.x - R.x) - R.yaw);
      holdXY(R, R.x, R.z, cmd);
      cmd.w = clamp(2 * e, -1, 1);
      if (Math.abs(e) < 0.1) {
        S.unkT = (S.unkT || 0) + dt;
        if (S.unkT > 1.5) {
          markDisc(Mof(S, p.s), 'block', unk.x, unk.z, 0.3);
          S.unkT = 0;
          if (!replan(S)) nextGoal(S);
        }
      }
      return 'measure';
    }
    S.unkT = 0;
    // advance along the air segment (same storey); a storey change is taken only once right over the shaft
    while (S.k < path.length - 1 && path[S.k + 1].air && path[S.k + 1].s === path[S.k].s && Math.hypot(path[S.k].x - R.x, path[S.k].z - R.z) < 0.5) S.k++;
    p = path[S.k];
    const nextP = path[S.k + 1];
    const last = S.k === path.length - 1 || !nextP.air || nextP.s !== p.s;
    const dx = p.x - R.x;
    const dz = p.z - R.z;
    const d = Math.hypot(dx, dz);
    if (last && d < 0.15 && Math.hypot(R.vel[0], R.vel[2]) < 0.15) {
      S.k++;
      return S.k >= path.length ? 'arrived' : 'ok';
    }
    const sp = last ? Math.min(MOT.vFly, d * 0.9) : MOT.vFly;
    cmd.vx = (dx / Math.max(d, 1e-6)) * sp;
    cmd.vz = (dz / Math.max(d, 1e-6)) * sp;
    if (d > 0.4) cmd.w = 1.8 * wrapPi(Math.atan2(-dz, dx) - R.yaw);
    return 'fly';
  }
  // on the ground: crouch where the path goes under something low
  const M = Mof(S, p.s);
  const crouchAhead = path.slice(Math.max(0, S.k - 3), S.k + 4).some((q) => q.crouch) || M.cls[idx(M, R.x, R.z)] === CLS.CROUCH;
  const want = crouchAhead ? 'crouch' : 'drive';
  if (R.goal !== want) R.goal = want;
  if (!ready(R)) return 'transform';
  // the floor ahead: never drive the centre toward a drop the front LiDAR has seen (onboard safety, also in teleop)
  while (S.k < path.length - 1 && !path[S.k + 1].air && Math.hypot(path[S.k].x - R.x, path[S.k].z - R.z) < 0.45) S.k++;
  p = path[S.k];
  const dx = p.x - R.x;
  const dz = p.z - R.z;
  const d = Math.hypot(dx, dz);
  const last = S.k === path.length - 1 || path[S.k + 1].air;
  if (last && d < 0.15) {
    S.k++;
    return S.k >= path.length ? 'arrived' : 'ok';
  }
  const e = wrapPi(Math.atan2(-dz, dx) - R.yaw);
  if (Math.abs(e) > 0.5) {
    cmd.w = clamp(2.2 * e, -MOT.wMax, MOT.wMax);
    return 'turn';
  }
  const vmax = R.node === 'crouch' ? MOT.vCrouch : MOT.vDrive;
  cmd.v = Math.min(vmax, last ? d * 1.2 + 0.05 : vmax) * Math.cos(e);
  cmd.w = clamp(2.5 * e, -MOT.wMax, MOT.wMax);
  return 'drive';
}
function holdXY(R, x, z, cmd) {
  cmd.vx = clamp((x - R.x) * 1.2, -0.5, 0.5);
  cmd.vz = clamp((z - R.z) * 1.2, -0.5, 0.5);
}

// onboard safety used by the autopilot AND by teleop: is there a mapped drop (hole) within `ahead` m in front?
export function dropAhead(S, ahead = 0.75) {
  const {R} = S;
  if (!onGround(R)) return false;
  const M = Mof(S, sNow(S));
  const f = [Math.cos(R.yaw), -Math.sin(R.yaw)];
  const dir = Math.sign(R.cmd.v || R.v || 1);
  for (let d = 0.3; d <= ahead; d += RES) {
    const i = idx(M, R.x + f[0] * d * dir, R.z + f[1] * d * dir);
    if (i >= 0 && M.cls[i] === CLS.DROP) return true;
  }
  return false;
}

// first FLY-class cell along the air segment that starts at waypoint k (the obstacle we fly over)
function firstObstacle(S, k) {
  const {path} = S;
  for (let j = k; j < path.length && path[j].air; j++) {
    const a = path[j];
    const b = path[j + 1];
    if (!b || b.s !== a.s) break;
    const M = Mof(S, a.s);
    const n = Math.ceil(Math.hypot(b.x - a.x, b.z - a.z) / RES);
    for (let s = 0; s <= n; s++) {
      const x = a.x + ((b.x - a.x) * s) / n;
      const z = a.z + ((b.z - a.z) * s) / n;
      const i = idx(M, x, z);
      if (i >= 0 && (M.cls[i] === CLS.FLY || M.unkH[i])) return {x, z, s: a.s, h: Math.max(M.hi[i], M.tallY[i], 0)};
    }
  }
  return null;
}
// every cell under the 1.1 m landing footprint profiled by the side LiDAR and flat
function footprintFlat(S, s, x, z) {
  const M = Mof(S, s);
  let n = 0;
  let bad = 0;
  for (let dz = -0.5; dz <= 0.5; dz += RES)
    for (let dx = -0.5; dx <= 0.5; dx += RES) {
      if (dx * dx + dz * dz > 0.25) continue;
      const i = idx(M, x + dx, z + dz);
      n++;
      if (i < 0 || M.cls[i] !== CLS.FREE) bad++;
      else if (M.known[i] < 2) bad += 0.25; // unprofiled: tolerated in small numbers (LiDAR gaps)
    }
  return bad < 0.08 * n;
}
function unknownAhead(S, dist) {
  const {path, R} = S;
  let px = R.x;
  let pz = R.z;
  let left = dist;
  const s0 = path[S.k].s;
  const M = Mof(S, s0);
  for (let j = S.k; j < path.length && path[j].air && path[j].s === s0 && left > 0; j++) {
    const q = path[j];
    const L = Math.hypot(q.x - px, q.z - pz);
    const n = Math.max(1, Math.ceil(L / RES));
    for (let s = 1; s <= n && left > 0; s++) {
      const x = px + ((q.x - px) * s) / n;
      const z = pz + ((q.z - pz) * s) / n;
      left -= L / n;
      const i = idx(M, x, z);
      if (i >= 0 && M.unkH[i]) return {x, z};
    }
    px = q.x;
    pz = q.z;
  }
  return null;
}
// cruise height above the storey floor for the air segment from waypoint k: over the tallest obstacle on the way,
// under the lowest overhang (lintel, ceiling) on the way
function cruiseAlt(S, k) {
  const {path} = S;
  let top = 0;
  let roof = MIS.cruiseMax;
  for (let j = k; j < path.length && path[j].air; j++) {
    const M = Mof(S, path[j].s);
    for (let dz = -0.7; dz <= 0.7; dz += RES)
      for (let dx = -0.7; dx <= 0.7; dx += RES) {
        const i = idx(M, path[j].x + dx, path[j].z + dz);
        if (i < 0) continue;
        if (M.lo[i] < 98 && M.lo[i] >= RULE.gapDrive) roof = Math.min(roof, M.lo[i] - 0.45);
        else if (M.cls[i] !== CLS.WALL || M.unkH[i]) top = Math.max(top, M.hi[i], M.tallY[i]);
      }
  }
  const g = S.goal;
  const want = g && g.alt && path[path.length - 1].air ? Math.max(g.alt, top + MIS.cruiseMargin) : top + MIS.cruiseMargin;
  return clamp(Math.min(want, roof), 1.0, MIS.cruiseMax);
}

// ------------------------------------------------------------ operator commands (from the control room)
// Every command arrives with the operator's name; the ops server has already checked that this operator holds
// control (or that it is an e-stop, which anyone may send). Logged here with time and name.
function applyOps(S) {
  while (S.ops.length) {
    const c = S.ops.shift();
    const who = c.operator || 'operator';
    const tag = `[${who}]`;
    S.opLog.push({t: S.T, who, type: c.type});
    switch (c.type) {
      case 'pause':
        if (!S.paused && !S.estop) S.prePhase = [S.phase, S.why];
        S.paused = true;
        log(S, `${tag} PAUSE: the robot holds where it is (obstacle checks stay on)`, 'op');
        break;
      case 'resume':
        if (S.estop) log(S, `${tag} RESUME after e-stop: motors re-armed`, 'op');
        else log(S, `${tag} RESUME`, 'op');
        if ((S.paused || S.estop) && S.prePhase) [S.phase, S.why] = S.prePhase;
        S.prePhase = null;
        S.paused = false;
        S.estop = false;
        S.R.estop = false;
        if (S.done && !S.finished) S.done = false;
        if (!S.goal || S.state === 'done') nextGoal(S);
        break;
      case 'rtb':
        log(S, `${tag} RETURN TO BASE`, 'op');
        S.paused = false;
        S.rtb = true;
        goHome(S);
        break;
      case 'estop':
        if (!S.paused && !S.estop) S.prePhase = [S.phase, S.why];
        S.estop = true;
        S.R.estop = true;
        log(S, `${tag} EMERGENCY STOP${flying(S.R) ? ': airborne → controlled landing in place, then motors off' : ': wheels locked'}`, 'warn');
        break;
      case 'teleop':
        S.teleop = !!c.on;
        log(S, `${tag} ${c.on ? 'MANUAL OVERRIDE: operator drives the robot (onboard avoidance stays on)' : 'hand back to AUTONOMOUS'}`, 'op');
        if (!c.on) {
          S.look = 0;
          setState(S, 'look', 'LOOK AROUND', 'back from manual: look around, then plan again');
          S.goal = null;
        }
        break;
      case 'goto':
      case 'investigate': {
        if (S.finished) {
          log(S, `${tag} ${c.type.toUpperCase()} ignored: the mission is over (robot parked, report sent)`, 'warn');
          break;
        }
        const s = clamp(c.s | 0, 0, STOREY.n - 1);
        const res = startSearch(S);
        const g = pointGoal(S, res, s, c.x, c.z);
        if (!g) {
          log(S, `${tag} ${c.type.toUpperCase()} floor ${s} (${c.x.toFixed(1)}, ${c.z.toFixed(1)}): no known route there yet`, 'warn');
          break;
        }
        S.paused = false;
        goTo(S, res, {...g, kind: 'operator', tx: c.x, tz: c.z});
        setState(S, 'go', c.type === 'goto' ? 'OPERATOR WAYPOINT' : 'INVESTIGATE (OPERATOR)', `${who}: go to floor ${s} · ${c.x.toFixed(1)}, ${c.z.toFixed(1)}${g.layer ? ' (hover)' : ''}`);
        log(S, `${tag} ${c.type === 'goto' ? 'GO TO' : 'INVESTIGATE'} floor ${s} · ${c.x.toFixed(1)}, ${c.z.toFixed(1)} → route planned (${g.layer ? 'in the air' : 'on the ground'})`, 'op');
        break;
      }
      case 'rescan': {
        const s = clamp(c.s | 0, 0, STOREY.n - 1);
        const M = Mof(S, s);
        const r = c.r || 2.5;
        let n = 0;
        for (let k = 0; k < M.cam.length; k++) if (M.cam[k] && Math.hypot(covX(M, k) - c.x, covZ(M, k) - c.z) < r) (M.cam[k] = 0), n++;
        S.looked = S.looked.filter((p) => !(p.s === s && Math.hypot(p.x - c.x, p.z - c.z) < r + 1));
        S.floorDone[s] = false;
        S.searchFloor = s;
        log(S, `${tag} RE-SCAN floor ${s} round ${c.x.toFixed(1)}, ${c.z.toFixed(1)} (r ${r} m): ${n} coverage cells reset`, 'op');
        if (!S.paused && !S.teleop && !['victim', 'confirm', 'evaluate'].includes(S.state)) nextGoal(S);
        break;
      }
      case 'nogo': {
        const s = clamp(c.s | 0, 0, STOREY.n - 1);
        const M = Mof(S, s);
        for (const L of ['block', 'noFly', 'noLand']) markRect(M, L, c.x0, c.z0, c.x1, c.z1);
        log(S, `${tag} NO-GO ZONE floor ${s}: x ${Math.min(c.x0, c.x1).toFixed(1)}…${Math.max(c.x0, c.x1).toFixed(1)}, z ${Math.min(c.z0, c.z1).toFixed(1)}…${Math.max(c.z0, c.z1).toFixed(1)}`, 'op');
        if (S.path && !pathValid(S) && !replan(S) && !S.teleop) nextGoal(S);
        break;
      }
      case 'note':
        log(S, `${tag} ${String(c.text || '').slice(0, 120)}`, 'op');
        break;
    }
  }
}
// ground cell (or hover) reachable near a point picked on the map
function pointGoal(S, res, s, x, z) {
  const M = Mof(S, s);
  let best = null;
  for (let dz = -1.5; dz <= 1.5; dz += RES)
    for (let dx = -1.5; dx <= 1.5; dx += RES) {
      const i = idx(M, x + dx, z + dz);
      if (i < 0) continue;
      const d = Math.hypot(dx, dz);
      const g0 = gAt(res, s, i, 0);
      const g1 = gAt(res, s, i, 1);
      if (Number.isFinite(g0) && M.cls[i] === CLS.FREE && (!best || d + g0 * 0.01 < best.sc)) best = {s, cell: i, layer: 0, x: x + dx, z: z + dz, sc: d + g0 * 0.01};
      else if (Number.isFinite(g1) && !best && d < 0.8) best = {s, cell: i, layer: 1, x: x + dx, z: z + dz, sc: 99, alt: 1.4};
    }
  return best;
}

// ------------------------------------------------------------ the mission tick
// ctx: {ai: {gateT, gateP, fresh, est, latchedT}, camX, camY (above the camera's storey floor), camZ, camS, hfov,
//       heat, smoke(x, y, z)}
export function tickMission(S, dt, ctx) {
  const {R} = S;
  S.T += dt;
  S.camY = ctx.camY;
  applyOps(S);
  if (R.crash && S.state !== 'crashed') {
    S.done = true;
    S.finished = true;
    setState(S, 'crashed', 'FELL THROUGH A HOLE', `the floor gave way under the wheels at ${R.crash.x.toFixed(1)}, ${R.crash.z.toFixed(1)}: fell ${(R.crash.from - R.crash.to).toFixed(1)} m`);
    log(S, `CRASH: drove over a hole at ${R.crash.x.toFixed(1)}, ${R.crash.z.toFixed(1)} and fell ${(R.crash.from - R.crash.to).toFixed(1)} m · mission over`, 'warn');
  }
  const s = sNow(S);
  const Mh = Mof(S, s);
  if (onGround(R)) {
    // the way it came (last ~3 m on the ground): a known collision-free way out when it gets wedged
    const tl = (S.trackBack = S.trackBack || []);
    const lt = tl[tl.length - 1];
    if (!lt || lt.s !== s || Math.hypot(lt.x - R.x, lt.z - R.z) > 0.1) {
      if (lt && lt.s !== s) tl.length = 0;
      tl.push({s, x: R.x, z: R.z});
      if (tl.length > 30) tl.shift();
    }
    if (S.bodyS !== s) {
      if (S.bodyS != null) clearBody(Mof(S, S.bodyS));
      S.bodyS = s;
    }
    markBody(Mh, R.x, R.z);
  }
  // the heat the barometer feels, kept on the map for the operators' heat view (no thermal camera)
  const heat = ctx.heat || 0;
  {
    const i = idx(Mh, R.x, R.z);
    if (i >= 0 && heat > Mh.heat[i]) Mh.heat[i] = heat;
  }
  // camera coverage from the frames the detector actually analysed
  S.smokeFn = ctx.smoke || null;
  if (ctx.ai.fresh) {
    const cs = ctx.camS ?? s;
    addCamera(Mof(S, cs), ctx.camX, ctx.camZ, ctx.camY, R.yaw, ctx.hfov, CAM_RANGE * visAt(S, cs, ctx.camX, ctx.camZ, ctx.camY));
  }
  if (S.done) {
    R.cmd.v = R.cmd.w = R.cmd.vx = R.cmd.vz = 0;
    R.cmd.vy = R.node === 'air' ? -0.3 : 0;
    if (R.alt < 0.01) R.goal = 'drive';
    // still airborne long after the end (could not come straight down): fly to a checked spot and land there
    if (R.node === 'air') {
      S.doneAirT = (S.doneAirT || 0) + dt;
      if (S.doneAirT > 15 && !S.landingAfterDone) {
        S.landingAfterDone = true;
        S.done = false;
        if (!landNearest(S, 'mission over but still airborne')) S.done = true;
      }
    }
    return;
  }
  // e-stop: wheels locked on the ground; in the air a controlled landing in place (cutting 4 props in mid-air
  // would drop 3.9 kg) [A], then everything off until an operator resumes
  if (S.estop) {
    const c = R.cmd;
    c.v = c.w = c.vx = c.vz = 0;
    c.vy = R.node === 'air' ? -0.35 : 0;
    if (R.node === 'air' && R.alt < 0.01) R.goal = 'drive';
    if (R.node !== 'air') R.goal = R.node === 'crouch' ? 'crouch' : 'drive';
    S.phase = 'EMERGENCY STOP';
    S.why = 'stopped by an operator: waiting for RESUME';
    return;
  }
  if (S.teleop) {
    S.phase = 'MANUAL OVERRIDE';
    S.why = 'an operator is driving (onboard avoidance on: bumper, drop check)';
    return; // main.js applies the operator's keys
  }
  if (S.paused) {
    const c = R.cmd;
    c.v = c.w = c.vx = c.vz = 0;
    c.vy = R.node === 'air' ? vyTo(R, S.holdY ?? R.y, 0.3) : 0;
    if (R.node === 'air') holdXY(R, S.holdX ?? R.x, S.holdZ ?? R.z, c);
    S.phase = 'PAUSED';
    S.why = 'paused by an operator: holding position';
    return;
  }
  S.holdX = R.x;
  S.holdY = R.y;
  S.holdZ = R.z;

  // a person, gated ≥ 80 %, and we are free to deal with it
  const est = ctx.ai.est;
  const busy = ['victim', 'confirm', 'evaluate'].includes(S.state) || (R.to && R.node !== 'air');
  if (est && !busy && S.state !== 'home' && !isKnown(S, est)) {
    const res = startSearch(S);
    const g = pickVictimGoal(S, res, est);
    const es = storeyOf(est.y - 0.4);
    log(S, `PersonNet ${(ctx.ai.gateP * 100).toFixed(0)} % ≥ 80 % → person on floor ${es} at ${est.x.toFixed(1)}, ${est.z.toFixed(1)} (range ${est.range.toFixed(1)} m along the camera bearing) · stop and go closer`, 'ai');
    S.est = est;
    if (g) {
      goTo(S, res, g);
      setState(S, 'victim', 'GO TO PERSON', `PersonNet fired: approach to ${MIS.victimMin}-${MIS.victimMax} m for a second look`);
    } else {
      setState(S, 'confirm', 'SECOND LOOK', 'no reachable stand-off point: second look from here');
      S.est.goalFar = true;
    }
  }

  // the barometer / IMU feel hot air (no thermal camera): flag it, make the hot spot a no-go zone, back away
  S.heat = heat;
  S.heatPeak = Math.max(S.heatPeak, heat);
  if (heat >= 0.15) S.heatSecs += dt;
  if (heatFlag(heat) && ['go', 'victim', 'home'].includes(S.state) && !(S.recover > 0)) {
    // the hot air is AHEAD (we were driving into it): mark the ground in front, never the robot's own spot or the
    // way back (v4.1 marked 0.8 m ahead with r 0.95 m: repeated approaches could fence the robot in)
    const hx = R.x + Math.cos(R.yaw) * 1.15;
    const hz = R.z - Math.sin(R.yaw) * 1.15;
    markDisc(Mh, 'block', hx, hz, 0.7);
    markDisc(Mh, 'noFly', hx, hz, 1.0);
    markDisc(Mh, 'noLand', hx, hz, 1.4);
    markDisc(Mh, 'block', R.x, R.z, 0.5, 0);
    (S.heatBlocks = S.heatBlocks || []).push({s, x: hx, z: hz});
    S.heatMarks++;
    (S.hot = S.hot || []).push({s, x: hx, z: hz, t: S.T, heat});
    S.away = [-Math.cos(R.yaw), Math.sin(R.yaw)];
    S.recover = 1.6;
    if (S.T - S.lastHeatLog > 3) {
      S.lastHeatLog = S.T;
      log(S, `hot air on floor ${s}: barometer +${(heat * 12).toFixed(0)} Pa → fire ahead, marked no-go (${S.heatMarks}), back off and re-plan`, 'warn');
    }
  }

  S.airT = R.node === 'air' ? (S.airT || 0) + dt : 0;
  if (S.airT > MIS.maxAir && ['go', 'victim', 'home'].includes(S.state) && S.descends < 8 && S.goal?.kind !== 'survey') {
    S.airT = 0;
    S.descends++;
    log(S, `airborne ${MIS.maxAir} s without arriving → land and plan again`, 'warn');
    landNearest(S, 'airborne too long without arriving');
  }

  const timeUp = S.T > MIS.timeLimit;
  const lowBat = soc(R) < MIS.socReturn;
  if ((timeUp || lowBat) && !['home', 'victim', 'confirm', 'descend', 'done'].includes(S.state)) {
    log(S, timeUp ? 'time limit: return to the start' : `battery ${(soc(R) * 100).toFixed(0)} % < ${MIS.socReturn * 100} %: return to the start`, 'warn');
    goHome(S);
  }

  switch (S.state) {
    case 'start':
    case 'look': {
      if (S.look <= 0) S.look = Math.PI * 2;
      const air = R.node === 'air';
      R.cmd.v = R.cmd.vx = R.cmd.vz = 0;
      R.cmd.vy = air ? vyTo(R, S.airY, 0.4) : 0;
      if (air && S.goal?.tx != null) {
        // aerial look: hold position, face the target, sweep (±40°, a façade survey ±60°)
        const base = Math.atan2(-(S.goal.tz - R.z), S.goal.tx - R.x);
        const wide = S.goal.kind === 'survey';
        const sweep = Math.sin(((S.T - S.stT) / (wide ? 5 : 6)) * Math.PI) * (wide ? 1.05 : 0.7);
        R.cmd.w = clamp(2 * wrapPi(base + sweep - R.yaw), -1, 1);
        holdXY(R, S.goal.x, S.goal.z, R.cmd);
        if (S.T - S.stT > (wide ? MIS.surveyTime : 12)) {
          if (wide) S.surveyed.push({s: S.goal.s, x: S.goal.x, z: S.goal.z});
          else S.aerialDone.push({s: S.goal.s, x: S.goal.tx, z: S.goal.tz});
          S.look = 0;
          nextGoal(S);
        }
        break;
      }
      R.cmd.w = MIS.lookRate;
      S.look -= Math.abs(R.w) * dt;
      if (S.look <= 0.05) {
        S.look = 0;
        nextGoal(S);
      }
      break;
    }
    case 'go':
    case 'victim':
    case 'home': {
      if (S.T - S.lastPlan > 1.0 && S.MM.version() !== S.pathVersion && !R.to && R.node !== 'crouch') {
        S.pathVersion = S.MM.version();
        if (!pathValid(S)) {
          if (!replan(S)) {
            log(S, 'route blocked by what the LiDARs now see: choose a new goal', 'warn');
            if (S.state === 'home') goHome(S, true);
            else retarget(S);
            break;
          }
          log(S, 're-planned around what the LiDARs now see');
        }
      }
      if (S.recover > 0) {
        // back off from what the bumper touched, then re-plan
        S.recover -= dt;
        const c = R.cmd;
        c.v = c.w = c.vx = c.vz = 0;
        if (R.node === 'air') {
          c.vx = S.away[0] * 0.4;
          c.vz = S.away[1] * 0.4;
          c.vy = 0;
        } else c.v = -0.25;
        if (S.recover <= 0) {
          if (S.giveUp) {
            S.giveUp = false;
            // three give-ups in a row while airborne: the air here is too tight (a closed room): land, then think
            if (S.giveUps >= 3 && R.node === 'air') {
              S.giveUps = 0;
              landNearest(S, 'bumping in the air again and again');
            } else nextGoal(S);
          } else if (!replan(S)) retarget(S);
        }
        break;
      }
      const r = follow(S, dt);
      if (r && r.evaluate) {
        S.obst = r.evaluate;
        S.faceT = 0;
        S.reChecked = false;
        S.resume = S.state;
        setState(S, 'evaluate', 'EVALUATE OBSTACLE', `obstacle ${r.evaluate.h.toFixed(2)} m > ${RULE.step} m step, no gap under it: TerrainNet must confirm ≥ 85 % before flying over`);
        break;
      }
      // onboard safety: a mapped drop right ahead of the wheels → stop, mark it, re-plan
      if (onGround(R) && R.cmd.v > 0 && dropAhead(S, 0.6)) {
        R.cmd.v = 0;
        log(S, `drop ahead on floor ${s} (front LiDAR sees no floor): stop, re-plan away from the edge`, 'warn');
        if (!replan(S)) retarget(S);
        break;
      }
      // wedged on the ground (every move touches something): take off vertically and re-plan from the air
      if (R.bump && onGround(R)) S.stuckT = (S.stuckT || 0) + dt;
      else if (!R.bump) S.stuckT = 0;
      if (S.stuckT > 3 && (S.trackBack?.length ?? 0) > 4 && !(S.T - (S.lastBackT ?? -99) < 20)) {
        S.stuckT = 0;
        S.lastBackT = S.T;
        S.backLeft = 2.0;
        S.backFrom = {x: R.x, z: R.z, t: S.T};
        S.trackBack.pop(); // the spot it is stuck on
        setState(S, 'backtrack', 'BACK OUT', 'wedged: reverse along the way it came (known to be clear), then plan again');
        log(S, 'wedged on the ground → back out along its own track, then plan again', 'warn');
        break;
      }
      if (S.stuckT > 6 && soc(R) > MIS.socReturn) {
        S.stuckT = 0;
        S.recover = 0;
        S.cruise = 1.2;
        S.airY = s * H + 1.2;
        setState(S, 'escape', 'ESCAPE BY AIR', 'wedged between obstacles on the ground: take off vertically and re-plan from the air');
        log(S, 'wedged on the ground → take off vertically, re-plan from the air', 'warn');
        break;
      }
      // bumper: something the map did not have
      if (R.bump) {
        S.bumpT += dt;
        if (S.bumpT > 1.2) {
          S.bumpT = 0;
          const b = R.bump;
          let bx = Math.min(b.max[0], Math.max(b.min[0], R.x));
          let bz = Math.min(b.max[2], Math.max(b.min[2], R.z));
          // the centre is inside the bounding box of what it touched (a rotated piece): the contact is at the
          // bumper in the direction of travel, never under the robot itself
          if (Math.hypot(R.x - bx, R.z - bz) < 0.3) {
            const dir = R.cmd.v < 0 || R.v < 0 ? -1 : 1;
            bx = R.x + Math.cos(R.yaw) * 0.45 * dir;
            bz = R.z - Math.sin(R.yaw) * 0.45 * dir;
          }
          // the same spot again: the mark grows. Five bumps in 30 s: this goal is not worth it, take another
          S.bumpLog = (S.bumpLog || []).filter((q) => S.T - q.t < 30);
          S.bumpLog.push({t: S.T, x: bx, z: bz});
          const again = S.bumpLog.filter((q) => Math.hypot(q.x - bx, q.z - bz) < 0.4).length;
          const rb = again >= 2 ? 0.25 : 0.12;
          markDisc(Mh, R.node === 'air' ? 'noFly' : 'block', bx, bz, rb);
          markDisc(Mh, 'block', R.x, R.z, 0.3, 0); // never under the robot itself
          (S.bumps = S.bumps || []).push({s, x: bx, z: bz, r: rb, layer: R.node === 'air' ? 'noFly' : 'block'});
          if (S.bumpLog.length >= 5 && S.goal) {
            log(S, `bumped ${S.bumpLog.length} times in 30 s on the way to this ${S.goal.kind}: give it up, choose another goal`, 'warn');
            const g = S.goal;
            if (g.kind === 'view') S.looked.push({s: g.s, x: g.x, z: g.z});
            if (g.kind === 'survey') S.surveyed.push({s: g.s, x: g.x, z: g.z});
            if (g.kind === 'scout' || g.kind === 'aerial') S.aerialDone.push({s: g.s, x: g.cx ?? g.tx ?? g.x, z: g.cz ?? g.tz ?? g.z});
            S.giveUps = (S.giveUps || 0) + 1;
            S.bumpLog = [];
            S.giveUp = S.goal.kind !== 'home' && S.goal.kind !== 'victim';
          }
          const dd = Math.hypot(R.x - bx, R.z - bz) || 1;
          S.away = [(R.x - bx) / dd, (R.z - bz) / dd];
          S.recover = 1.0;
          log(S, 'bumper: unseen obstacle marked, back off and re-plan', 'warn');
        }
      } else S.bumpT = 0;
      if (r === 'arrived') arrived(S);
      break;
    }
    case 'backtrack': {
      // drive backwards to the previous track points (the robot came forward along them)
      const c = R.cmd;
      c.v = c.w = c.vx = c.vz = c.vy = 0;
      const tl = S.trackBack || [];
      let p = tl[tl.length - 1];
      while (p && Math.hypot(p.x - R.x, p.z - R.z) < 0.15) {
        tl.pop();
        p = tl[tl.length - 1];
      }
      const noProgress = S.T - S.backFrom.t > 4 && Math.hypot(R.x - S.backFrom.x, R.z - S.backFrom.z) < 0.1;
      if (!p || S.backLeft <= 0 || S.T - S.stT > 25 || noProgress) {
        if (noProgress) log(S, 'cannot back out (touching on every side): plan again (it may lift off)', 'warn');
        if (!R.goal || R.goal === 'drive') nextGoal(S);
        break;
      }
      // heading of the robot's REAR toward the point: reverse with steering
      const back = Math.atan2(-(p.z - R.z), p.x - R.x);
      const e = wrapPi(back - (R.yaw + Math.PI));
      c.w = clamp(2.2 * e, -MOT.wMax, MOT.wMax); // turning the body turns its rear the same way
      c.v = Math.abs(e) < 0.6 ? -0.3 : 0;
      S.backLeft -= Math.abs(R.v) * dt;
      break;
    }
    case 'probe': {
      // face a top-LiDAR-only obstacle so the vertical front LiDAR measures the gap under it
      R.cmd.v = R.cmd.vx = R.cmd.vz = R.cmd.vy = 0;
      const g = S.goal;
      const e = wrapPi(Math.atan2(-(g.tz - R.z), g.tx - R.x) - R.yaw);
      R.cmd.w = Math.abs(e) > 0.04 ? clamp(2 * e, -0.8, 0.8) : 0;
      if (Math.abs(e) < 0.08 && !S.faceT) S.faceT = S.T;
      if ((S.faceT && S.T - S.faceT > 0.8) || S.T - S.stT > 6) {
        const M = Mof(S, g.s);
        for (let dz = -0.6; dz <= 0.6; dz += RES) for (let dx = -0.6; dx <= 0.6; dx += RES) S.probed.add(g.s * 1e7 + idx(M, g.tx + dx, g.tz + dz));
        const i = idx(M, g.tx, g.tz);
        log(S, `front LiDAR profile: ${M.cls[i] === CLS.CROUCH ? 'a crawl gap under it → crouch through' : M.cls[i] === CLS.FREE ? 'room to drive under it' : 'solid, no gap'}`, 'info');
        if (g.then === 'victim' && S.est) retarget(S);
        else if (g.then === 'home') goHome(S);
        else nextGoal(S);
      }
      break;
    }
    case 'descend': {
      R.cmd.v = R.cmd.w = R.cmd.vx = R.cmd.vz = 0;
      R.cmd.vy = R.node === 'air' ? -0.3 : 0;
      // the props touched something on the way down (debris, furniture): slide off it
      if (R.bumpV) {
        const b = R.bumpV;
        const bx = Math.min(b.max[0], Math.max(b.min[0], R.x));
        const bz = Math.min(b.max[2], Math.max(b.min[2], R.z));
        const dd = Math.hypot(R.x - bx, R.z - bz) || 1;
        S.away = [(R.x - bx) / dd || 1, (R.z - bz) / dd];
        S.slideT = 1.0;
      }
      if (S.slideT > 0) {
        S.slideT -= dt;
        R.cmd.vx = S.away[0] * 0.3;
        R.cmd.vz = S.away[1] * 0.3;
      }
      if (R.alt < 0.01) R.goal = 'drive';
      S.descendT = R.node === 'air' ? (S.descendT || 0) + dt : 0;
      if (S.descendT > 60 && !R.forceLand) {
        // neither down nor up for a minute (debris under the prop disc, a table top above): set it down anyway,
        // as a pilot would. Risk: a prop may touch the debris. Logged for the operators.
        R.forceLand = true;
        log(S, 'FORCED LANDING: no clear spot reachable for 60 s · setting down here, props may touch debris', 'warn');
      }
      if (R.node === 'drive' && R.alt < 0.01) {
        R.forceLand = false;
        S.descendT = 0;
        nextGoal(S);
      } else if (S.T - S.stT > 25 && R.node === 'air') {
        log(S, 'cannot land here (something under the props): fly to a checked landing spot', 'warn');
        if (!landNearest(S, 'something under the props')) S.stT = S.T;
      }
      break;
    }
    case 'escape': {
      R.cmd.v = R.cmd.w = R.cmd.vx = R.cmd.vz = 0;
      R.goal = 'air';
      R.cmd.vy = R.node === 'air' ? vyTo(R, S.airY, 0.6) : 0;
      // the props touched something on the way up (a table top): slide away from it, then climb again
      if (R.bumpV) {
        const b = R.bumpV;
        const bx = Math.min(b.max[0], Math.max(b.min[0], R.x));
        const bz = Math.min(b.max[2], Math.max(b.min[2], R.z));
        const dd = Math.hypot(R.x - bx, R.z - bz) || 1;
        S.away = [(R.x - bx) / dd, (R.z - bz) / dd];
        S.slideT = 1.2;
      }
      if (S.slideT > 0) {
        S.slideT -= dt;
        R.cmd.vx = S.away[0] * 0.3;
        R.cmd.vz = S.away[1] * 0.3;
        R.cmd.vy = 0;
      }
      if (R.node === 'air' && R.y > S.airY - 0.1) {
        S.flights++;
        nextGoal(S);
      } else if (S.T - S.stT > 25) {
        log(S, 'escape by air failed (no room to climb here): land and plan again', 'warn');
        S.descends++;
        if (R.node === 'air' && R.alt > 0.2) landNearest(S, 'no room to climb here');
        else setState(S, 'descend', 'LAND IN PLACE', 'no room to climb: come down and plan again');
      }
      break;
    }
    case 'evaluate': {
      R.cmd.v = R.cmd.vx = R.cmd.vz = R.cmd.vy = 0;
      const o = S.obst;
      const e = wrapPi(Math.atan2(-(o.z - R.z), o.x - R.x) - R.yaw);
      R.cmd.w = Math.abs(e) > 0.05 ? clamp(2 * e, -0.8, 0.8) : 0;
      const p = ctx.ai.gateT;
      const facing = Math.abs(e) < 0.12;
      if (facing && !S.faceT) S.faceT = S.T;
      if (facing && S.T - S.faceT > 0.6 && !S.reChecked) {
        S.reChecked = true;
        const now = firstObstacle(S, S.k);
        if (!now) {
          log(S, 'front LiDAR profiled the ground ahead: nothing to fly over, re-plan', 'info');
          if (!replan(S)) nextGoal(S);
          else setState(S, S.resume ?? 'go');
          break;
        }
        S.obst = now;
      }
      if (facing && ctx.ai.latchedT && S.reChecked) {
        const d = Math.hypot(o.x - R.x, o.z - R.z);
        S.evals.push({t: S.T, ok: true, p, h: o.h, d, s});
        log(S, `TerrainNet ${(p * 100).toFixed(0)} % ≥ 85 % at ${d.toFixed(2)} m · obstacle ${o.h.toFixed(2)} m confirmed impassable → halt, kneel & flip, fly over`, 'ai');
        S.airSegChecked = S.k;
        S.flights++;
        setState(S, S.resume ?? 'go', 'FLY OVER', 'camera confirmed the obstacle: transform and fly over it');
      } else if (S.T - S.stT > MIS.evalTimeout + (facing ? 0 : 3)) {
        S.evals.push({t: S.T, ok: false, p, h: o.h, s});
        log(S, `TerrainNet ${(p * 100).toFixed(0)} % < 85 % after ${MIS.evalTimeout} s: camera does not confirm → do not fly, mark it blocked and re-route`, 'warn');
        markDisc(Mof(S, o.s ?? s), 'block', o.x, o.z, 0.5);
        if (!replan(S)) nextGoal(S);
        else setState(S, S.resume ?? 'go', 'RE-ROUTE', 'TerrainNet did not confirm: going round');
      }
      break;
    }
    case 'confirm': {
      // second look at the person from the stand-off point
      R.cmd.v = R.cmd.vx = R.cmd.vz = 0;
      const est2 = S.est;
      const air = R.node === 'air';
      R.cmd.vy = air ? vyTo(R, S.airY, 0.4) : 0;
      if (air) holdXY(R, S.goal?.x ?? R.x, S.goal?.z ?? R.z, R.cmd);
      const e = wrapPi(Math.atan2(-(est2.z - R.z), est2.x - R.x) - R.yaw);
      R.cmd.w = clamp(2 * e, -0.8, 0.8);
      const facing = Math.abs(e) < 0.2;
      const again = ctx.ai.est && Math.hypot(ctx.ai.est.x - est2.x, ctx.ai.est.z - est2.z) < 1.2 && Math.abs(ctx.ai.est.y - est2.y) < 1.5;
      if (!S.confirmFrom && facing) S.confirmFrom = S.T;
      if (facing && again && S.T - (S.confirmFrom ?? S.T) > 0.4) {
        const e2 = ctx.ai.est;
        const vs = storeyOf(e2.y - 0.4);
        const v = {id: `S${S.victims.length + 1}`, s: vs, x: (est2.x + e2.x) / 2, y: e2.y, z: (est2.z + e2.z) / 2, p: ctx.ai.gateP, t: S.T, range: Math.hypot(e2.x - R.x, e2.z - R.z), air};
        v.err = 0.05 + 0.02 * v.range; // [A] σ: LiDAR 2 cm + bearing ~1° × range
        S.victims.push(v);
        markDisc(Mof(S, vs), 'noFly', v.x, v.z, 0.5); // never fly over a person (prop wash, debris)
        log(S, `${v.id} CONFIRMED by the second look (PersonNet ${(v.p * 100).toFixed(0)} %) on floor ${vs} at x ${v.x.toFixed(2)}, z ${v.z.toFixed(2)} · report sent to the control room`, 'ok');
        S.lastConfirmed = v;
        S.confirmFrom = null;
        S.est = null;
        nextGoal(S);
      } else if (S.T - S.stT > MIS.confirmTimeout + 2) {
        if (Math.hypot(est2.x - R.x, est2.z - R.z) > MIS.victimMax + 1) {
          log(S, 'second look from too far: not confirmed, not rejected · keep searching', 'warn');
          S.confirmFrom = null;
          S.est = null;
          nextGoal(S);
          break;
        }
        S.rejected.push({s: storeyOf(est2.y - 0.4), x: est2.x, z: est2.z, t: S.T});
        log(S, `second look: PersonNet ${(ctx.ai.gateP * 100).toFixed(0)} % < 80 % → false alarm rejected, keep searching`, 'warn');
        S.confirmFrom = null;
        S.est = null;
        nextGoal(S);
      }
      break;
    }
  }
}

function isKnown(S, e) {
  const s = storeyOf(e.y - 0.4);
  const near = (v) => v.s === s && Math.hypot(v.x - e.x, v.z - e.z) < MIS.dupR;
  return S.victims.some(near) || S.rejected.some(near);
}

function arrived(S) {
  const g = S.goal;
  S.giveUps = 0;
  if (!g) return nextGoal(S);
  if (g.kind === 'victim') {
    S.confirmFrom = null;
    if (g.alt) S.cruise = g.alt;
    S.airY = S.R.y;
    setState(S, 'confirm', 'SECOND LOOK', 'at the stand-off point: PersonNet must fire again');
    return;
  }
  if (g.kind === 'land') {
    if (S.landingAfterDone) {
      S.done = true;
      setState(S, 'done', 'REPORT', 'landed at a checked spot: final report');
      return;
    }
    return nextGoal(S);
  }
  if (g.kind === 'probe') {
    S.faceT = 0;
    setState(S, 'probe', 'PROBE · MEASURE THE GAP', 'top LiDAR alone saw it: face it so the vertical LiDAR measures what is under it');
    return;
  }
  if (g.kind === 'home') {
    // back in the yard, the best place to survey from: floors written off as "no way in" get one more try
    // (only if it really reached the start: "home" may be the nearest reachable point inside)
    const atStart = Math.hypot(S.R.x - S.site.start.x, S.R.z - S.site.start.z) < 1;
    const retry = S.floorNote.findIndex((n, k) => n.startsWith('no way in') && !(S.floorRetry ?? [])[k]);
    if (retry >= 0 && atStart && !S.rtb && soc(S.R) > MIS.socReturn + 0.15 && S.T < MIS.timeLimit - 300) {
      for (let k = 0; k < S.floorNote.length; k++)
        if (S.floorNote[k].startsWith('no way in')) {
          (S.floorRetry = S.floorRetry || [])[k] = true;
          S.floorDone[k] = false;
          S.floorNote[k] = '';
        }
      S.searchFloor = retry;
      log(S, `back at the start with ${(soc(S.R) * 100).toFixed(0)} % battery: try again to find a way into floor ${retry}`, 'info');
      return nextGoal(S);
    }
    S.done = true;
    S.finished = true;
    setState(S, 'done', 'REPORT', 'back at the start: final report');
    log(S, `mission complete: ${S.victims.length} person(s) confirmed on ${new Set(S.victims.map((v) => v.s)).size} floor(s), ${S.rejected.length} false alarm(s) rejected`, 'ok');
    return;
  }
  if (g.kind === 'aerial' || g.kind === 'scout' || g.kind === 'survey') S.cruise = Math.max(S.R.y - g.s * H, g.alt);
  if (g.kind === 'scout') S.aerialDone.push({s: g.s, x: g.x, z: g.z}, {s: g.s, x: g.cx, z: g.cz});
  if (g.kind === 'view') S.looked.push({s: g.s, x: g.x, z: g.z});
  S.airY = S.R.y;
  S.look = Math.PI * 2;
  const ph = {aerial: 'LOOK DOWN FROM THE AIR', survey: `SURVEY THE FAÇADE · FLOOR ${g.s}`, operator: 'LOOK AROUND (OPERATOR POINT)'}[g.kind] ?? 'LOOK AROUND';
  const why = g.kind === 'aerial' ? 'hover beside the raised surface: the camera looks down on it' : g.kind === 'survey' ? 'hover outside facing the building: the LiDARs look for a way in and map the floor through it' : 'turn on the spot: the camera sweeps all round';
  setState(S, 'look', ph, why);
}

function nextGoal(S) {
  if (S.rtb) return goHome(S);
  const res = startSearch(S);
  const s = S.searchFloor;
  const v = pickViewpoint(S, res, s);
  if (v) {
    goTo(S, res, v);
    setState(S, 'go', `SEARCH FLOOR ${s} · GO TO VIEWPOINT`, `viewpoint shows ${v.gain} unseen cells (${(v.gain * COV * COV).toFixed(0)} m²) to the camera`);
    return;
  }
  const okAir = soc(S.R) > MIS.socReturn + 0.1;
  const sc = okAir ? pickScout(S, res, s) : null;
  if (sc) {
    goTo(S, res, sc);
    S.cruise = sc.alt;
    setState(S, 'go', `SEARCH FLOOR ${s} · FLY TO SCOUT`, `${sc.n} unseen cells (${(sc.n * COV * COV).toFixed(0)} m²) the wheels cannot reach: fly there and look from the air`);
    log(S, `floor ${s}: no ground route to ${(sc.n * COV * COV).toFixed(0)} m² of unsearched floor → scout it from the air`, 'info');
    return;
  }
  const a = okAir ? pickAerial(S, res, s) : null;
  if (a) {
    goTo(S, res, a);
    S.cruise = a.alt;
    setState(S, 'go', `SEARCH FLOOR ${s} · FLY UP TO LOOK`, `raised surface (${a.n} cells) a ground camera cannot see into`);
    log(S, `floor ${s}: raised surface unseen → fly up and look down on it`, 'info');
    return;
  }
  // nothing more to do from here on this storey: perhaps there is no way in yet → survey the façade
  const cov = coverage(S, s);
  if (s > 0 && okAir && cov < 0.6) {
    const sv = pickSurvey(S, res, s);
    if (sv) {
      goTo(S, res, sv);
      S.cruise = sv.alt;
      setState(S, 'go', `FLOOR ${s} · FLY UP THE FAÇADE`, `no known way into floor ${s} yet: hover outside facing the building to find an opening`);
      log(S, `floor ${s}: ${(cov * 100).toFixed(0)} % searched, no known way in → survey the façade from outside (${sv.x.toFixed(1)}, ${sv.z.toFixed(1)})`, 'info');
      return;
    }
  }
  if (cov < 0.6 && !S.unstuckAt?.[s] && forgetBumps(S)) {
    (S.unstuckAt = S.unstuckAt || {})[s] = S.T;
    return nextGoal(S);
  }
  // never write a floor off from mid-air (a scout climb inside a closed room has no route anywhere): land, then decide
  if (!S.floorDone[s] && cov < 0.6 && flying(S.R) && S.descends < 8) {
    S.descends++;
    landNearest(S, `no route to floor ${s} from here in the air`);
    return;
  }
  // boxed in right here (not even the start is reachable): a local problem, not the floor's. Probe or lift out first.
  if (!S.floorDone[s] && cov < 0.6 && (S.trapTries || 0) < 6) {
    const M0 = S.MM.floors[0];
    if (!Number.isFinite(gAt(res, 0, idx(M0, S.site.start.x, S.site.start.z), 0))) {
      S.trapTries = (S.trapTries || 0) + 1;
      if (tryProbe(S, res, S.site.start.x, S.site.start.z, 'next')) return;
      if (onGround(S.R) && soc(S.R) > MIS.socReturn && canLiftHere(S)) {
        S.cruise = 1.2;
        S.airY = sNow(S) * H + 1.2;
        setState(S, 'escape', 'ESCAPE BY AIR', 'boxed in on the ground: lift off and plan again from the air');
        log(S, 'boxed in here (not even the start is reachable): lift off and plan again before giving up on a floor', 'warn');
        return;
      }
    }
  }
  if (!S.floorDone[s]) {
    S.floorDone[s] = true;
    S.floorNote[s] = cov >= 0.6 ? `searched (${(cov * 100).toFixed(0)} % of the floor seen)` : `no way in found (${(cov * 100).toFixed(0)} % seen)`;
    log(S, `floor ${s} ${S.floorNote[s]}`, cov >= 0.6 ? 'ok' : 'warn');
  }
  const nxt = S.floorDone.findIndex((d) => !d);
  if (nxt >= 0 && okAir && S.T < MIS.timeLimit) {
    S.searchFloor = nxt;
    log(S, `→ next: floor ${nxt}`, 'info');
    return nextGoal(S);
  }
  goHome(S);
}

function goHome(S, blocked) {
  const {MM, site} = S;
  const res = startSearch(S);
  const M0 = MM.floors[0];
  const i = idx(M0, site.start.x, site.start.z);
  let goal = null;
  if (Number.isFinite(gAt(res, 0, i, 0))) goal = {s: 0, cell: i, layer: 0, kind: 'home'};
  else if ((S.bumps?.length || S.heatBlocks?.length) && !S.homeUnstuck && forgetBumps(S)) {
    S.homeUnstuck = true;
    return goHome(S, blocked);
  }
  else if (tryProbe(S, res, site.start.x, site.start.z, 'home')) return;
  else {
    // the reachable ground cell nearest to the start (on the ground floor, else on the lowest reachable floor)
    for (let s = 0; s < MM.n && !goal; s++) {
      const M = MM.floors[s];
      let best = Infinity;
      for (let j = 0; j < M.cls.length; j++) {
        if (!Number.isFinite(gAt(res, s, j, 0)) || M.cls[j] !== CLS.FREE) continue;
        const d = Math.hypot(M.x0 + ((j % M.nx) + 0.5) * RES - site.start.x, M.z0 + (Math.floor(j / M.nx) + 0.5) * RES - site.start.z);
        if (d < best) {
          best = d;
          goal = {s, cell: j, layer: 0, kind: 'home'};
        }
      }
    }
  }
  if (!goal && !S.homeUnstuck && forgetBumps(S)) {
    S.homeUnstuck = true;
    return goHome(S, blocked);
  }
  if (!goal && flying(S.R) && S.descends < 8) {
    S.descends++;
    log(S, 'no route home from the air → land at a checked spot and plan again', 'warn');
    landNearest(S, 'no known route home from the air');
    return;
  }
  if (!goal) {
    S.done = true;
    S.finished = true;
    setState(S, 'done', 'REPORT', 'no route home: report from here');
    return;
  }
  goTo(S, res, goal);
  setState(S, 'home', 'RETURN TO BASE', S.rtb ? 'operator asked: back to the start along the map' : 'search finished: back to the start along the map');
  log(S, `${blocked ? 'new route' : 'returning'} to the start${goal.s ? ` (nearest reachable point, floor ${goal.s})` : ''}`, 'info');
}

// room for the 1.23 m prop disc to lift straight up from where the robot stands (same rule as a planned take-off)
// (only what is OVERHEAD matters for a straight climb: a table top, a beam, a lintel within the 0.68 m disc)
function canLiftHere(S) {
  const st = sNow(S);
  const M = Mof(S, st);
  const r = PCOST.clearO;
  for (let dz = -r; dz <= r; dz += RES)
    for (let dx = -r; dx <= r; dx += RES) {
      if (dx * dx + dz * dz > r * r) continue;
      const i = idx(M, S.R.x + dx, S.R.z + dz);
      if (i >= 0 && M.lo[i] >= RULE.gapCrouch && M.lo[i] < 1.7) return false; // tables, beams; a 2.1 m lintel is above the climb
    }
  return true;
}

// come down: fly to the nearest landing spot the planner trusts (flat, profiled floor, clear of anything overhead),
// never straight down (straight down may be a hole, or debris under the props). Falls back to 'descend'.
function landNearest(S, why) {
  const res = startSearch(S);
  const {MM} = S;
  let best = null;
  for (let st = 0; st < MM.n; st++) {
    const M = MM.floors[st];
    for (let i = 0; i < M.cls.length; i++) {
      const g = gAt(res, st, i, 0);
      if (!Number.isFinite(g) || !landOK(S.C, st, i)) continue;
      if (!best || g < best.g) best = {s: st, cell: i, layer: 0, g, kind: 'land', x: M.x0 + ((i % M.nx) + 0.5) * RES, z: M.z0 + (Math.floor(i / M.nx) + 0.5) * RES};
    }
  }
  if (best) {
    goTo(S, res, best);
    setState(S, 'go', 'LAND AT A CHECKED SPOT', `${why}: fly to the nearest flat, profiled floor (floor ${best.s}, ${best.x.toFixed(1)}, ${best.z.toFixed(1)}) and land there`);
    return true;
  }
  S.descends++;
  setState(S, 'descend', 'LAND IN PLACE', `${why}: no checked landing spot known, come straight down`);
  return false;
}

// bumper marks are small and permanent: when they (and only they) leave the robot no way, forget them once
function forgetBumps(S) {
  // hot-air marks next to the robot, if the air here has cooled (the barometer reads below the warm level now)
  const s = sNow(S);
  const near = (S.heatBlocks || []).filter((h) => h.s === s && Math.hypot(h.x - S.R.x, h.z - S.R.z) < 2.2);
  const cool = (S.heat || 0) < 0.25 && near.length > 0;
  if (!S.bumps?.length && !cool) return false;
  for (const b of S.bumps || []) markDisc(Mof(S, b.s), b.layer, b.x, b.z, b.r ?? 0.25, 0);
  if (cool) {
    for (const h of near) markDisc(Mof(S, h.s), 'block', h.x, h.z, 0.7, 0);
    S.heatBlocks = S.heatBlocks.filter((h) => !near.includes(h));
  }
  log(S, `no way out: forget ${S.bumps?.length ?? 0} bumper mark(s)${cool ? ` and ${near.length} hot-air mark(s) next to the robot (air here has cooled)` : ''}, plan again`, 'warn');
  S.bumps = [];
  return true;
}

// the route to a person was lost: a new stand-off point, else a probe, else the second look from here
function retarget(S) {
  if (S.state !== 'victim' && !(S.state === 'probe' && S.est)) return nextGoal(S);
  const res = startSearch(S);
  const g = pickVictimGoal(S, res, S.est);
  if (g) {
    goTo(S, res, g);
    setState(S, 'victim', 'GO TO PERSON', 'new route to the person');
  } else if (!tryProbe(S, res, S.est.x, S.est.z, 'victim')) {
    S.est.goalFar = true;
    S.airY = S.R.y;
    setState(S, 'confirm', 'SECOND LOOK', 'no reachable stand-off point: second look from here');
  }
}

// cells the top LiDAR alone has seen (height unknown) on the robot's storey: the cheapest one to face that leads
// toward (tx, tz)
function tryProbe(S, res, tx, tz, then) {
  const s = sNow(S);
  const M = Mof(S, s);
  if (S.probes >= MIS.maxProbes) return false;
  let best = null;
  for (let i = 0; i < M.cls.length; i++) {
    if (!M.unkH[i] || S.probed.has(s * 1e7 + i)) continue;
    const x = M.x0 + ((i % M.nx) + 0.5) * RES;
    const z = M.z0 + (Math.floor(i / M.nx) + 0.5) * RES;
    const dT = Math.hypot(x - tx, z - tz);
    for (let a = 0; a < 8; a++) {
      const px = x + Math.cos((a / 4) * Math.PI) * 0.9;
      const pz = z + Math.sin((a / 4) * Math.PI) * 0.9;
      const j = idx(M, px, pz);
      if (j < 0 || M.cls[j] !== CLS.FREE || !groundOK(S.C, s, j)) continue;
      const g = gAt(res, s, j, 0);
      if (!Number.isFinite(g)) continue;
      const jq = idx(M, 2 * x - px, 2 * z - pz);
      const conn = jq >= 0 && M.cls[jq] === CLS.FREE && !Number.isFinite(gAt(res, s, jq, 0));
      const score = g + 2 * dT - (conn ? 60 : 0);
      if (!best || score < best.score) best = {s, cell: j, layer: 0, kind: 'probe', x: px, z: pz, tx: x, tz: z, score, then};
    }
  }
  if (!best) return false;
  S.probes++;
  goTo(S, res, best);
  setState(S, 'go', 'GO TO PROBE', 'no known way: measure an obstacle only the top LiDAR has seen (it may have a gap under it)');
  log(S, `no known route ${then === 'home' ? 'home' : then === 'next' ? 'out of here (toward the start)' : 'to the person'} → probe the obstacle at ${best.tx.toFixed(1)}, ${best.tz.toFixed(1)} with the vertical LiDAR`, 'info');
  return true;
}

export {landOK, approach};
