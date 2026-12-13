// v4.0 autonomous search & rescue in 3D. The robot does not know where the victims are: it must FIND them with the
// person detector, so the camera has to look at every part of the site. What the networks decide here:
//
//   PersonNet  ≥ 80 % (gated)  → stop, estimate where the person is (camera bearing + LiDAR range along it), drive or
//                                fly to a point 1.0-1.6 m away, take a SECOND LOOK: confirmed → report with position;
//                                not confirmed → logged as a rejected false alarm. Victims found = victims the net saw.
//   TerrainNet ≥ 85 % (gated)  → before any fly-over, facing the obstacle: impassable confirmed → transform and fly.
//                                Not confirmed within 5 s → the obstacle is marked blocked and the route is re-planned.
//
// Search plan: (1) look around at the start, (2) drive to the viewpoint that shows the camera the most unseen ground
// per second of travel and look around there, repeat, (3) when the ground is covered, fly up to look at raised
// surfaces a ground camera cannot see (a pancaked slab), (4) return to the start, (5) final report.
import {approach, clamp, wrapPi} from './lib.js';
import {addCamera, markBody, CAM_RANGE, CLS, COV, covIdx, covX, covZ, idx, lineOfSight, markDisc, RES, RULE} from './map.js';
import {heatFlag} from './fire.js';
import {backtrack, buildCost, groundOK, landOK, search, waypoints} from './planner.js';
import {flying, MOT, onGround, ready, soc} from './robotsim.js';

export const MIS = {
  lookRate: 0.55, // rad/s turning in place while looking around (camera ~96° wide: a full turn in ~11 s)
  evalTimeout: 5, // s for TerrainNet to confirm an obstacle before re-routing
  confirmTimeout: 5, // s for the second look
  victimMin: 1.0, // stop this far from a found person (m) …
  victimMax: 1.6,
  dupR: 1.5, // detections within this distance of a known / rejected one are the same
  hoverDist: 2.4, // aerial look: this far from the raised surface
  hoverAbove: 1.0, // and this high above it
  cruiseMargin: 0.7, // fly this far above the highest thing under the route
  minGain: 3, // fewer unseen coverage cells than this: the ground search is over
  timeLimit: 900, // s
  socReturn: 0.3, // go home below this state of charge
  maxAir: 45, // [A] s of continuous flight before giving up on that route (battery)
  maxProbes: 20, // [A] probes of top-LiDAR-only obstacles per mission
};

export function createMission(R, M, site) {
  return {
    R,
    M,
    site,
    C: null,
    state: 'start',
    phase: 'LOOK AROUND',
    why: 'first look around at the start point',
    path: null,
    k: 0,
    goal: null, // {cell, layer, kind, ...}
    look: 0, // radians left to turn
    T: 0,
    stT: 0,
    victims: [], // confirmed {id, x, y, z, p, t, err}
    rejected: [], // {x, z, t}
    events: [],
    flights: 0,
    evals: [],
    lastPlan: -9,
    aerialDone: [],
    probed: new Set(),
    looked: [],
    descends: 0,
    heatMarks: 0,
    heatPeak: 0,
    heatSecs: 0,
    lastHeatLog: -99,
    probes: 0,
    cruise: 1.0,
    bumpT: 0,
    done: false,
    camY: 0.45,
    gainLeft: null,
  };
}

const log = (S, msg, kind = 'info') => {
  S.events.push({t: S.T, msg, kind});
  if (S.events.length > 200) S.events.shift();
};
const setState = (S, st, phase, why) => {
  S.state = st;
  S.stT = S.T;
  if (phase) S.phase = phase;
  if (why) S.why = why;
};

function ensureCost(S) {
  if (!S.C || S.C.version !== S.M.version) S.C = buildCost(S.M);
  return S.C;
}

// ------------------------------------------------------------ goals
function startSearch(S) {
  const {R, M} = S;
  const C = ensureCost(S);
  const c = idx(M, R.x, R.z);
  return search(M, C, c, flying(R) ? 1 : 0, {noAir: soc(R) < MIS.socReturn});
}

// best ground viewpoint: unseen coverage per unit cost
// picture clarity at a point: smoke from the fire shortens the distance at which the detector can use a frame
export const visAt = (S, x, z, y = 0.45) => 1 - 0.6 * (S.smokeFn ? S.smokeFn(x, y, z) : 0);

function pickViewpoint(S, res) {
  const {M, R} = S;
  const camY = 0.45;
  let best = null;
  let total = 0;
  for (let c = 0; c < M.cam.length; c++) if (!M.cam[c] && interesting(S, c, camY)) total++;
  S.gainLeft = total;
  if (total < MIS.minGain) return null;
  const r2 = CAM_RANGE * 0.85;
  // candidates on a 0.5 m lattice, ranked first by a quick upper bound (no line of sight), then checked properly
  const cands = [];
  for (let z = S.site.z0 + 0.25; z < S.site.z1; z += 0.5)
    for (let x = S.site.x0 + 0.25; x < S.site.x1; x += 0.5) {
      const i = idx(M, x, z);
      if (i < 0 || !groundOK(M, S.C, i) || M.cls[i] !== CLS.FREE || S.looked.some((p) => Math.hypot(p.x - x, p.z - z) < 0.75)) continue;
      const g = res.g[i * 2];
      if (!Number.isFinite(g)) continue;
      let ub = 0;
      const rv = r2 * visAt(S, x, z);
      for (let dz = -rv; dz <= rv; dz += COV)
        for (let dx = -rv; dx <= rv; dx += COV) {
          if (dx * dx + dz * dz > rv * rv) continue;
          const c = covIdx(M, x + dx, z + dz);
          if (c >= 0 && !M.cam[c] && interesting(S, c, camY)) ub++;
        }
      if (ub >= MIS.minGain) cands.push({i, x, z, g, ub: ub / (g / MOT.vDrive + 14)});
    }
  cands.sort((a, b) => b.ub - a.ub);
  for (const {i, x, z, g} of cands.slice(0, 80)) {
    let gain = 0;
    const rv = r2 * visAt(S, x, z);
    for (let dz = -rv; dz <= rv; dz += COV)
      for (let dx = -rv; dx <= rv; dx += COV) {
        if (dx * dx + dz * dz > rv * rv) continue;
        const c = covIdx(M, x + dx, z + dz);
        if (c < 0 || M.cam[c] || !interesting(S, c, camY)) continue;
        if (lineOfSight(M, x, z, camY, covX(M, c), covZ(M, c))) gain++;
      }
    if (gain < MIS.minGain) continue;
    const score = gain / (g / MOT.vDrive + 14);
    if (!best || score > best.score) best = {cell: i, layer: 0, score, gain, kind: 'view', x, z};
    }
  return best;
}
// a coverage cell worth looking at from a ground camera: inside the site, not a wall, low enough to see the top of
function interesting(S, c, camY) {
  const {M, site} = S;
  const x = covX(M, c);
  const z = covZ(M, c);
  if (x < site.x0 + 0.2 || x > site.x1 - 0.2 || z < site.z0 + 0.2 || z > site.z1 - 0.2) return false;
  const i = idx(M, x, z);
  if (M.cls[i] === CLS.WALL) return false;
  return !(M.camTop[c] > camY - 0.3 && M.camTop[c] > 0.9);
}

// raised surfaces nobody has looked down on: cluster them, hover beside the biggest cluster
function pickAerial(S, res) {
  const {M} = S;
  const cells = [];
  for (let c = 0; c < M.cam.length; c++) {
    if (M.cam[c]) continue;
    const t = M.camTop[c];
    if (t > 0.9 && t <= RULE.flyMax && !S.aerialDone.some((a) => Math.hypot(a.x - covX(M, c), a.z - covZ(M, c)) < 1.5)) cells.push(c);
  }
  if (cells.length < 4) return null;
  // biggest cluster by flood fill on the coverage grid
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
  if (bestCl.length < 4) return null;
  const cxm = bestCl.reduce((s, c) => s + covX(M, c), 0) / bestCl.length;
  const czm = bestCl.reduce((s, c) => s + covZ(M, c), 0) / bestCl.length;
  const top = Math.max(...bestCl.map((c) => M.camTop[c]));
  // hover cell: air-reachable, hoverDist from the centre, prefer the cheapest
  let best = null;
  for (let a = 0; a < 24; a++) {
    const ang = (a / 24) * Math.PI * 2;
    for (const d of [MIS.hoverDist, MIS.hoverDist + 0.6, MIS.hoverDist - 0.5]) {
      const x = cxm + Math.cos(ang) * d;
      const z = czm + Math.sin(ang) * d;
      const i = idx(M, x, z);
      if (i < 0) continue;
      const g = res.g[i * 2 + 1];
      if (Number.isFinite(g) && (!best || g < best.g)) best = {cell: i, layer: 1, g, kind: 'aerial', x, z, tx: cxm, tz: czm, alt: top + MIS.hoverAbove, n: bestCl.length};
    }
  }
  return best;
}

// unseen ground the robot cannot reach on its wheels (behind the ridge): fly there and look from 1.5 m up.
// Once the LiDARs have mapped it from the air, landing spots there are known and the ground search continues.
function pickScout(S, res) {
  const {M} = S;
  const cells = [];
  for (let c = 0; c < M.cam.length; c++) if (!M.cam[c] && interesting(S, c, 0.45)) cells.push(c);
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
    const cxm = cl.reduce((s, c) => s + covX(M, c), 0) / cl.length;
    const czm = cl.reduce((s, c) => s + covZ(M, c), 0) / cl.length;
    if (S.aerialDone.some((a) => Math.hypot(a.x - cxm, a.z - czm) < 1.5)) continue;
    // hover over the pocket or beside it (corners hidden behind debris, too close to a wall to fly into)
    const spots = cl.map((c) => [covX(M, c), covZ(M, c)]);
    for (const d of [0.8, 1.4, 2.0, 2.6]) for (let a = 0; a < 16; a++) spots.push([cxm + Math.cos((a / 8) * Math.PI) * d, czm + Math.sin((a / 8) * Math.PI) * d]);
    for (const [x, z] of spots) {
      const i = idx(M, x, z);
      if (i < 0) continue;
      const g = res.g[i * 2 + 1];
      const c = covIdx(M, x, z);
      if (!Number.isFinite(g) || M.camTop[c] > 0.5 || !lineOfSight(M, x, z, 1.8, cxm, czm)) continue;
      const score = cl.length / (g + 20);
      if (!best || score > best.score) best = {cell: i, layer: 1, g, score, kind: 'scout', x, z, cx: cxm, cz: czm, alt: 1.6, n: cl.length};
    }
  }
  return best;
}

// ground (or air) stand-off point next to a person
function pickVictimGoal(S, res, est) {
  const {M} = S;
  if (est.y > 0.9) {
    // on a raised surface: look from the air
    let best = null;
    for (let a = 0; a < 24; a++) {
      const ang = (a / 24) * Math.PI * 2;
      const x = est.x + Math.cos(ang) * 2.0;
      const z = est.z + Math.sin(ang) * 2.0;
      const i = idx(M, x, z);
      if (i < 0) continue;
      const g = res.g[i * 2 + 1];
      if (Number.isFinite(g) && (!best || g < best.g)) best = {cell: i, layer: 1, g, kind: 'victim', x, z, tx: est.x, tz: est.z, alt: est.y + 0.6};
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
      const g = res.g[i * 2];
      if (Number.isFinite(g) && (!best || g < best.g)) best = {cell: i, layer: 0, g, kind: 'victim', x: est.x + dx, z: est.z + dz, tx: est.x, tz: est.z};
    }
  return best;
}

function goTo(S, res, goal) {
  const nodes = backtrack(res, goal.cell * 2 + goal.layer);
  S.goal = goal;
  S.path = waypoints(S.M, nodes);
  S.k = 0;
  S.lastPlan = S.T;
  S.pathVersion = S.M.version;
  S.airSegChecked = -1;
}

function replan(S) {
  if (!S.goal) return false;
  const res = startSearch(S);
  if (!Number.isFinite(res.g[S.goal.cell * 2 + S.goal.layer])) return false;
  goTo(S, res, S.goal);
  return true;
}

// is the rest of the path still allowed on the current map?
function pathValid(S) {
  const {M, path} = S;
  const C = ensureCost(S);
  for (let k = S.k; k < path.length; k++) {
    const p = path[k];
    const c = M.cls[p.i];
    if (!p.air && (c === CLS.FLY || c === CLS.WALL || C.dG[p.i] < 0.2)) return false;
    if (p.air && ((c === CLS.WALL && !M.unkH[p.i] && !M.block[p.i]) || M.noFly[p.i])) return false;
  }
  return true;
}

// ------------------------------------------------------------ path following (sets R.cmd and R.goal)
function follow(S, dt) {
  const {R, path, M} = S;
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
      if (S.landAt !== p.i) {
        S.landAt = p.i;
        S.landScan = Math.PI * 2;
      }
      if (S.landScan > 0 && R.alt > 0.3) {
        cmd.vy = clamp((S.cruise - R.alt) * 1.2, -0.3, 0.3);
        cmd.w = 1.2;
        S.landScan -= Math.abs(R.w) * dt;
        if (S.landScan <= 0) {
          if (!footprintFlat(S, p.x, p.z)) {
            log(S, 'landing scan: the footprint is not flat and clear → land somewhere else', 'warn');
            markDisc(M, 'noLand', p.x, p.z, 0.4);
            S.landAt = -1;
            if (!replan(S)) nextGoal(S);
            return 'busy';
          }
          log(S, 'landing scan: footprint flat and clear (side LiDAR) → touch down', 'info');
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
    // climb first, then cruise
    const altErr = S.cruise - R.alt;
    cmd.vy = clamp(altErr * 1.2, -MOT.vClimb, MOT.vClimb);
    if (R.alt < S.cruise - 0.25) {
      holdXY(R, R.x, R.z, cmd);
      return 'climb';
    }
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
          markDisc(M, 'block', unk.x, unk.z, 0.3);
          S.unkT = 0;
          if (!replan(S)) nextGoal(S);
        }
      }
      return 'measure';
    }
    S.unkT = 0;
    // advance along the air segment
    while (S.k < path.length - 1 && path[S.k + 1].air && Math.hypot(path[S.k].x - R.x, path[S.k].z - R.z) < 0.5) S.k++;
    p = path[S.k];
    const last = S.k === path.length - 1 || !path[S.k + 1].air;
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
  const crouchAhead = path.slice(Math.max(0, S.k - 3), S.k + 4).some((q) => q.crouch) || M.cls[idx(M, R.x, R.z)] === CLS.CROUCH;
  const want = crouchAhead ? 'crouch' : 'drive';
  if (R.goal !== want) R.goal = want;
  if (!ready(R)) return 'transform';
  // pure pursuit on the next waypoint 0.5 m ahead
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
// first FLY-class cell along the air segment that starts at waypoint k (the obstacle we fly over)
function firstObstacle(S, k) {
  const {path, M} = S;
  for (let j = k; j < path.length && path[j].air; j++) {
    const a = path[j];
    const b = path[j + 1];
    if (!b) break;
    const n = Math.ceil(Math.hypot(b.x - a.x, b.z - a.z) / RES);
    for (let s = 0; s <= n; s++) {
      const x = a.x + ((b.x - a.x) * s) / n;
      const z = a.z + ((b.z - a.z) * s) / n;
      const i = idx(M, x, z);
      if (i >= 0 && (M.cls[i] === CLS.FLY || M.unkH[i])) return {x, z, h: Math.max(M.hi[i], M.tallY[i], 0)};
    }
  }
  return null;
}
// every cell under the 1.1 m landing footprint profiled by the side LiDAR and flat
function footprintFlat(S, x, z) {
  const {M} = S;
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
  const {path, M, R} = S;
  let px = R.x;
  let pz = R.z;
  let left = dist;
  for (let j = S.k; j < path.length && path[j].air && left > 0; j++) {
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
function cruiseAlt(S, k) {
  const {path, M} = S;
  let top = 0;
  for (let j = k; j < path.length && path[j].air; j++)
    for (let dz = -0.7; dz <= 0.7; dz += RES)
      for (let dx = -0.7; dx <= 0.7; dx += RES) {
        const i = idx(M, path[j].x + dx, path[j].z + dz);
        if (i >= 0 && (M.cls[i] !== CLS.WALL || M.unkH[i])) top = Math.max(top, M.hi[i], M.tallY[i]);
      }
  const g = S.goal;
  const want = g && g.alt && path[path.length - 1].air ? Math.max(g.alt, top + MIS.cruiseMargin) : top + MIS.cruiseMargin;
  return clamp(want, 1.0, RULE.flyMax + MIS.cruiseMargin);
}

// ------------------------------------------------------------ the mission tick
// ctx: {ai: {gateT, gateP, fresh, est (person estimate or null), modelled}, camY, hfov}
export function tickMission(S, dt, ctx) {
  const {R, M} = S;
  S.T += dt;
  S.camY = ctx.camY;
  if (S.done) {
    R.cmd.v = R.cmd.w = R.cmd.vx = R.cmd.vz = 0;
    R.cmd.vy = R.node === 'air' ? -0.3 : 0;
    if (R.alt < 0.01) R.goal = 'drive';
    return;
  }
  if (onGround(R)) markBody(M, R.x, R.z);
  // camera coverage from the frames the detector actually analysed
  S.smokeFn = ctx.smoke || null;
  if (ctx.ai.fresh) addCamera(M, ctx.camX, ctx.camZ, ctx.camY, R.yaw, ctx.hfov, CAM_RANGE * visAt(S, ctx.camX, ctx.camZ, ctx.camY));

  // a person, gated ≥ 80 %, and we are free to deal with it
  const est = ctx.ai.est;
  const busy = ['victim', 'confirm', 'evaluate'].includes(S.state) || (R.to && R.node !== 'air');
  if (est && !busy && S.state !== 'home' && !isKnown(S, est)) {
    const res = startSearch(S);
    const g = pickVictimGoal(S, res, est);
    log(S, `PersonNet ${(ctx.ai.gateP * 100).toFixed(0)} % ≥ 80 % → person at ${est.x.toFixed(1)}, ${est.z.toFixed(1)} (range ${est.range.toFixed(1)} m along the camera bearing) · stop and go closer`, 'ai');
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
  const heat = ctx.heat || 0;
  S.heat = heat;
  S.heatPeak = Math.max(S.heatPeak, heat);
  if (heat >= 0.15) S.heatSecs += dt;
  if (heatFlag(heat) && ['go', 'victim', 'home'].includes(S.state) && !(S.recover > 0)) {
    // the hot air is AHEAD (we were driving into it): mark the ground in front, leave the way back open
    const hx = R.x + Math.cos(R.yaw) * 0.8;
    const hz = R.z - Math.sin(R.yaw) * 0.8;
    markDisc(M, 'block', hx, hz, 0.95);
    markDisc(M, 'noFly', hx, hz, 1.2);
    markDisc(M, 'noLand', hx, hz, 1.6);
    S.heatMarks++;
    S.away = [-Math.cos(R.yaw), Math.sin(R.yaw)];
    S.recover = 1.6;
    if (S.T - S.lastHeatLog > 3) {
      S.lastHeatLog = S.T;
      log(S, `hot air: barometer +${(heat * 12).toFixed(0)} Pa → fire ahead, marked no-go (${S.heatMarks}), back off and re-plan`, 'warn');
    }
  }

  S.airT = R.node === 'air' ? (S.airT || 0) + dt : 0;
  if (S.airT > MIS.maxAir && ['go', 'victim', 'home'].includes(S.state) && S.descends < 8) {
    S.airT = 0;
    S.descends++;
    setState(S, 'descend', 'LAND IN PLACE', 'airborne too long without arriving: come down and plan again on the ground');
    log(S, `airborne ${MIS.maxAir} s without arriving → land and plan again`, 'warn');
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
      const rate = MIS.lookRate;
      R.cmd.v = R.cmd.vx = R.cmd.vz = 0;
      R.cmd.vy = air ? clamp((S.cruise - R.alt) * 1.2, -0.4, 0.4) : 0;
      if (air && S.goal?.tx != null) {
        // aerial look: hold position, face the target, sweep ±40°
        const base = Math.atan2(-(S.goal.tz - R.z), S.goal.tx - R.x);
        const sweep = Math.sin(((S.T - S.stT) / 6) * Math.PI) * 0.7;
        R.cmd.w = clamp(2 * wrapPi(base + sweep - R.yaw), -1, 1);
        holdXY(R, S.goal.x, S.goal.z, R.cmd);
        if (S.T - S.stT > 12) {
          S.aerialDone.push({x: S.goal.tx, z: S.goal.tz});
          S.look = 0;
          nextGoal(S);
        }
        break;
      }
      R.cmd.w = rate;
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
      if (S.T - S.lastPlan > 1.0 && S.M.version !== S.pathVersion && !R.to && R.node !== 'crouch') {
        S.pathVersion = S.M.version;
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
          c.vy = clamp((S.cruise - R.alt) * 1.2, -0.4, 0.4);
        } else c.v = -0.25;
        if (S.recover <= 0 && !replan(S)) retarget(S);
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
      // wedged on the ground (every move touches something): take off vertically and re-plan from the air
      if (R.bump && onGround(R)) S.stuckT = (S.stuckT || 0) + dt;
      else if (!R.bump) S.stuckT = 0;
      if (S.stuckT > 6 && soc(R) > MIS.socReturn) {
        S.stuckT = 0;
        S.recover = 0;
        S.cruise = 1.2;
        setState(S, 'escape', 'ESCAPE BY AIR', 'wedged between obstacles on the ground: take off vertically and re-plan from the air');
        log(S, 'wedged on the ground → take off vertically, re-plan from the air', 'warn');
        break;
      }
      // bumper: something the map did not have
      if (R.bump) {
        S.bumpT += dt;
        if (S.bumpT > 1.2) {
          S.bumpT = 0;
          // the nearest point of what we touched (the bumper knows the side it pressed)
          const b = R.bump;
          const bx = Math.min(b.max[0], Math.max(b.min[0], R.x));
          const bz = Math.min(b.max[2], Math.max(b.min[2], R.z));
          markDisc(M, R.node === 'air' ? 'noFly' : 'block', bx, bz, 0.2);
          const dd = Math.hypot(R.x - bx, R.z - bz) || 1;
          S.away = [(R.x - bx) / dd, (R.z - bz) / dd];
          S.recover = 1.0;
          log(S, 'bumper: unseen obstacle marked, back off and re-plan', 'warn');
        }
      } else S.bumpT = 0;
      if (r === 'arrived') arrived(S);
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
        for (let dz = -0.6; dz <= 0.6; dz += RES) for (let dx = -0.6; dx <= 0.6; dx += RES) S.probed.add(idx(M, g.tx + dx, g.tz + dz));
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
      if (R.alt < 0.01) R.goal = 'drive';
      if (R.node === 'drive' && R.alt < 0.01) nextGoal(S);
      break;
    }
    case 'escape': {
      R.cmd.v = R.cmd.w = R.cmd.vx = R.cmd.vz = 0;
      R.goal = 'air';
      R.cmd.vy = R.node === 'air' ? clamp((S.cruise - R.alt) * 1.2, -0.4, 0.6) : 0;
      if (R.node === 'air' && R.alt > S.cruise - 0.1) {
        S.flights++;
        nextGoal(S);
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
      // once the front LiDAR has profiled it: no obstacle there after all → plan again (maybe on the ground)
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
        S.evals.push({t: S.T, ok: true, p, h: o.h, d});
        log(S, `TerrainNet ${(p * 100).toFixed(0)} % ≥ 85 % at ${d.toFixed(2)} m · obstacle ${o.h.toFixed(2)} m confirmed impassable → halt, kneel & flip, fly over`, 'ai');
        S.airSegChecked = S.k;
        S.flights++;
        setState(S, S.resume ?? 'go', 'FLY OVER', 'camera confirmed the obstacle: transform and fly over it');
      } else if (S.T - S.stT > MIS.evalTimeout + (facing ? 0 : 3)) {
        S.evals.push({t: S.T, ok: false, p, h: o.h});
        log(S, `TerrainNet ${(p * 100).toFixed(0)} % < 85 % after ${MIS.evalTimeout} s: camera does not confirm → do not fly, mark it blocked and re-route`, 'warn');
        markDisc(M, 'block', o.x, o.z, 0.5);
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
      R.cmd.vy = air ? clamp((S.cruise - R.alt) * 1.2, -0.4, 0.4) : 0;
      if (air) holdXY(R, S.goal?.x ?? R.x, S.goal?.z ?? R.z, R.cmd);
      const e = wrapPi(Math.atan2(-(est2.z - R.z), est2.x - R.x) - R.yaw);
      R.cmd.w = clamp(2 * e, -0.8, 0.8);
      const facing = Math.abs(e) < 0.2;
      const again = ctx.ai.est && Math.hypot(ctx.ai.est.x - est2.x, ctx.ai.est.z - est2.z) < 1.2;
      if (!S.confirmFrom && facing) S.confirmFrom = S.T;
      if (facing && again && S.T - (S.confirmFrom ?? S.T) > 0.4) {
        const e2 = ctx.ai.est;
        const v = {id: `S${S.victims.length + 1}`, x: (est2.x + e2.x) / 2, y: e2.y, z: (est2.z + e2.z) / 2, p: ctx.ai.gateP, t: S.T, range: Math.hypot(e2.x - R.x, e2.z - R.z), air};
        v.err = 0.05 + 0.02 * v.range; // [A] σ: LiDAR 2 cm + bearing ~1° × range
        S.victims.push(v);
        markDisc(M, 'noFly', v.x, v.z, 0.5); // never fly over a person (prop wash, debris)
        log(S, `${v.id} CONFIRMED by the second look (PersonNet ${(v.p * 100).toFixed(0)} %) at x ${v.x.toFixed(2)}, z ${v.z.toFixed(2)}, ${v.y.toFixed(2)} m up · position sent to the base`, 'ok');
        S.lastConfirmed = v;
        S.confirmFrom = null;
        S.est = null;
        nextGoal(S);
      } else if (S.T - S.stT > MIS.confirmTimeout + 2) {
        if (Math.hypot(est2.x - R.x, est2.z - R.z) > MIS.victimMax + 1) {
          // too far for a fair second look: not a rejection, it may be detected again from closer
          log(S, 'second look from too far: not confirmed, not rejected · keep searching', 'warn');
          S.confirmFrom = null;
          S.est = null;
          nextGoal(S);
          break;
        }
        S.rejected.push({x: est2.x, z: est2.z, t: S.T});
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
  return S.victims.some((v) => Math.hypot(v.x - e.x, v.z - e.z) < MIS.dupR) || S.rejected.some((v) => Math.hypot(v.x - e.x, v.z - e.z) < MIS.dupR);
}

function arrived(S) {
  const g = S.goal;
  if (!g) return nextGoal(S);
  if (g.kind === 'victim') {
    S.confirmFrom = null;
    if (g.alt) S.cruise = g.alt;
    setState(S, 'confirm', 'SECOND LOOK', 'at the stand-off point: PersonNet must fire again');
    return;
  }
  if (g.kind === 'probe') {
    S.faceT = 0;
    setState(S, 'probe', 'PROBE · MEASURE THE GAP', 'top LiDAR alone saw it: face it so the vertical LiDAR measures what is under it');
    return;
  }
  if (g.kind === 'home') {
    S.done = true;
    setState(S, 'done', 'REPORT', 'back at the start: final report');
    log(S, `mission complete: ${S.victims.length} person(s) confirmed, ${S.rejected.length} false alarm(s) rejected`, 'ok');
    return;
  }
  if (g.kind === 'aerial' || g.kind === 'scout') S.cruise = Math.max(S.R.alt, g.alt);
  if (g.kind === 'scout') S.aerialDone.push({x: g.x, z: g.z}, {x: g.cx, z: g.cz});
  if (g.kind === 'view') S.looked.push({x: g.x, z: g.z});
  S.look = Math.PI * 2;
  setState(S, 'look', g.kind === 'aerial' ? 'LOOK DOWN FROM THE AIR' : 'LOOK AROUND', g.kind === 'aerial' ? 'hover beside the raised surface: the camera looks down on it' : 'turn on the spot: the camera sweeps all round');
}

function nextGoal(S) {
  const res = startSearch(S);
  const v = pickViewpoint(S, res);
  if (v) {
    goTo(S, res, v);
    setState(S, 'go', 'SEARCH · GO TO VIEWPOINT', `viewpoint shows ${v.gain} unseen cells (${(v.gain * COV * COV).toFixed(0)} m²) to the camera`);
    return;
  }
  const sc = soc(S.R) > MIS.socReturn + 0.1 ? pickScout(S, res) : null;
  if (sc) {
    goTo(S, res, sc);
    S.cruise = sc.alt;
    setState(S, 'go', 'SEARCH · FLY TO SCOUT', `${sc.n} unseen cells (${(sc.n * COV * COV).toFixed(0)} m²) the wheels cannot reach: fly there and look from the air`);
    log(S, `no ground route to ${(sc.n * COV * COV).toFixed(0)} m² of unsearched ground → scout it from the air`, 'info');
    return;
  }
  const a = soc(S.R) > MIS.socReturn + 0.1 ? pickAerial(S, res) : null;
  if (a) {
    goTo(S, res, a);
    S.cruise = a.alt;
    setState(S, 'go', 'SEARCH · FLY UP TO LOOK', `raised surface (${a.n} cells, ${(a.alt - MIS.hoverAbove).toFixed(1)} m high) a ground camera cannot see into`);
    log(S, `ground search done: ${(a.alt - MIS.hoverAbove).toFixed(1)} m raised surface unseen → fly up and look down on it`, 'info');
    return;
  }
  goHome(S);
}

function goHome(S, blocked) {
  const {M, site} = S;
  const res = startSearch(S);
  const i = idx(M, site.start.x, site.start.z);
  let goal = null;
  if (Number.isFinite(res.g[i * 2])) goal = {cell: i, layer: 0, kind: 'home'};
  else if (tryProbe(S, res, site.start.x, site.start.z, 'home')) return;
  else {
    // the reachable ground cell nearest to the start (on the floor, never left hovering)
    let best = Infinity;
    for (let j = 0; j < M.cls.length; j++) {
      if (!Number.isFinite(res.g[j * 2]) || M.cls[j] !== CLS.FREE) continue;
      const d = Math.hypot(M.x0 + ((j % M.nx) + 0.5) * RES - site.start.x, M.z0 + (Math.floor(j / M.nx) + 0.5) * RES - site.start.z);
      if (d < best) {
        best = d;
        goal = {cell: j, layer: 0, kind: 'home'};
      }
    }
  }
  if (!goal && flying(S.R) && S.descends < 8) {
    // nowhere known to land on the way: settle straight down where we are, then plan again from the ground
    S.descends++;
    setState(S, 'descend', 'LAND IN PLACE', 'no known route from the air: come straight down, then plan again on the ground');
    log(S, 'no route from the air → land in place and plan again', 'warn');
    return;
  }
  if (!goal) {
    S.done = true;
    setState(S, 'done', 'REPORT', 'no route home: report from here');
    return;
  }
  goTo(S, res, goal);
  setState(S, 'home', 'RETURN TO BASE', 'search finished: back to the start along the map');
  log(S, 'search finished: returning to the start', 'info');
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
    setState(S, 'confirm', 'SECOND LOOK', 'no reachable stand-off point: second look from here');
  }
}

// cells the top LiDAR alone has seen (height unknown): the cheapest one to face that leads toward (tx, tz)
function tryProbe(S, res, tx, tz, then) {
  const {M} = S;
  if (S.probes >= MIS.maxProbes) return false;
  let best = null;
  for (let i = 0; i < M.cls.length; i++) {
    if (!M.unkH[i] || S.probed.has(i)) continue;
    const x = M.x0 + ((i % M.nx) + 0.5) * RES;
    const z = M.z0 + (Math.floor(i / M.nx) + 0.5) * RES;
    const dT = Math.hypot(x - tx, z - tz);
    for (let a = 0; a < 8; a++) {
      const px = x + Math.cos((a / 4) * Math.PI) * 0.9;
      const pz = z + Math.sin((a / 4) * Math.PI) * 0.9;
      const j = idx(M, px, pz);
      if (j < 0 || M.cls[j] !== CLS.FREE || !groundOK(M, S.C, j)) continue;
      const g = res.g[j * 2];
      if (!Number.isFinite(g)) continue;
      // a connector: known floor on the far side that the wheels cannot reach yet (a doorway under a beam)
      const jq = idx(M, 2 * x - px, 2 * z - pz);
      const conn = jq >= 0 && M.cls[jq] === CLS.FREE && !Number.isFinite(res.g[jq * 2]);
      const score = g + 2 * dT - (conn ? 60 : 0);
      if (!best || score < best.score) best = {cell: j, layer: 0, kind: 'probe', x: px, z: pz, tx: x, tz: z, score, then};
    }
  }
  if (!best) return false;
  S.probes++;
  goTo(S, res, best);
  setState(S, 'go', 'GO TO PROBE', 'no known way: measure an obstacle only the top LiDAR has seen (it may have a gap under it)');
  log(S, `no known route ${then === 'home' ? 'home' : 'to the person'} → probe the obstacle at ${best.tx.toFixed(1)}, ${best.tz.toFixed(1)} with the vertical LiDAR`, 'info');
  return true;
}

export {landOK, approach};
