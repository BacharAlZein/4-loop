// v2.0 perception + decision layer. Pure functions of the sensor poses and the building boxes (no three.js):
//   sweep()      the two T-mini Plus LiDARs spin at LIDAR_HZ; each call casts only the rays the heads swept past.
//                TOP: horizontal plane, 360° (walls, map). FRONT: vertical plane through the forward axis
//                (floor ahead, obstacle faces, overhead, behind and under the robot).
//   measure()    what the decision layer reads from the FRONT scan, relative to the floor the robot is on:
//                nearest obstacle cluster, gap under an overhang, opening in the ceiling, clearance above an
//                obstacle, something low overhead, is the footprint flat (landing).
//   remember()   the ground profile under the scan plane, kept as the robot moves (footholds, end of the rough).
//   personConfidence(), models()  the camera networks on the Jetson, MODELLED from what the camera can see.
//   decide()     the RPi 5 rules: DRIVE / CROUCH / CRAWL / FLY UP / FLY OVER / SCOUT / STOP.
import {H, LIDAR} from './morph.js';
import {FLOOR, FOOTPRINT, RULES} from './building.js';
import {cast} from './terrain.js';
import {gauss} from './realism.js';

export const N = LIDAR.rays;
export const LIDAR_HZ = 10; // [D≈] T-mini Plus scan rate
const STEP = (Math.PI * 2) / N;
const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
const smooth = (x) => {
  const u = clamp(x, 0, 1);
  return u * u * (3 - 2 * u);
};

export function createScanner() {
  // v3.1: Td / Fd = beam dropped (no return although something is in range); Fo / Fr = front origin and range per ray
  return {T: new Float32Array(N * 4), F: new Float32Array(N * 5), Fk: new Array(N).fill(null), Td: new Uint8Array(N), Fd: new Uint8Array(N), Fo: new Float32Array(N * 2), Fr: new Float32Array(N), a: 0, top: null, front: null};
}

// v3.1 noise model (realism ON): noise = {r: seeded uniform stream, sigma: m, pDrop: dropout probability}.
// A return is dropped with pDrop (smoke scatters the pulse: no echo), else its range gets Gaussian noise.
// The legacy form, a function (distance) => metres, is still accepted.
function noisy(noise, t) {
  if (!noise) return {t, drop: false};
  if (typeof noise === 'function') return {t: Math.max(0.02, t + noise(t)), drop: false};
  if (noise.r() < noise.pDrop) return {t, drop: true};
  return {t: Math.max(0.02, t + noise.sigma * gauss(noise.r)), drop: false};
}
function castRay(scn, i, noise) {
  const {top, front} = scn;
  const a = i * STEP;
  const dx = Math.cos(a);
  const dz = Math.sin(a);
  const h = cast(top.x, top.y, top.z, dx, 0, dz, LIDAR.range);
  const hn = h ? noisy(noise, h.t) : null;
  const ht = h && !hn.drop ? hn.t : LIDAR.range;
  scn.T[i * 4] = top.x + dx * ht;
  scn.T[i * 4 + 1] = top.y;
  scn.T[i * 4 + 2] = top.z + dz * ht;
  scn.T[i * 4 + 3] = h && !hn.drop ? 1 : 0;
  scn.Td[i] = h && hn.drop ? 1 : 0;
  const b = a + front.pitch;
  const fx = Math.cos(b);
  const fy = Math.sin(b);
  const g = cast(front.x, front.y, front.z, fx, fy, 0, LIDAR.range);
  const gn = g ? noisy(noise, g.t) : null;
  const ok = g && !gn.drop;
  const gt = ok ? gn.t : LIDAR.range;
  scn.F[i * 5] = front.x + fx * gt;
  scn.F[i * 5 + 1] = front.y + fy * gt;
  scn.F[i * 5 + 2] = front.z;
  scn.F[i * 5 + 3] = ok ? g.ny : 0;
  scn.F[i * 5 + 4] = ok ? 1 : 0;
  scn.Fk[i] = ok ? g.kind : null;
  scn.Fd[i] = g && gn.drop ? 1 : 0;
  scn.Fo[i * 2] = front.x;
  scn.Fo[i * 2 + 1] = front.y;
  scn.Fr[i] = gt;
}

// v3.1: 5-beam median filter on the front scan ranges (ROS laser_filters style), dropped beams left out. Returns a
// scanner-shaped copy for the decision layer; the raw scan stays for the display.
export function medianFront(scn, k = 5) {
  const F = new Float32Array(scn.F);
  const half = k >> 1;
  const win = [];
  for (let i = 0; i < N; i++) {
    if (!scn.F[i * 5 + 4]) continue;
    win.length = 0;
    for (let d = -half; d <= half; d++) {
      const j = (i + d + N) % N;
      if (scn.F[j * 5 + 4]) win.push(scn.Fr[j]);
    }
    if (win.length < 3) continue;
    win.sort((p, q) => p - q);
    const r = win[win.length >> 1];
    const r0 = scn.Fr[i];
    const ox = scn.Fo[i * 2];
    const oy = scn.Fo[i * 2 + 1];
    F[i * 5] = ox + ((scn.F[i * 5] - ox) / r0) * r;
    F[i * 5 + 1] = oy + ((scn.F[i * 5 + 1] - oy) / r0) * r;
  }
  return {...scn, F};
}

// top/front = sensor positions this frame ({x,y,z}, front also {pitch} rad nose-up); dA = head rotation this frame
// noise: optional, see noisy() (v3.1: also applied on partial sweeps; v3.0 dropped it there)
export function sweep(scn, top, front, dA, noise = null) {
  scn.top = top;
  scn.front = front;
  if (dA >= Math.PI * 2 - 1e-9) {
    for (let i = 0; i < N; i++) castRay(scn, i, noise);
    return;
  }
  const i0 = Math.floor(scn.a / STEP);
  const a2 = scn.a + dA;
  const i1 = Math.floor(a2 / STEP);
  for (let i = i0; i < i1; i++) castRay(scn, ((i % N) + N) % N, noise);
  scn.a = a2 % (Math.PI * 2);
}

// ---------------------------------------------------------------- measurements (front scan, floor-relative)
// floorY: the storey the robot is on; baseY: the ground under its front wheels (a block it is standing on is not a
// step, and a step down ahead is not an obstacle for wheels)
// robust (v3.1, realism ON): the scan is noisy, so heights come from band averages instead of the raw min / max:
// the lowest overhead surface = mean of the returns within BAND of its 10th percentile (and the same for the top of
// an obstacle). A raw min over 15 beams with σ = 2 cm reads ≈ 4 cm low, more than the 3 cm head-room margin.
const BAND = 0.06;
const bandLow = (ys) => {
  const a = [...ys].sort((p, q) => p - q);
  const lo = a[Math.floor(0.1 * (a.length - 1))];
  const b = a.filter((y) => y <= lo + BAND);
  return b.reduce((s, y) => s + y, 0) / b.length;
};
const bandHigh = (ys) => -bandLow(ys.map((y) => -y));
export function measure(scn, floorY, baseY = floorY, robust = false) {
  const {F, Fk, front} = scn;
  const Fd = scn.Fd;
  const fy = front.y - floorY;
  const rise = baseY - floorY;
  const pts = [];
  let nLook = 0;
  let nDrop = 0;
  for (let i = 0; i < N; i++) {
    const dx = F[i * 5] - front.x;
    const dirY = Math.sin(i * STEP + front.pitch);
    const drop = Fd ? Fd[i] === 1 : false;
    const dirX = Math.cos(i * STEP + front.pitch);
    if (dirX > 0.2) {
      nLook++;
      if (drop) nDrop++;
    }
    pts.push({i, hit: !!F[i * 5 + 4], drop, dx, y: F[i * 5 + 1] - floorY, ny: F[i * 5 + 3], k: Fk[i], dirX, dirY});
  }
  // pass 1: ground obstacles = surfaces below the LiDAR that stand above the wheel step
  const obsPts = pts.filter((p) => p.hit && p.dx > 0.05 && p.dx < RULES.look && p.y <= fy + 0.005 && p.k !== 'floor' && p.ny !== -1 && p.y - rise > RULES.step);
  obsPts.sort((a, b) => a.dx - b.dx);
  let obs = null;
  if (obsPts.length) {
    obs = {h: 0, d0: obsPts[0].dx, d1: obsPts[0].dx};
    for (const p of obsPts) {
      if (p.dx - obs.d1 > 0.3) break;
      obs.d1 = p.dx;
      obs.h = Math.max(obs.h, p.y - rise);
    }
    // the cluster's own faces above the LiDAR (a heap taller than the robot) report its full height
    for (const p of pts) if (p.hit && p.ny !== -1 && p.k !== 'floor' && p.dx >= obs.d0 - 0.05 && p.dx <= obs.d1 + 0.15 && p.y - rise > obs.h) obs.h = p.y - rise;
    if (robust) {
      const hs = [];
      for (const p of pts) if (p.hit && p.ny !== -1 && p.k !== 'floor' && p.dx >= obs.d0 - 0.05 && p.dx <= obs.d1 + 0.15 && p.y - rise > RULES.step) hs.push(p.y - rise);
      if (hs.length >= 3) obs.h = bandHigh(hs);
    }
  }
  const inObs = (dx) => obs && dx >= obs.d0 - 0.15 && dx <= obs.d1 + 0.15;
  // pass 2: overhead = upward rays that hit, away from the obstacle cluster
  let gap = Infinity;
  let dGap = Infinity;
  let lowOver = false;
  let flat = true;
  let clearAbove = Infinity;
  const over = [];
  let nFoot = 0;
  let nFootDrop = 0;
  for (const p of pts) {
    if (p.hit && p.dx > 0.05 && p.dx < RULES.look && p.y > fy + 0.005 && !inObs(p.dx)) {
      if (p.y < gap) gap = p.y;
      if (p.dx < dGap) dGap = p.dx;
      over.push(p.y);
    }
    if (p.hit && p.dx > -0.95 && p.dx < 0.55 && p.ny === -1 && p.y < H.drive + RULES.margin) lowOver = true;
    // footprint: a bump between the floor and the LiDAR, or a drop below the floor, means not flat
    if (p.dx > -0.95 && p.dx < 0.95 && p.dirY < -0.05) {
      nFoot++;
      if (p.drop) {
        nFootDrop++; // a dropped beam is unknown, not a hole
        continue;
      }
      if (!p.hit || p.y < -0.05) flat = false;
      else if (p.ny !== -1 && fy - p.y > 0.05 && p.y > 0.035) flat = false;
    }
    if (obs && p.hit && p.ny === -1 && p.dx >= obs.d0 - 0.05 && p.dx <= obs.d0 + 0.25) clearAbove = Math.min(clearAbove, p.y - obs.h);
  }
  const dObs = obs ? obs.d0 : Infinity;
  if (robust && isFinite(gap) && over.length >= 3) gap = bandLow(over);
  if (nFoot && nFootDrop > 0.5 * nFoot) flat = false; // too few returns under the footprint to call it flat
  if (!isFinite(gap) || dGap > dObs - 0.05) {
    gap = null;
    dGap = Infinity;
  }
  // opening: upward rays that pass the ceiling plane (standard storey height) and go on to the floor above
  let opening = null;
  const yC = FLOOR.clear;
  // v3.1 fix: a forward-upward ray clears the NEAR edge where it crosses the slab underside (yC), but the FAR edge
  // where it crosses the slab top (yC + slab): just short of the far edge it passes the underside and then hits the
  // far face of the hole inside the 0.2 m slab. v3.0 used the underside for both edges and read a 1.40 m hole as
  // 1.16-1.20 m (0.2/tanθ short), 1 cm over the 1.19 m flight footprint.
  const cross = (p, y) => (p.dirY > 0.25 ? (y - fy) * (p.dirX / p.dirY) : null);
  const yTop = yC + FLOOR.slab;
  const up = pts.filter((p) => p.dirY > 0.25 && !p.drop).map((p) => ({x: cross(p, yC), xTop: cross(p, yTop), open: !p.hit || p.y > yC + 0.4, ok: !p.hit || p.y > yC - 0.05}));
  up.sort((a, b) => a.x - b.x);
  const runs = [];
  for (let j = 0; j < up.length; j++) {
    if (!up[j].open) continue;
    let k = j;
    while (k + 1 < up.length && up[k + 1].open) k++;
    // edges: half-way to the first closed crossing on each side (near edge on the underside, far edge on the top)
    const x0 = j > 0 ? (up[j - 1].x + up[j].x) / 2 : up[j].x;
    const x1 = k < up.length - 1 ? (up[k].xTop + up[k + 1].xTop) / 2 : up[k].xTop;
    if (x1 > 0.05) runs.push({d0: x0, d1: x1, len: x1 - x0}); // only openings ahead of the front LiDAR (one behind is not an option)
    j = k;
  }
  if (runs.length) opening = runs.reduce((a, b) => (b.len > a.len ? b : a));
  if (opening && opening.len < 0.3) opening = null;
  // valid: fraction of the forward beams that came back (dropout in smoke thins the scan)
  return {obs, hObs: obs ? obs.h : 0, dObs, gap, dGap, lowOver, flat, opening, clearAbove: obs ? clearAbove : Infinity, valid: nLook ? 1 - nDrop / nLook : 1};
}

// ---------------------------------------------------------------- ground profile under the scan plane
export function createProfile() {
  return {bins: new Map()};
}
export function remember(prof, scn, floorY) {
  const {F} = scn;
  for (let i = 0; i < N; i++) {
    if (!F[i * 5 + 4] || F[i * 5 + 3] !== 1) continue;
    const y = F[i * 5 + 1];
    if (y < floorY - 0.5 || y > floorY + 0.4) continue;
    prof.bins.set(Math.round(F[i * 5] * 100), y);
  }
}
// absolute ground height at x from the remembered profile (nearest bin within 1 cm), or null when unseen
export function heightAt(prof, x) {
  const c = Math.round(x * 100);
  for (let d = 0; d <= 1; d++) {
    if (prof.bins.has(c + d)) return prof.bins.get(c + d);
    if (prof.bins.has(c - d)) return prof.bins.get(c - d);
  }
  return null;
}

// ---------------------------------------------------------------- camera networks (modelled)
const noise = (T) => 0.018 * Math.sin(5.3 * T) + 0.011 * Math.sin(11.7 * T);
// cam = {p, fwd, up, fovY (deg), aspect}: the fraction of the victim's sample points inside the frame and unoccluded
// visibility: 0..1 picture clarity (smoke); it scales the visible fraction the detector gets
export function personConfidence(cam, pts, T, visibility = 1) {
  const [fx, fy, fz] = cam.fwd;
  // right = fwd x up, true up = right x fwd
  let rx = fy * cam.up[2] - fz * cam.up[1];
  let ry = fz * cam.up[0] - fx * cam.up[2];
  let rz = fx * cam.up[1] - fy * cam.up[0];
  const rn = Math.hypot(rx, ry, rz) || 1;
  rx /= rn;
  ry /= rn;
  rz /= rn;
  const ux = ry * fz - rz * fy;
  const uy = rz * fx - rx * fz;
  const uz = rx * fy - ry * fx;
  const tv = Math.tan(((cam.fovY / 2) * Math.PI) / 180);
  let seen = 0;
  let cx = 0;
  let cy = 0;
  let cz = 0;
  for (const [x, y, z] of pts) {
    cx += x;
    cy += y;
    cz += z;
    const vx = x - cam.p[0];
    const vy = y - cam.p[1];
    const vz = z - cam.p[2];
    const f = vx * fx + vy * fy + vz * fz;
    if (f <= 0.05) continue;
    const sx = (vx * rx + vy * ry + vz * rz) / (f * tv * cam.aspect);
    const sy = (vx * ux + vy * uy + vz * uz) / (f * tv);
    if (Math.abs(sx) > 1 || Math.abs(sy) > 1) continue;
    const d = Math.hypot(vx, vy, vz);
    if (!cast(cam.p[0], cam.p[1], cam.p[2], vx / d, vy / d, vz / d, d - 0.03, 'victim')) seen++;
  }
  const n = pts.length;
  const d = Math.hypot(cx / n - cam.p[0], cy / n - cam.p[1], cz / n - cam.p[2]);
  const vis = (seen / n) * visibility;
  // a person detector needs head + shoulders: full confidence from about a quarter of the body in view
  const conf = clamp(0.03 + 0.95 * smooth((vis - 0.05) / 0.25) * smooth((3.2 - d) / 1.6) + noise(T) * 0.6, 0, 0.99);
  return {conf, vis, d};
}

// MobileNetV2 driveable / impassable (FYP1 model), from the nearest obstacle; paused while transforming or flying
export function models(m, person, T, paused) {
  let imp = 0.04;
  if (m.obs) imp = 0.04 + 0.92 * smooth((m.obs.h - 0.08) / 0.3) * smooth((2.1 - m.obs.d0) / 1.2);
  else if (m.gap !== null) imp = 0.04 + 0.56 * smooth((2.0 - m.dGap) / 1.2);
  imp = paused ? null : clamp(imp + noise(T), 0, 0.995);
  return {imp, person: person.conf, vis: person.vis, dVictim: person.d};
}

// ---------------------------------------------------------------- the RPi 5 decision tree
export function decide(m, ai) {
  const g = RULES;
  const h = m.obs ? m.obs.h : 0;
  const d0 = m.obs ? m.obs.d0 : Infinity;
  const fitsDrive = m.gap === null || m.gap >= H.drive + g.margin;
  const fitsCrouch = m.gap !== null && m.gap >= H.crouch + g.margin;
  const openNeed = FOOTPRINT.len + 2 * g.openMargin;
  const rules = {
    person: {v: ai.person, ok: ai.person >= g.personGate},
    step: {v: h, ok: h <= g.step},
    gap: {v: m.gap, ok: fitsDrive ? null : fitsCrouch},
    crawl: {v: h, ok: h > g.step && h <= g.crawlMax},
    imp: {v: ai.imp, ok: ai.imp !== null && ai.imp >= g.impGate},
    open: {v: m.opening ? m.opening.len : null, ok: !!m.opening && m.opening.len >= openNeed, need: openNeed},
    over: {v: isFinite(m.clearAbove) ? m.clearAbove : null, ok: m.clearAbove >= g.flyOverClear},
  };
  let action;
  let branch;
  if (rules.person.ok) [action, branch] = ['STOP · VICTIM', ['person']];
  else if (rules.step.ok) {
    if (fitsDrive) [action, branch] = ['DRIVE', ['step', 'drive']];
    else if (fitsCrouch) [action, branch] = ['CROUCH UNDER', ['step', 'gap', 'crouch']];
    else [action, branch] = ['BLOCKED', ['step', 'gap']];
  } else if (rules.crawl.ok) [action, branch] = ['CRAWL', ['crawl']];
  else if (!rules.imp.ok) [action, branch] = ['EVALUATING', ['tall', 'imp']];
  else if (rules.open.ok) [action, branch] = ['FLY UP', ['tall', 'imp', 'open']];
  else if (rules.over.ok) [action, branch] = ['FLY OVER', ['tall', 'imp', 'over']];
  else [action, branch] = ['SCOUT', ['tall', 'imp', 'scout']];
  const dist = action === 'CROUCH UNDER' || action === 'BLOCKED' ? m.dGap : d0; // v3.1: BLOCKED is a gap too (v3.0 used d0 = ∞ there)
  const at = action === 'CRAWL' ? g.crawlAt : action === 'SCOUT' ? g.scoutAt : g.stopAt;
  rules.near = {v: dist, ok: dist <= at, at};
  return {action, branch, rules, near: dist <= at};
}

// smoke makes single sweeps unreliable: an action change must hold for up to 0.3 s of sim time (3 sweeps at 10 Hz),
// scaled by how thick the smoke is (0 in clear air: no delay). update() returns the decision the robot acts on.
export function createDecisionFilter() {
  let held = null;
  let cand = null;
  let since = 0;
  return {
    update(dec, T, density = 0) {
      const need = 0.3 * Math.min(1, density / 0.3);
      if (!held || dec.action === held.action || need <= 0) {
        held = dec;
        cand = null;
      } else if (cand && cand.action === dec.action) {
        if (T - since >= need - 1e-9) {
          held = dec;
          cand = null;
        }
      } else {
        cand = dec;
        since = T;
      }
      return held;
    },
    reset() {
      held = cand = null;
    },
  };
}
export const LIDAR_RANGE = LIDAR.range;
