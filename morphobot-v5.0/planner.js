// v5.0 multi-modal, multi-storey planner on the robot's own map stack: Dijkstra over (storey, cell, layer),
// layer 0 = on the ground (drive or crouch), layer 1 = in the air. Switching layer is a transform (kneel & flip +
// take-off, or the reverse) and costs what it costs the robot: time and energy. Changing storey is a climb or descent
// in the air, allowed only through open air the robot has evidence for: outside the building outline (above the
// yard) or a hole in a slab its front LiDAR has looked through, wide enough for the 1.23 m prop span.
import {Heap} from './lib.js';
import {CLS, RES, RULE} from './map.js';

export const PCOST = {
  unknownG: 0.35, // extra per metre through unknown cells (optimistic: plan into the unknown, replan on sight)
  crouch: 1.0, // extra per metre crouched (half speed)
  air: 2.0, // extra per metre in the air (≈ 440 W vs 28 W, but faster and straight)
  switch: 14, // one transform (≈ 9 s servos + spin up) in metres of driving
  vert: 10, // one storey (3 m) up or down in the air
  hug: 0.8, // extra per metre close to an obstacle (keeps it in the middle of a doorway)
  inflateG: 0.5, // [A] keep the centre this far from obstacles on the ground (half diagonal 0.47 m: it turns in place)
  squeeze: 0.32, // [A] driving straight (no turning in place) the half width 0.2 m + 12 cm is enough: allowed at a high cost
  squeezeCost: 5,
  inflateA: 0.78, // [A] in the air: 1.23 m prop span / 2 + 16 cm (never through a doorway)
  shaft: 0.72, // [A] a hole must leave this much round the robot's centre to climb through it (0.62 m disc + 10 cm)
  land: 0.55, // [A] flat, known floor needed around a take-off / landing point (feet + kneel length)
  clearO: 0.68, // [A] nothing overhead or standing within this of a take-off / landing point (0.62 m prop disc + 6 cm)
};

// chamfer distance (m) from every cell to the nearest cell where bad(i) is true
export function distTo(M, bad) {
  const {nx, nz} = M;
  const n = nx * nz;
  const d = new Float32Array(n);
  for (let i = 0; i < n; i++) d[i] = bad(i) ? 0 : 1e9;
  const a = RES;
  const b = RES * Math.SQRT2;
  for (let k = 0; k < nz; k++)
    for (let i = 0; i < nx; i++) {
      const j = k * nx + i;
      let v = d[j];
      if (i > 0) v = Math.min(v, d[j - 1] + a);
      if (k > 0) {
        v = Math.min(v, d[j - nx] + a);
        if (i > 0) v = Math.min(v, d[j - nx - 1] + b);
        if (i < nx - 1) v = Math.min(v, d[j - nx + 1] + b);
      }
      d[j] = v;
    }
  for (let k = nz - 1; k >= 0; k--)
    for (let i = nx - 1; i >= 0; i--) {
      const j = k * nx + i;
      let v = d[j];
      if (i < nx - 1) v = Math.min(v, d[j + 1] + a);
      if (k < nz - 1) {
        v = Math.min(v, d[j + nx] + a);
        if (i < nx - 1) v = Math.min(v, d[j + nx + 1] + b);
        if (i > 0) v = Math.min(v, d[j + nx - 1] + b);
      }
      d[j] = v;
    }
  return d;
}

// traversability layers of one storey
export function buildCostOne(M) {
  const c = M.cls;
  const dG = distTo(M, (i) => c[i] === CLS.FLY || c[i] === CLS.WALL || c[i] === CLS.DROP);
  // 'block' (ground bumper, camera refused) is for the wheels only; the air layer has its own marks (noFly).
  // The façade band of an upper storey is a wall to the air layer until the LiDARs have seen through it.
  const dA = distTo(M, (i) => (c[i] === CLS.WALL && !M.unkH[i] && !M.block[i]) || M.noFly[i] || (M.prior[i] === 2 && !M.known[i]));
  const dL = distTo(M, (i) => c[i] !== CLS.FREE || M.noLand[i]);
  // anything measured above the floor (a table top, a beam, a leg): the 1.23 m prop disc must clear it to climb
  const dO = distTo(M, (i) => M.hi[i] > RULE.step && c[i] !== CLS.DROP);
  let dV = null;
  if (M.storey > 0) {
    // the hole: DROP cells, plus unknown/free cells within 0.2 m of them with no floor return (beams are sparse)
    const dD = distTo(M, (i) => c[i] === CLS.DROP);
    dV = distTo(M, (i) => !(c[i] === CLS.DROP || (dD[i] <= 0.2 && M.flrC[i] === 0 && (c[i] === CLS.UNKNOWN || c[i] === CLS.FREE))));
  }
  return {dG, dA, dL, dO, dV, version: M.version};
}
export function buildCost(MM, old = null) {
  const fl = MM.floors.map((M, s) => (old && old.fl[s].version === M.version ? old.fl[s] : buildCostOne(M)));
  return {fl, version: MM.version()};
}

const NB = [
  [1, 0, 1],
  [-1, 0, 1],
  [0, 1, 1],
  [0, -1, 1],
  [1, 1, Math.SQRT2],
  [1, -1, Math.SQRT2],
  [-1, 1, Math.SQRT2],
  [-1, -1, Math.SQRT2],
];

export const groundOK = (C, s, i) => C.fl[s].dG[i] >= PCOST.inflateG;
export const airOK = (C, s, i) => C.fl[s].dA[i] >= PCOST.inflateA;
export const landOK = (C, s, i) => C.fl[s].dL[i] >= PCOST.land && C.fl[s].dG[i] >= PCOST.inflateG + 0.1 && C.fl[s].dO[i] >= PCOST.clearO;
// climb from storey s to s + 1 at cell i
export const shaftOK = (C, s, i) => s + 1 < C.fl.length && C.fl[s + 1].dV[i] >= PCOST.shaft && airOK(C, s, i) && airOK(C, s + 1, i);

export const node = (MM, s, i, L) => ((s * MM.floors[0].nx * MM.floors[0].nz + i) << 1) | L;
export const unnode = (MM, u) => {
  const n = MM.floors[0].nx * MM.floors[0].nz;
  const L = u & 1;
  const q = u >> 1;
  return {s: Math.floor(q / n), i: q % n, L};
};

// full Dijkstra from the start (storey, cell, layer). Returns g (cost per node) and the parent of each node.
// opts.noAir forbids flying (e.g. the battery reserve).
export function search(MM, C, s0, start, layer, opts = {}) {
  const M0 = MM.floors[0];
  const {nx, nz} = M0;
  const n = nx * nz;
  const N = n * MM.n;
  const g = new Float64Array(2 * N).fill(Infinity);
  const par = new Int32Array(2 * N).fill(-1);
  const h = new Heap();
  const s = ((s0 * n + start) << 1) | layer;
  g[s] = 0;
  h.push(0, s);
  // near the start the margins relax to what the robot already has (the map can grow around a parked robot)
  const sx = start % nx;
  const sz = (start - sx) / nx;
  const relaxG = Math.min(PCOST.inflateG, C.fl[s0].dG[start] - 0.02);
  const relaxA = Math.min(PCOST.inflateA, C.fl[s0].dA[start] - 0.02);
  const nearStart = (st, j) => {
    if (st !== s0) return false;
    const di = (j % nx) - sx;
    const dk = Math.floor(j / nx) - sz;
    return di * di + dk * dk < 144; // 1.2 m
  };
  let count = 0;
  while (h.size) {
    const u = h.pop();
    const gu = g[u];
    if (h.top > gu) continue; // stale entry
    count++;
    const q = u >> 1;
    const L = u & 1;
    const st = Math.floor(q / n);
    const cell = q - st * n;
    const M = MM.floors[st];
    const c = M.cls;
    const Cs = C.fl[st];
    const ci = cell % nx;
    const ck = (cell - ci) / nx;
    const push = (v, w) => {
      if (gu + w < g[v]) {
        g[v] = gu + w;
        par[v] = u;
        h.push(g[v], v);
      }
    };
    if (!opts.noAir) {
      // layer switch (take-off / landing) on a flat, known patch
      if (landOK(C, st, cell) && (L === 1 || airOK(C, st, cell))) push(u ^ 1, PCOST.switch);
      // storey change in the air
      if (L === 1) {
        if (shaftOK(C, st, cell)) push(((((st + 1) * n + cell) << 1) | 1), PCOST.vert);
        if (st > 0 && shaftOK(C, st - 1, cell)) push(((((st - 1) * n + cell) << 1) | 1), PCOST.vert);
      }
    }
    for (const [di, dk, len] of NB) {
      const i2 = ci + di;
      const k2 = ck + dk;
      if (i2 < 0 || k2 < 0 || i2 >= nx || k2 >= nz) continue;
      const j = k2 * nx + i2;
      let w = len * RES;
      if (L === 0) {
        if (c[j] === CLS.FLY || c[j] === CLS.WALL || c[j] === CLS.DROP) continue;
        // inside the safety margin: only allowed while moving away from the obstacle (escape after a bump)
        if (!(Cs.dG[j] >= PCOST.inflateG) && !(Cs.dG[j] >= Math.max(0.15, relaxG) && nearStart(st, j)) && !(Cs.dG[j] > Cs.dG[cell] && (Cs.dG[j] >= 0.15 || nearStart(st, j)))) {
          // opts.escape (only when the normal search reached almost nothing): within 1.2 m of where it stands, any
          // cell not touching an obstacle (a robot whose cell is a local clearance maximum must still have a move)
          if (opts.escape && nearStart(st, j) && Cs.dG[j] >= 0.1) w *= 1 + 2 * PCOST.squeezeCost;
          else if (Cs.dG[j] < PCOST.squeeze || Cs.dG[cell] < PCOST.squeeze) continue;
          else w *= 1 + PCOST.squeezeCost;
        }
        if (c[j] === CLS.UNKNOWN) w *= 1 + PCOST.unknownG;
        if (c[j] === CLS.CROUCH) w *= 1 + PCOST.crouch;
        if (Cs.dG[j] < PCOST.inflateG + 0.3) w *= 1 + PCOST.hug;
      } else {
        if (!(Cs.dA[j] >= PCOST.inflateA) && !(Cs.dA[j] >= Math.max(0.3, relaxA) && nearStart(st, j)) && !(Cs.dA[j] > Cs.dA[cell] && (Cs.dA[j] >= 0.3 || nearStart(st, j)))) continue;
        w *= 1 + PCOST.air + (M.unkH[j] ? 2 : 0);
      }
      push((((st * n + j) << 1) | L), w);
    }
  }
  return {g, par, n, count};
}

export const gAt = (res, s, i, L) => res.g[((s * res.n + i) << 1) | L];

// node list from the start to node v
export function backtrack(res, v) {
  const out = [];
  for (let u = v; u >= 0; u = res.par[u]) out.push(u);
  return out.reverse();
}

// turn a node list into waypoints {s, i, x, z, air, crouch}; keeps every mode and storey change, thins straight runs
export function waypoints(MM, nodes) {
  const M0 = MM.floors[0];
  const n = M0.nx * M0.nz;
  const pts = nodes.map((u) => {
    const q = u >> 1;
    const s = Math.floor(q / n);
    const i = q - s * n;
    return {s, i, x: M0.x0 + ((i % M0.nx) + 0.5) * RES, z: M0.z0 + (Math.floor(i / M0.nx) + 0.5) * RES, air: (u & 1) === 1, crouch: MM.floors[s].cls[i] === CLS.CROUCH};
  });
  const out = [];
  for (let k = 0; k < pts.length; k++) {
    const p = pts[k];
    const q = out[out.length - 1];
    const nx = pts[k + 1];
    const change = !q || q.air !== p.air || q.s !== p.s || (nx && (nx.air !== p.air || nx.s !== p.s));
    if (change || k === pts.length - 1 || p.crouch || Math.hypot(p.x - q.x, p.z - q.z) >= 0.4) out.push(p);
  }
  // drop the duplicate created by the layer switch (same cell, same storey, same layer twice)
  return out.filter((p, k) => !(k > 0 && out[k - 1].i === p.i && out[k - 1].air === p.air && out[k - 1].s === p.s));
}
