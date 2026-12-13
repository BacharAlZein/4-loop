// v4.0 multi-modal planner on the robot's own map: Dijkstra over (cell, layer), layer 0 = on the ground (drive or
// crouch), layer 1 = in the air. Switching layer is a transform (kneel & flip + take-off, or the reverse) and costs
// what it costs the robot: time and energy. So it flies only where flying is the cheapest way (or the only way).
import {Heap} from './lib.js';
import {CLS, RES} from './map.js';

export const PCOST = {
  unknownG: 0.35, // extra per metre through unknown cells (optimistic: plan into the unknown, replan on sight)
  crouch: 1.0, // extra per metre crouched (half speed)
  air: 2.0, // extra per metre in the air (≈ 440 W vs 28 W, but faster and straight)
  switch: 14, // one transform (≈ 9 s servos + spin up) in metres of driving
  hug: 0.8, // extra per metre close to an obstacle (keeps it in the middle of a doorway)
  inflateG: 0.5, // [A] keep the centre this far from obstacles on the ground (half diagonal 0.47 m: it turns in place)
  squeeze: 0.32, // [A] driving straight (no turning in place) the half width 0.2 m + 12 cm is enough: allowed at a high cost
  squeezeCost: 5,
  inflateA: 0.78, // [A] in the air: 1.23 m prop span / 2 + 16 cm (never through a doorway)
  land: 0.55, // [A] flat, known floor needed around a take-off / landing point (feet + kneel length)
};

// chamfer distance (m) from every cell to the nearest cell where bad(i) is true
function distTo(M, bad) {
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

// traversability layers, rebuilt when the map changes
export function buildCost(M) {
  const c = M.cls;
  const dG = distTo(M, (i) => c[i] === CLS.FLY || c[i] === CLS.WALL);
  // 'block' (ground bumper, camera refused) is for the wheels only; the air layer has its own marks (noFly)
  const dA = distTo(M, (i) => (c[i] === CLS.WALL && !M.unkH[i] && !M.block[i]) || M.noFly[i]);
  const dL = distTo(M, (i) => c[i] !== CLS.FREE || M.noLand[i]); // candidate landing / take-off patches (verified by a hover scan before touch-down)
  return {dG, dA, dL, version: M.version};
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

export const groundOK = (M, C, i) => C.dG[i] >= PCOST.inflateG;
export const airOK = (M, C, i) => C.dA[i] >= PCOST.inflateA;
export const landOK = (M, C, i) => C.dL[i] >= PCOST.land && C.dG[i] >= PCOST.inflateG + 0.1;

// full Dijkstra from the start cell/layer. Returns g (cost per node) and the parent of each node.
// node = cell * 2 + layer. opts.noAir forbids flying (e.g. the battery reserve).
export function search(M, C, start, layer, opts = {}) {
  const {nx, nz} = M;
  const n = nx * nz;
  const g = new Float64Array(2 * n).fill(Infinity);
  const par = new Int32Array(2 * n).fill(-1);
  const h = new Heap();
  const s = start * 2 + layer;
  g[s] = 0;
  h.push(0, s);
  const c = M.cls;
  // near the start the margins relax to what the robot already has (the map can grow around a parked robot)
  const sx = start % nx;
  const sz = (start - sx) / nx;
  const relaxG = Math.min(PCOST.inflateG, C.dG[start] - 0.02);
  const relaxA = Math.min(PCOST.inflateA, C.dA[start] - 0.02);
  const nearStart = (j) => {
    const di = (j % nx) - sx;
    const dk = Math.floor(j / nx) - sz;
    return di * di + dk * dk < 144; // 1.2 m
  };
  while (h.size) {
    const u = h.pop();
    const gu = g[u];
    if (h.top > gu) continue; // stale entry
    const cell = u >> 1;
    const L = u & 1;
    const ci = cell % nx;
    const ck = (cell - ci) / nx;
    // layer switch (take-off / landing) on a flat, known patch
    if (!opts.noAir) {
      const v = cell * 2 + (1 - L);
      if (landOK(M, C, cell) && (L === 1 || airOK(M, C, cell)) && gu + PCOST.switch < g[v]) {
        g[v] = gu + PCOST.switch;
        par[v] = u;
        h.push(g[v], v);
      }
    }
    for (const [di, dk, len] of NB) {
      const i2 = ci + di;
      const k2 = ck + dk;
      if (i2 < 0 || k2 < 0 || i2 >= nx || k2 >= nz) continue;
      const j = k2 * nx + i2;
      let w = len * RES;
      if (L === 0) {
        if (c[j] === CLS.FLY || c[j] === CLS.WALL) continue;
        // inside the safety margin: only allowed while moving away from the obstacle (escape after a bump)
        if (!groundOK(M, C, j) && !(C.dG[j] >= Math.max(0.15, relaxG) && nearStart(j)) && !(C.dG[j] > C.dG[cell] && (C.dG[j] >= 0.15 || nearStart(j)))) {
          if (C.dG[j] < PCOST.squeeze || C.dG[cell] < PCOST.squeeze) continue;
          w *= 1 + PCOST.squeezeCost;
        }
        if (c[j] === CLS.UNKNOWN) w *= 1 + PCOST.unknownG;
        if (c[j] === CLS.CROUCH) w *= 1 + PCOST.crouch;
        if (C.dG[j] < PCOST.inflateG + 0.3) w *= 1 + PCOST.hug;
      } else {
        if (!airOK(M, C, j) && !(C.dA[j] >= Math.max(0.3, relaxA) && nearStart(j)) && !(C.dA[j] > C.dA[cell] && (C.dA[j] >= 0.3 || nearStart(j)))) continue;
        w *= 1 + PCOST.air + (M.unkH[j] ? 2 : 0);
      }
      const v = j * 2 + L;
      if (gu + w < g[v]) {
        g[v] = gu + w;
        par[v] = u;
        h.push(g[v], v);
      }
    }
  }
  return {g, par};
}

// node list from the start to node v (cell*2+layer)
export function backtrack(res, v) {
  const out = [];
  for (let u = v; u >= 0; u = res.par[u]) out.push(u);
  return out.reverse();
}

// turn a node list into waypoints {x, z, air, crouch, i}; keeps every mode change and thins straight runs
export function waypoints(M, nodes) {
  const pts = nodes.map((u) => {
    const i = u >> 1;
    return {i, x: M.x0 + ((i % M.nx) + 0.5) * RES, z: M.z0 + (Math.floor(i / M.nx) + 0.5) * RES, air: (u & 1) === 1, crouch: M.cls[i] === CLS.CROUCH};
  });
  const out = [];
  for (let k = 0; k < pts.length; k++) {
    const p = pts[k];
    const q = out[out.length - 1];
    const change = !q || q.air !== p.air || (pts[k + 1] && pts[k + 1].air !== p.air);
    if (change || k === pts.length - 1 || p.crouch || !q || Math.hypot(p.x - q.x, p.z - q.z) >= 0.4) out.push(p);
  }
  // drop the duplicate created by the layer switch (same cell twice)
  return out.filter((p, k) => !(k > 0 && out[k - 1].i === p.i && out[k - 1].air === p.air));
}
