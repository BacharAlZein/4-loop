// v4.0 shared helpers: maths, seeded random, oriented boxes and ray casting. No three.js (runs in node tests too).
export const D2R = Math.PI / 180;
export const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
export const approach = (v, t, rate, dt) => v + clamp(t - v, -rate * dt, rate * dt);
export const wrapPi = (a) => Math.atan2(Math.sin(a), Math.cos(a));
export const smooth = (x) => {
  const u = clamp(x, 0, 1);
  return u * u * (3 - 2 * u);
};

// mulberry32: the same seed gives the same scenario and the same noise
export const rng = (seed) => () => {
  seed |= 0;
  seed = (seed + 0x6d2b79f5) | 0;
  let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
  t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
  return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
};
export const gauss = (r) => {
  const u = Math.max(1e-9, r());
  return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * r());
};

// rotation R = Ry(yaw) * Rx(rx) * Rz(rz), stored column-major: R[0..2] = the box's local x axis in world, etc.
function rot(rx, ry, rz) {
  const [cx, sx, cy, sy, cz, sz] = [Math.cos(rx), Math.sin(rx), Math.cos(ry), Math.sin(ry), Math.cos(rz), Math.sin(rz)];
  // Rx*Rz first
  const A = [
    [cz, -sz, 0],
    [cx * sz, cx * cz, -sx],
    [sx * sz, sx * cz, cx],
  ];
  const Y = [
    [cy, 0, sy],
    [0, 1, 0],
    [-sy, 0, cy],
  ];
  const m = Y.map((row) => [0, 1, 2].map((j) => row[0] * A[0][j] + row[1] * A[1][j] + row[2] * A[2][j]));
  return Float64Array.from([m[0][0], m[1][0], m[2][0], m[0][1], m[1][1], m[2][1], m[0][2], m[1][2], m[2][2]]);
}

// oriented box: centre c, half sizes h, rotation [rx, yaw, rz]. kind: what it is to the sensors and the planner.
export function obb(c, h, r = [0, 0, 0], kind = 'rubble', mat = null) {
  const R = rot(r[0], r[1], r[2]);
  const ext = [0, 1, 2].map((i) => Math.abs(R[i]) * h[0] + Math.abs(R[3 + i]) * h[1] + Math.abs(R[6 + i]) * h[2]);
  return {c, h, R, r, kind, mat: mat ?? kind, min: c.map((v, i) => v - ext[i]), max: c.map((v, i) => v + ext[i])};
}
export const aab = (x0, x1, y0, y1, z0, z1, kind, mat) => obb([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2], [(x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2], [0, 0, 0], kind, mat);

// ray (origin o, unit direction d) against an oriented box: distance and world normal of the first hit, or null
export function rayObb(o, d, b, tMax) {
  // quick reject on the world bounding box
  let t0 = 0;
  let t1 = tMax;
  for (let i = 0; i < 3; i++) {
    if (Math.abs(d[i]) < 1e-12) {
      if (o[i] < b.min[i] || o[i] > b.max[i]) return null;
    } else {
      let a = (b.min[i] - o[i]) / d[i];
      let c = (b.max[i] - o[i]) / d[i];
      if (a > c) [a, c] = [c, a];
      if (a > t0) t0 = a;
      if (c < t1) t1 = c;
      if (t0 > t1) return null;
    }
  }
  const R = b.R;
  const p = [o[0] - b.c[0], o[1] - b.c[1], o[2] - b.c[2]];
  t0 = 0;
  t1 = tMax;
  let axis = -1;
  let sgn = 1;
  for (let a = 0; a < 3; a++) {
    const ax = [R[3 * a], R[3 * a + 1], R[3 * a + 2]];
    const e = ax[0] * p[0] + ax[1] * p[1] + ax[2] * p[2];
    const f = ax[0] * d[0] + ax[1] * d[1] + ax[2] * d[2];
    const h = b.h[a];
    if (Math.abs(f) < 1e-12) {
      if (Math.abs(e) > h) return null;
      continue;
    }
    let ta = (-h - e) / f;
    let tb = (h - e) / f;
    let s = -1;
    if (ta > tb) {
      [ta, tb] = [tb, ta];
      s = 1;
    }
    if (ta > t0) {
      t0 = ta;
      axis = a;
      sgn = s;
    }
    if (tb < t1) t1 = tb;
    if (t0 > t1) return null;
  }
  if (axis < 0) return null; // origin inside the box
  const n = [R[3 * axis] * sgn, R[3 * axis + 1] * sgn, R[3 * axis + 2] * sgn];
  // the entry face normal points against the ray
  if (n[0] * d[0] + n[1] * d[1] + n[2] * d[2] > 0) n.forEach((v, i) => (n[i] = -v));
  return {t: t0, n};
}

// is the world point inside an oriented box (with margin)?
export function inObb(p, b, m = 0) {
  const q = [p[0] - b.c[0], p[1] - b.c[1], p[2] - b.c[2]];
  for (let a = 0; a < 3; a++) {
    const e = b.R[3 * a] * q[0] + b.R[3 * a + 1] * q[1] + b.R[3 * a + 2] * q[2];
    if (Math.abs(e) > b.h[a] + m) return false;
  }
  return true;
}

// binary min-heap keyed by f (A*)
export class Heap {
  constructor() {
    this.k = [];
    this.v = [];
  }
  get size() {
    return this.k.length;
  }
  push(key, val) {
    const k = this.k;
    const v = this.v;
    let i = k.length;
    k.push(key);
    v.push(val);
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (k[p] <= key) break;
      k[i] = k[p];
      v[i] = v[p];
      i = p;
    }
    k[i] = key;
    v[i] = val;
  }
  pop() {
    const k = this.k;
    const v = this.v;
    const top = v[0];
    this.top = k[0];
    const lk = k.pop();
    const lv = v.pop();
    const n = k.length;
    if (n) {
      let i = 0;
      for (;;) {
        let c = 2 * i + 1;
        if (c >= n) break;
        if (c + 1 < n && k[c + 1] < k[c]) c++;
        if (k[c] >= lk) break;
        k[i] = k[c];
        v[i] = v[c];
        i = c;
      }
      k[i] = lk;
      v[i] = lv;
    }
    return top;
  }
}
