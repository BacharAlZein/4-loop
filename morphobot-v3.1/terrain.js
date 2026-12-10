// Ray casting against the active set of oriented boxes (building.js) plus the y = 0 floor plane.
// Used by the LiDARs, the camera occlusion test and the wheel/foot contacts. No three.js.

let SOLIDS = [];
let CELL0 = 0;
let CELLS = [];
const CW = 0.5; // bucket width along x
let stamp = 1;

export function setSolids(list) {
  SOLIDS = list;
  CELLS = [];
  if (!list.length) return;
  CELL0 = Math.floor(Math.min(...list.map((b) => b.min[0])) / CW) * CW;
  const n = Math.ceil((Math.max(...list.map((b) => b.max[0])) - CELL0) / CW) + 1;
  CELLS = Array.from({length: n}, () => []);
  for (const b of list) {
    b._s = 0;
    const i0 = Math.max(0, Math.floor((b.min[0] - CELL0) / CW));
    const i1 = Math.min(n - 1, Math.floor((b.max[0] - CELL0) / CW));
    for (let i = i0; i <= i1; i++) CELLS[i].push(b);
  }
}
export const solids = () => SOLIDS;

// ray vs one box: entry distance and world normal y, or null. Rays starting inside a box ignore it.
function hitBox(b, ox, oy, oz, dx, dy, dz, maxT) {
  const R = b.R;
  const px = ox - b.c[0];
  const py = oy - b.c[1];
  const pz = oz - b.c[2];
  let t0 = 0;
  let t1 = maxT;
  let ax = -1;
  let sgn = 0;
  for (let a = 0; a < 3; a++) {
    const o = px * R[3 * a] + py * R[3 * a + 1] + pz * R[3 * a + 2];
    const d = dx * R[3 * a] + dy * R[3 * a + 1] + dz * R[3 * a + 2];
    const h = b.h[a];
    if (Math.abs(d) < 1e-12) {
      if (o < -h || o > h) return null;
      continue;
    }
    let ta = (-h - o) / d;
    let tb = (h - o) / d;
    let s = -1; // entering through the -h face
    if (ta > tb) {
      [ta, tb] = [tb, ta];
      s = 1;
    }
    if (ta > t0) {
      t0 = ta;
      ax = a;
      sgn = s;
    }
    if (tb < t1) t1 = tb;
    if (t0 > t1) return null;
  }
  if (ax < 0) return null;
  // world normal of the entry face = sgn * local axis ax
  const ny = sgn * R[3 * ax + 1];
  // classes: 1 = walkable top, -1 = underside (incl. sloping ceilings), 0 = face
  return {t: t0, ny: ny > 0.7 ? 1 : ny < -0.3 ? -1 : 0};
}

export function cast(ox, oy, oz, dx, dy, dz, maxT, skipKind = null) {
  let best = maxT;
  let ny = null;
  let kind = null;
  if (dy < -1e-9) {
    const t = -oy / dy;
    if (t > 0 && t < best) {
      best = t;
      ny = 1;
      kind = 'floor';
    }
  }
  if (CELLS.length) {
    stamp++;
    const n = CELLS.length;
    const ci = (x) => Math.floor((x - CELL0) / CW);
    let i = ci(ox);
    const step = dx > 1e-12 ? 1 : dx < -1e-12 ? -1 : 0;
    const iEnd = step === 0 ? i : ci(ox + dx * best);
    for (;;) {
      if (i >= 0 && i < n) {
        for (const b of CELLS[i]) {
          if (b._s === stamp || b.kind === skipKind) continue;
          b._s = stamp;
          const h = hitBox(b, ox, oy, oz, dx, dy, dz, best);
          if (h && h.t < best) {
            best = h.t;
            ny = h.ny;
            kind = b.kind;
          }
        }
      }
      if (step === 0 || i === iEnd) break;
      // stop once the next cell starts beyond the best hit
      const xNext = CELL0 + (step > 0 ? i + 1 : i) * CW;
      if ((xNext - ox) / dx > best) break;
      i += step;
      if ((step > 0 && i > n) || (step < 0 && i < -1)) break;
    }
  }
  return ny === null ? null : {t: best, ny, kind};
}

// height of the first upward-facing surface at or below y + 0.3 (the y = 0 floor if nothing)
export function groundAt(x, y, z) {
  const oy = y + 0.3;
  let t = 0;
  let from = oy;
  for (let k = 0; k < 4; k++) {
    const h = cast(x, from, z, 0, -1, 0, from + 1);
    if (!h) return 0;
    if (h.ny === 1) return from - h.t;
    // hit a side or underside (ray grazing an edge): continue just below it
    t = h.t + 1e-4;
    from -= t;
  }
  return Math.max(0, from);
}

// how deep a point is inside a solid (the y = 0 floor plane included): {depth (m, 0 if outside), kind}
export function insideDepth(x, y, z) {
  let best = {depth: Math.max(0, -y), kind: y < 0 ? 'floor' : null};
  if (!CELLS.length) return best;
  const i = Math.floor((x - CELL0) / CW);
  if (i < 0 || i >= CELLS.length) return best;
  for (const b of CELLS[i]) {
    const R = b.R;
    const px = x - b.c[0];
    const py = y - b.c[1];
    const pz = z - b.c[2];
    let d = Infinity;
    for (let a = 0; a < 3; a++) {
      const o = px * R[3 * a] + py * R[3 * a + 1] + pz * R[3 * a + 2];
      d = Math.min(d, b.h[a] - Math.abs(o));
      if (d <= 0) break;
    }
    if (d > best.depth) best = {depth: d, kind: b.kind};
  }
  return best;
}
