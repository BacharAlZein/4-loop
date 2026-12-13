// v4.0 scenario: an earthquake site seen in full 3D. The robot moves on the ground plane in x AND z (turning, going
// around things) and flies in y. Every solid is an oriented box: the same boxes are drawn (world3d.js), scanned by the
// LiDARs (sensors.js) and stop the robot (collision check), so the picture, the sensor readings and the contacts agree.
//
//   x = east, z = south, y = up. Metres. The site is fenced by ruined walls (2.4 m) x -12..12, z -9..9.
//
//        z = -9  ┌──────────────────────────────────────────────────────────┐
//                │            ┌──── ROOM A ─────┬──── ROOM B ─────┐        │
//                │            │                 door (open)      │        │
//                │            │                 │                │        │
//                │            └──BEAM 0.48 m────┴───HEAP 0.55 m──┘        │
//        z = 0   │   CAR                                                   │
//                │  ═══════════ RUBBLE RIDGE 0.6 m ═══════════════════════│
//                │ START                 HEAP 0.7 m        ┌PANCAKED SLAB┐│
//        z = 9   └─────────────────────────────────────────┴── 1.6 m ─────┘┘
//
// Victims are placed by the seed among candidate spots and are NOT known to the robot: it has to find them with the
// person detector. One is always on the pancaked slab, where a ground camera cannot see: the robot must fly up.
import {aab, D2R, inObb, obb, rayObb, rng} from './lib.js';

export const SITE = {
  name: 'EARTHQUAKE SITE · COLLAPSED HOUSE + YARD · 24 × 18 m',
  x0: -12,
  x1: 12,
  z0: -9,
  z1: 9,
  start: {x: -10.2, z: 7.4, yaw: 0},
  wallH: 2.4,
  house: {x0: -2.2, x1: 8.2, z0: -8.2, z1: -1.0, h: 2.6, t: 0.2, midX: 3.0},
  beam: {x0: -0.7, x1: 0.7, under: 0.48, t: 0.22}, // fallen beam across door A (gap 0.48 m → crouch)
  doorA: {x0: -0.7, x1: 0.7},
  doorB: {x0: 5.2, x1: 6.6}, // blocked by a 0.55 m heap → fly over or go round through room A
  doorAB: {z0: -5.6, z1: -4.2}, // open door in the middle wall
  ridge: {x0: -12, x1: 12, z0: 0.7, z1: 1.7, h: 0.6},
  car: {x0: -6.9, x1: -4.5, z0: 1.9, z1: 3.7, h: 1.45},
  heap: {x: 1.2, z: 5.0, h: 0.72},
  slab: {x0: 6.6, x1: 10.2, z0: 4.4, z1: 8.0, h: 1.6},
};

// candidate victim spots inside the house (kept clear of roof debris)
const HOUSE_SPOTS = [[-1.2, -7.0], [1.6, -2.4], [7.2, -7.0], [5.2, -4.6]];
export const BOXES = [];
const B = (b) => (BOXES.push(b), b);

(function build() {
  const s = SITE;
  const W = s.wallH;
  // ---- perimeter (ruined boundary walls)
  B(aab(s.x0 - 0.25, s.x1 + 0.25, 0, W, s.z0 - 0.25, s.z0, 'wall', 'plaster'));
  B(aab(s.x0 - 0.25, s.x1 + 0.25, 0, W, s.z1, s.z1 + 0.25, 'wall', 'plaster'));
  B(aab(s.x0 - 0.25, s.x0, 0, W, s.z0, s.z1, 'wall', 'plaster'));
  B(aab(s.x1, s.x1 + 0.25, 0, W, s.z0, s.z1, 'wall', 'plaster'));

  // ---- the house: roof gone (fallen inside as rubble), walls 2.6 m
  const h = s.house;
  const t = h.t;
  B(aab(h.x0, h.x1, 0, h.h, h.z0 - t, h.z0, 'wall', 'plaster')); // north
  B(aab(h.x0 - t, h.x0, 0, h.h, h.z0 - t, h.z1 + t, 'wall', 'plaster')); // west
  B(aab(h.x1, h.x1 + t, 0, h.h, h.z0 - t, h.z1 + t, 'wall', 'plaster')); // east
  // south wall with two doors
  B(aab(h.x0, s.doorA.x0, 0, h.h, h.z1, h.z1 + t, 'wall', 'plaster'));
  B(aab(s.doorA.x1, s.doorB.x0, 0, h.h, h.z1, h.z1 + t, 'wall', 'plaster'));
  B(aab(s.doorB.x1, h.x1, 0, h.h, h.z1, h.z1 + t, 'wall', 'plaster'));
  B(aab(s.doorA.x0, s.doorA.x1, 2.1, h.h, h.z1, h.z1 + t, 'wall', 'plaster')); // lintels
  B(aab(s.doorB.x0, s.doorB.x1, 2.1, h.h, h.z1, h.z1 + t, 'wall', 'plaster'));
  // middle wall with the open door
  B(aab(h.midX - t / 2, h.midX + t / 2, 0, h.h, h.z0, s.doorAB.z0, 'wall', 'plaster'));
  B(aab(h.midX - t / 2, h.midX + t / 2, 0, h.h, s.doorAB.z1, h.z1, 'wall', 'plaster'));
  B(aab(h.midX - t / 2, h.midX + t / 2, 2.1, h.h, s.doorAB.z0, s.doorAB.z1, 'wall', 'plaster'));
  // fallen beam across door A: resting on rubble at both jambs, underside 0.48 m
  B(aab(s.beam.x0 - 0.25, s.beam.x1 + 0.25, s.beam.under, s.beam.under + s.beam.t, h.z1 - 0.15, h.z1 + 0.35, 'slab', 'concrete'));
  for (const x of [s.beam.x0 - 0.12, s.beam.x1 + 0.12]) B(aab(x - 0.14, x + 0.14, 0, s.beam.under, h.z1 - 0.1, h.z1 + 0.3, 'rubble', 'debris'));
  // heap in door B (0.55 m, wall to wall of the opening, spilling both ways)
  const r = rng(11);
  for (let i = 0; i < 7; i++) {
    const x = s.doorB.x0 + 0.1 + (i / 6) * (s.doorB.x1 - s.doorB.x0 - 0.2);
    B(obb([x, 0.2 + 0.08 * r(), h.z1 + 0.1 + (r() - 0.5) * 0.3], [0.32, 0.2 + 0.06 * r(), 0.55], [0.12 * (r() - 0.5), (r() - 0.5) * 0.8, 0.1 * (r() - 0.5)], 'rubble', 'debris'));
  }
  // roof debris inside the rooms (low, the robot crosses or avoids it) and a fallen ceiling panel leaning on the wall
  for (let i = 0; i < 10; i++) {
    const x = h.x0 + 0.8 + r() * (h.x1 - h.x0 - 1.6);
    const z = h.z0 + 0.6 + r() * 1.2;
    if (Math.abs(x - h.midX) < 0.6) continue;
    if (HOUSE_SPOTS.some(([vx, vz]) => Math.hypot(vx - x, vz - z) < 1.1)) continue; // leave room for a person
    B(obb([x, 0.12, z], [0.25 + 0.25 * r(), 0.12 + 0.1 * r(), 0.2 + 0.2 * r()], [0.2 * (r() - 0.5), r() * 3, 0.2 * (r() - 0.5)], 'rubble', r() < 0.5 ? 'debris' : 'concrete'));
  }
  B(obb([h.x1 - 0.55, 1.0, -3.2], [0.08, 1.15, 0.9], [0, 0, -0.42], 'slab', 'concrete')); // leaning panel, room B

  // ---- yard
  // rubble ridge (the house's fallen façade spread across the yard): 0.6 m, with a gap at the west end
  for (let x = s.ridge.x0 + 0.35; x < s.ridge.x1 - 0.2; x += 0.62) {
    B(obb([x, 0.24 + 0.06 * r(), (s.ridge.z0 + s.ridge.z1) / 2 + (r() - 0.5) * 0.2], [0.38, 0.24 + 0.08 * r(), 0.55], [0.15 * (r() - 0.5), (r() - 0.5) * 0.5, 0.12 * (r() - 0.5)], 'rubble', r() < 0.6 ? 'debris' : 'blocks'));
  }
  // crushed car (body + cabin)
  const c = s.car;
  B(aab(c.x0, c.x1, 0.12, 0.85, c.z0, c.z1, 'car', 'car'));
  B(obb([(c.x0 + c.x1) / 2 + 0.15, 1.15, (c.z0 + c.z1) / 2], [0.7, 0.3, 0.8], [0, 0, 0.08], 'car', 'carTop'));
  // rubble heap in the yard (0.72 m)
  for (let i = 0; i < 9; i++) {
    const a = (i / 9) * Math.PI * 2;
    const rr = i === 0 ? 0 : 0.55 + 0.2 * r();
    B(obb([s.heap.x + rr * Math.cos(a), i === 0 ? s.heap.h / 2 : 0.22, s.heap.z + rr * Math.sin(a)], [0.45, i === 0 ? s.heap.h / 2 : 0.22, 0.4], [0.1 * (r() - 0.5), r() * 3, 0.1 * (r() - 0.5)], 'rubble', 'debris'));
  }
  // pancaked slab: two floor slabs stacked on crushed columns, top 1.6 m (seen from the ground only edge-on)
  const p = s.slab;
  B(aab(p.x0, p.x1, 0, 0.75, p.z0 + 0.2, p.z1 - 0.2, 'rubble', 'concrete'));
  B(aab(p.x0 - 0.1, p.x1, 0.75, 1.0, p.z0, p.z1, 'slab', 'concrete'));
  B(aab(p.x0 + 0.2, p.x1, 1.0, 1.35, p.z0 + 0.3, p.z1 - 0.1, 'rubble', 'debris'));
  B(aab(p.x0, p.x1, 1.35, p.h, p.z0 + 0.1, p.z1, 'slab', 'concrete'));
  // scattered blocks (low, < 5 cm: the wheels roll over them) — picture only, flagged 'deco'
  for (let i = 0; i < 26; i++) {
    const x = s.x0 + 1 + r() * (s.x1 - s.x0 - 2);
    const z = 1.9 + r() * 6.8;
    B(obb([x, 0.02, z], [0.1, 0.02, 0.05], [0, r() * 3, 0], 'deco', 'blocks'));
  }
})();

// solids that matter to the sensors and the wheels (deco pieces are below the 5 cm step and are not scanned)
export const SOLIDS = BOXES.filter((b) => b.kind !== 'deco');

// ------------------------------------------------------------ victims (seeded among candidate spots)
// base = floor height under the victim. yaw = which way the person faces (legs point along -x local).
const CAND = {
  house: [
    {x: -1.2, z: -7.0, yaw: -0.4, label: 'ROOM A · NORTH-WEST CORNER'},
    {x: 1.6, z: -2.4, yaw: 2.6, label: 'ROOM A · BEHIND THE DOOR'},
    {x: 7.2, z: -7.0, yaw: -2.3, label: 'ROOM B · NORTH-EAST CORNER'},
    {x: 5.2, z: -4.6, yaw: 0.3, label: 'ROOM B · BY THE MIDDLE WALL'},
  ],
  yard: [
    {x: -8.0, z: 4.8, yaw: 0.7, label: 'YARD · BEHIND THE CAR'},
    {x: 2.6, z: 6.6, yaw: 2.2, label: 'YARD · SOUTH OF THE HEAP'},
    {x: -9.8, z: -6.8, yaw: -0.8, label: 'YARD · NORTH-WEST CORNER'},
    {x: 9.6, z: -0.2, yaw: 3.0, label: 'YARD · EAST, NORTH OF THE RIDGE'},
  ],
  slab: [
    {x: 8.6, z: 6.1, yaw: 2.8, label: 'ON THE PANCAKED SLAB · 1.6 m UP'},
    {x: 7.9, z: 5.5, yaw: -2.0, label: 'ON THE PANCAKED SLAB · 1.6 m UP'},
  ],
};

export function placeVictims(seed) {
  const r = rng(seed * 7919 + 13);
  const pick = (a) => a[Math.floor(r() * a.length) % a.length];
  const vs = [pick(CAND.house), pick(CAND.yard), pick(CAND.slab)];
  return vs.map((v, i) => ({
    id: `V${i + 1}`,
    ...v,
    yaw: v.yaw + (r() - 0.5) * 0.6,
    base: v.label.includes('SLAB') ? SITE.slab.h : 0,
  }));
}

// body box of a sitting victim (for the LiDAR and the collision check) and points on the upper body
export function victimBox(v) {
  const ca = Math.cos(v.yaw);
  const sa = Math.sin(v.yaw);
  // local x of the centre (-0.18) rotated by yaw about +y: world = (x cos, -x sin)
  return obb([v.x - 0.18 * ca, v.base + 0.38, v.z + 0.18 * sa], [0.44, 0.38, 0.3], [0, v.yaw, 0], 'victim', 'victim');
}
export function victimPts(v) {
  const ca = Math.cos(v.yaw);
  const sa = Math.sin(v.yaw);
  const pts = [];
  const wp = (x, y, z) => pts.push([v.x + x * ca + z * sa, v.base + y, v.z - x * sa + z * ca]);
  for (let i = 0; i < 6; i++) wp(0.12 + 0.04 * Math.cos((i / 6) * Math.PI * 2) - 0.05, 0.66 + 0.07 * Math.sin((i / 6) * Math.PI * 2), 0.06 * Math.cos(i));
  for (const y of [0.24, 0.32, 0.4, 0.48]) for (const z of [-0.1, 0, 0.1]) wp(-0.06 + y * 0.18, y, z);
  for (const [x, y, z] of [[0.05, 0.4, -0.2], [0.0, 0.28, -0.23], [-0.05, 0.42, 0.2], [-0.24, 0.33, 0.24], [-0.02, 0.56, 0]]) wp(x, y, z);
  return pts;
}

// ------------------------------------------------------------ queries
// first hit of a ray among the solids (+ the victims' bodies): {t, n, b} or null
export function raycast(o, d, tMax, extra = null) {
  let best = null;
  const test = (b) => {
    const h = rayObb(o, d, b, best ? best.t : tMax);
    if (h && (!best || h.t < best.t)) best = {t: h.t, n: h.n, b};
  };
  for (const b of SOLIDS) test(b);
  if (extra) for (const b of extra) test(b);
  // the ground plane y = 0
  if (d[1] < -1e-9) {
    const t = -o[1] / d[1];
    if (t > 0 && t < (best ? best.t : tMax)) best = {t, n: [0, 1, 0], b: null};
  }
  return best;
}

// floor height under (x, z): the ground or the top of a flat slab big enough to stand on
export function groundAt(x, z) {
  const p = SITE.slab;
  if (x > p.x0 + 0.05 && x < p.x1 - 0.05 && z > p.z0 + 0.15 && z < p.z1 - 0.05) return p.h;
  return 0;
}

// does a robot body of half length a, half width w at (x, z, yaw), occupying heights y0..y1, hit a solid?
// (sampled on the footprint outline: enough for the 10 cm features of this site)
// w = 0: a disc of radius a (the props in flight)
export function collides(x, z, yaw, a, w, y0, y1, extra = null) {
  const ca = Math.cos(yaw);
  const sa = Math.sin(yaw);
  const pts = [[x, z]];
  if (w === 0) for (let k = 0; k < 16; k++) pts.push([x + a * Math.cos((k * Math.PI) / 8), z + a * Math.sin((k * Math.PI) / 8)]);
  else
    for (let i = -2; i <= 2; i++) {
      const u = (i / 2) * a;
      for (const v of [-w, 0, w]) pts.push([x + u * ca + v * sa, z - u * sa + v * ca]);
    }
  const ys = [y0 + 0.02, (y0 + y1) / 2, y1];
  const list = extra ? SOLIDS.concat(extra) : SOLIDS;
  for (const b of list) {
    if (b.max[1] < y0 + 0.055 || b.min[1] > y1) continue; // below the 5 cm step, or overhead
    for (const [px, pz] of pts) {
      if (px < b.min[0] - 0.01 || px > b.max[0] + 0.01 || pz < b.min[2] - 0.01 || pz > b.max[2] + 0.01) continue;
      for (const y of ys) if (inObb([px, y, pz], b, 0.01)) return b;
    }
  }
  return null;
}

export const FACT = {
  inflate: 0.42, // [A] planner keeps the robot centre this far from obstacles (half length 0.45 m, turns in place)
  bodyA: 0.42, // [A] half length used for the collision check (wheels in drive pose, v2.0 envelope ~0.9 m)
  bodyW: 0.2, // [A] half width in drive (~0.32 m + tyre bulge)
};
export {D2R};
