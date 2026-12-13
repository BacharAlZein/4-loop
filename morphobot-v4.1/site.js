// v4.1 scenario: a burning apartment building (single storey, roof removed for the view), seen in full 3D.
// The robot moves on the ground plane in x AND z and flies in y. Every solid is an oriented box: the same boxes are
// drawn (world3d.js), scanned by the LiDARs (sensors.js) and stop the robot (collision check).
//
//   x = east, z = south, y = up. Metres. Fenced yard x -12..12, z -9..9; the building x -9..9, z -8..3.
//
//   z=-8  ┌──R1──┬──R2──┬──R3──┬──R4──┐      walls 2.8 m (above the 2.0 m fly-over rule)
//         │ bed  │table │ sofa ◄door►  │      R3–R4 door = the bypass round the fire
//   z=-3.4├─□────┴─□────┴─□────┴─□────┤
//         │ corridor ═BEAM 0.48═    🔥 PILE ───────┤      gas fire in the corridor between the R3 and R4 doors
//   z=-1.4├──────┬──────────┬──────┤
//         │  S1  □  HALL    □  S2  │      main door in the south wall (x -1.1..1.1)
//   z= 3  └──────┴────▢─────┴──────┘
//
// Victims are placed by the seed among candidate spots and are NOT known to the robot. One is always BEHIND THE FIRE
// (room 4 or the corridor's east end): the robot must find the bypass, because the corridor is blocked by heat.
import {aab, D2R, inObb, obb, rayObb, rng} from './lib.js';

export const SITE = {
  name: 'BURNING BUILDING · APARTMENT FLOOR WITH A GAS FIRE · 24 × 18 m',
  x0: -12,
  x1: 12,
  z0: -9,
  z1: 9,
  start: {x: -10.2, z: 7.4, yaw: 0},
  wallH: 2.4,
  bld: {x0: -9, x1: 9, z0: -8, z1: 3, h: 2.8, t: 0.2},
  mainDoor: {x0: -1.1, x1: 1.1},
  beam: {x: -5.2, under: 0.48},
  fire: {x: 4.5, z: -2.4},
  // floor patches for the picture (tiles inside, asphalt yard, debris round the building)
  floors: [
    {x0: -9, x1: 9, z0: -8, z1: 3, mat: 'tiles'},
    {x0: -12, x1: 12, z0: 3, z1: 9, mat: 'asphalt'},
    {x0: -12, x1: -9, z0: -9, z1: 3, mat: 'debris'},
    {x0: 9, x1: 12, z0: -9, z1: 3, mat: 'debris'},
    {x0: -9, x1: 9, z0: -9, z1: -8, mat: 'debris'},
  ],
};

export const BOXES = [];
const B = (b) => (BOXES.push(b), b);

// wall along x at z = zc from x0..x1, gaps = [[a, b], …] (doors, with a lintel from 2.1 m)
function hwall(x0, x1, zc, gaps = [], t = 0.2, h = SITE.bld.h) {
  let a = x0;
  for (const [d0, d1] of gaps.slice().sort((p, q) => p[0] - q[0])) {
    if (d0 > a) B(aab(a, d0, 0, h, zc - t / 2, zc + t / 2, 'wall', 'plaster'));
    B(aab(d0, d1, 2.1, h, zc - t / 2, zc + t / 2, 'wall', 'plaster'));
    a = d1;
  }
  if (a < x1) B(aab(a, x1, 0, h, zc - t / 2, zc + t / 2, 'wall', 'plaster'));
}
function vwall(z0, z1, xc, gaps = [], t = 0.2, h = SITE.bld.h) {
  let a = z0;
  for (const [d0, d1] of gaps.slice().sort((p, q) => p[0] - q[0])) {
    if (d0 > a) B(aab(xc - t / 2, xc + t / 2, 0, h, a, d0, 'wall', 'plaster'));
    B(aab(xc - t / 2, xc + t / 2, 2.1, h, d0, d1, 'wall', 'plaster'));
    a = d1;
  }
  if (a < z1) B(aab(xc - t / 2, xc + t / 2, 0, h, a, z1, 'wall', 'plaster'));
}
// a table: top on four thin legs (the robot can drive under a 0.72 m table; a 0.56 m desk needs a crouch)
function table(x0, x1, z0, z1, top, mat = 'wood') {
  B(aab(x0, x1, top - 0.06, top, z0, z1, 'furn', mat));
  for (const x of [x0, x1 - 0.06]) for (const z of [z0, z1 - 0.06]) B(aab(x, x + 0.06, 0, top - 0.06, z, z + 0.06, 'furn', mat));
}

// door centres of the four rooms on the corridor
const ROOM_DOORS = [-6.75, -2.25, 2.25, 6.75];
const SOFT = [[-6.4, -5.3]]; // the room-to-room doors (z range)
// candidate victim spots (kept clear of the debris scatter)
const SPOTS = [];
// ------------------------------------------------------------ victims (seeded among candidate spots)
// zone A = near the entrance side, B = the middle, C = behind the fire (the bypass is the only way)
export const CAND = {
  A: [
    {x: -8.0, z: -4.5, yaw: 0.6, label: 'ROOM 1 · BY THE WEST WALL'},
    {x: -5.5, z: 2.2, yaw: 2.4, label: 'FLAT S1 · BEHIND THE SOFA'},
    {x: -8.2, z: -0.5, yaw: -0.5, label: 'FLAT S1 · NORTH-WEST CORNER'},
    {x: -6.2, z: -5.9, yaw: 0.3, label: 'ROOM 1 · BESIDE THE BED'},
  ],
  B: [
    {x: -1.2, z: -7.0, yaw: -0.8, label: 'ROOM 2 · NORTH-EAST CORNER'},
    {x: -3.3, z: -7.2, yaw: 0.9, label: 'ROOM 2 · NORTH-WEST CORNER'},
    {x: 3.4, z: -6.9, yaw: 2.6, label: 'ROOM 3 · NORTH WALL'},
    {x: 4.5, z: 1.4, yaw: 3.0, label: 'FLAT S2 · BY THE TABLE'},
  ],
  C: [
    {x: 6.6, z: -7.0, yaw: -2.2, label: 'ROOM 4 · BEHIND THE FIRE · NORTH WALL'},
    {x: 7.0, z: -4.4, yaw: 0.4, label: 'ROOM 4 · BEHIND THE FIRE · SOUTH-EAST'},
    {x: 8.2, z: -2.4, yaw: 3.0, label: 'CORRIDOR · EAST END, BEYOND THE FIRE'},
  ],
};
for (const z of Object.values(CAND)) for (const v of z) SPOTS.push([v.x, v.z]);


(function build() {
  const s = SITE;
  const b = s.bld;
  const W = s.wallH;
  const r = rng(23);
  // ---- fence round the yard
  B(aab(s.x0 - 0.25, s.x1 + 0.25, 0, W, s.z0 - 0.25, s.z0, 'wall', 'plaster'));
  B(aab(s.x0 - 0.25, s.x1 + 0.25, 0, W, s.z1, s.z1 + 0.25, 'wall', 'plaster'));
  B(aab(s.x0 - 0.25, s.x0, 0, W, s.z0, s.z1, 'wall', 'plaster'));
  B(aab(s.x1, s.x1 + 0.25, 0, W, s.z0, s.z1, 'wall', 'plaster'));

  // ---- the building shell: north, south (main door), west, east
  hwall(b.x0 - 0.2, b.x1 + 0.2, b.z0 - 0.1, []);
  hwall(b.x0 - 0.2, b.x1 + 0.2, b.z1 + 0.1, [[s.mainDoor.x0, s.mainDoor.x1]]);
  vwall(b.z0 - 0.2, b.z1 + 0.2, b.x0 - 0.1, []);
  vwall(b.z0 - 0.2, b.z1 + 0.2, b.x1 + 0.1, []);
  // ---- rooms 1-4 along the north side, the corridor, two flats south of it, the hall between them
  hwall(b.x0, b.x1, -3.4, ROOM_DOORS.map((c) => [c - 0.55, c + 0.55]));
  vwall(b.z0, -3.4, -4.5, []);
  vwall(b.z0, -3.4, 0, SOFT);
  vwall(b.z0, -3.4, 4.5, SOFT); // R3 - R4: the bypass round the fire
  hwall(b.x0, -2, -1.4, []);
  hwall(2, b.x1, -1.4, []);
  vwall(-1.4, b.z1, -2, [[0.4, 1.5]]);
  vwall(-1.4, b.z1, 2, [[0.4, 1.5]]);

  // ---- corridor: a fallen beam resting on two lumps of rubble at the walls (underside 0.48 m → crouch)
  const bx = s.beam.x;
  B(aab(bx - 0.3, bx + 0.3, s.beam.under, s.beam.under + 0.22, -3.3, -1.5, 'slab', 'concrete'));
  B(aab(bx - 0.25, bx + 0.25, 0, s.beam.under, -3.3, -3.0, 'rubble', 'debris'));
  B(aab(bx - 0.25, bx + 0.25, 0, s.beam.under, -1.8, -1.5, 'rubble', 'debris'));
  // ---- the burning pile in the corridor (charred furniture + ceiling): solid, and the source of the fire
  B(obb([4.5, 0.25, -2.4], [0.85, 0.25, 0.5], [0, 0.15, 0], 'rubble', 'char'));
  B(obb([4.0, 0.48, -2.5], [0.4, 0.12, 0.35], [0.1, 0.5, 0.1], 'rubble', 'char'));
  B(obb([5.1, 0.42, -2.2], [0.35, 0.1, 0.3], [0, -0.4, 0.2], 'rubble', 'char'));

  // ---- furniture
  // R1: bed and wardrobe
  B(aab(-8.9, -7.0, 0, 0.45, -7.9, -6.8, 'furn', 'fabric'));
  B(aab(-5.4, -4.6, 0, 1.9, -7.9, -7.0, 'furn', 'wood'));
  // R2: table (drive under), low desk (crouch under)
  table(-3.2, -1.6, -6.2, -5.2, 0.74);
  table(-4.4, -3.5, -4.3, -3.75, 0.56);
  // R3: sofa, ceiling debris near the bypass door
  B(aab(0.3, 2.3, 0, 0.8, -7.9, -7.1, 'furn', 'fabric'));
  B(obb([3.0, 0.2, -4.0], [0.45, 0.2, 0.35], [0.1, 0.5, 0.05], 'rubble', 'debris'));
  // R4: bed, shelf
  B(aab(8.0, 8.9, 0, 0.45, -7.9, -5.5, 'furn', 'fabric'));
  B(aab(5.0, 5.8, 0, 1.8, -7.9, -7.6, 'furn', 'wood'));
  // S1: sofa, coffee table, TV unit
  B(aab(-8.9, -6.9, 0, 0.8, 0.0, 0.9, 'furn', 'fabric'));
  table(-6.0, -4.6, 0.5, 1.4, 0.72);
  B(aab(-8.9, -8.4, 0, 0.5, 1.8, 2.9, 'furn', 'wood'));
  // S2: kitchen counter along the south wall, dining table, fridge
  B(aab(2.4, 8.9, 0, 0.9, 2.3, 2.9, 'furn', 'wood'));
  table(5.5, 7.1, -0.2, 0.9, 0.74);
  B(aab(8.3, 8.9, 0, 1.8, -1.3, -0.7, 'furn', 'metal'));

  // ---- low roof / ceiling debris on the floor (the wheels avoid it, the planner may fly over a piece)
  const near = (x, z) => SPOTS.some(([vx, vz]) => Math.hypot(vx - x, vz - z) < 1.1);
  const door = (x, z) => ROOM_DOORS.some((c) => Math.abs(x - c) < 1.0 && z > -5.2 && z < -2.4) || ([0, 4.5].some((c) => Math.abs(x - c) < 1.4) && z > -7.0 && z < -4.7) || (Math.abs(x) < 3.2 && z > 1.2);
  for (let i = 0, n = 0; i < 200 && n < 16; i++) {
    const x = b.x0 + 0.8 + r() * (b.x1 - b.x0 - 1.6);
    const z = b.z0 + 0.8 + r() * (b.z1 - b.z0 - 1.6);
    if (near(x, z) || door(x, z) || (z > -3.7 && z < -1.1 && Math.abs(x - 4.5) < 2.5)) continue;
    // keep clear of walls, furniture and the doors
    if (BOXES.some((q) => x > q.min[0] - 0.55 && x < q.max[0] + 0.55 && z > q.min[2] - 0.55 && z < q.max[2] + 0.55)) continue;
    B(obb([x, 0.1, z], [0.2 + 0.2 * r(), 0.08 + 0.08 * r(), 0.15 + 0.2 * r()], [0.2 * (r() - 0.5), r() * 3, 0.2 * (r() - 0.5)], 'rubble', r() < 0.5 ? 'debris' : 'concrete'));
    n++;
  }

  // ---- yard: a burnt-out car, a rubble heap, a couple of scattered blocks
  B(aab(-6.9, -4.5, 0.12, 0.85, 4.9, 6.7, 'car', 'car'));
  B(obb([-5.55, 1.15, 5.8], [0.7, 0.3, 0.8], [0, 0, 0.08], 'car', 'carTop'));
  for (let i = 0; i < 8; i++) {
    const a = (i / 8) * Math.PI * 2;
    const rr = i === 0 ? 0 : 0.5 + 0.2 * r();
    B(obb([4.2 + rr * Math.cos(a), i === 0 ? 0.25 : 0.2, 5.2 + rr * Math.sin(a)], [0.4, i === 0 ? 0.25 : 0.2, 0.35], [0.1 * (r() - 0.5), r() * 3, 0.1 * (r() - 0.5)], 'rubble', 'debris'));
  }
  for (let i = 0; i < 22; i++) {
    const x = s.x0 + 1 + r() * (s.x1 - s.x0 - 2);
    const z = 3.8 + r() * 5;
    B(obb([x, 0.02, z], [0.1, 0.02, 0.05], [0, r() * 3, 0], 'deco', 'blocks'));
  }
})();

export const SOLIDS = BOXES.filter((b) => b.kind !== 'deco');

export function placeVictims(seed) {
  const r = rng(seed * 7919 + 13);
  const pick = (a) => a[Math.floor(r() * a.length) % a.length];
  const vs = [pick(CAND.A), pick(CAND.B), pick(CAND.C)];
  return vs.map((v, i) => ({
    id: `V${i + 1}`,
    ...v,
    yaw: v.yaw + (r() - 0.5) * 0.6,
    base: 0,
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
