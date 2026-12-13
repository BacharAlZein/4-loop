// v5.0 scenario: a burning FOUR-STOREY block (v3.0's multi-storey idea) in v4.1's full 3-D world. Ground floor = the
// v4.1 flats (without the fire); floors 1-3 = open-plan offices; a gas/office fire on floor 2; smoke rises to floor 3.
// Every solid is an oriented box: the same boxes are drawn (world3d.js), scanned by the LiDARs (sensors.js), stop the
// robot (collision check) and hold it up (slabs, groundAt).
//
//   x = east, z = south, y = up. Metres. Yard x -12..12, z -9..9 (fence 2.4 m). Building x -9.2..9.2, z -8.2..3.2.
//   Storey k: floor (slab top) at y = 3k, ceiling (slab underside) at 3k + 2.8. Roof slab 11.8..12.0.
//
//   floor 0  flats (v4.1 layout): main door, fallen beam in the corridor (crouch), rubble heap (fly-over or bypass)
//            · the slab above the HALL has punched through: a 2.6 m hole up to floor 1
//   floor 1  offices: hole down to the hall, a fallen slab piece under a second hole (up to floor 2),
//            blown-out balcony opening in the south façade (west)
//   floor 2  offices: FIRE (burning desk cluster, centre-west), hole down to floor 1, balcony opening (east)
//   floor 3  offices under the roof: smoke-logged, balcony opening (centre). Reached from outside only.
//
// The robot is told only what a fire crew knows from the street [A]: the building outline, 4 storeys, 3.0 m storey
// height. Not the openings, not the holes, not the rooms, not the victims: those it must find with its own sensors.
import {aab, D2R, inObb, obb, rayObb, rng} from './lib.js';

export const STOREY = {n: 4, h: 3.0, clear: 2.8, slab: 0.2};
export const storeyOf = (y) => Math.max(0, Math.min(STOREY.n - 1, Math.floor((y + 0.3) / STOREY.h)));

export const SITE = {
  name: 'BURNING 4-STOREY BLOCK · FLATS + OFFICES · FIRE ON FLOOR 2 · 24 × 18 m',
  x0: -12,
  x1: 12,
  z0: -9,
  z1: 9,
  start: {x: -10.2, z: 7.4, yaw: 0},
  wallH: 2.4, // the fence
  bld: {x0: -9, x1: 9, z0: -8, z1: 3, h: STOREY.clear, t: 0.2},
  // the outline the robot is given before the mission [A] (outer faces of the walls)
  foot: {x0: -9.2, x1: 9.2, z0: -8.2, z1: 3.2},
  mainDoor: {x0: -1.1, x1: 1.1},
  beam: {x: -5.2, under: 0.48},
  heap: {x: 4.5, z: -2.4, h: 0.55},
  // ground truth, never read by the robot: holes in the slabs (slab j = floor of storey j) and façade openings
  holes: [
    {slab: 1, x0: -1.3, x1: 1.3, z0: -0.9, z1: 1.7, label: 'HALL CEILING · PUNCHED THROUGH'},
    {slab: 2, x0: 1.6, x1: 4.2, z0: -6.4, z1: -3.8, label: 'FLOOR 2 SLAB · COLLAPSED BAY'},
  ],
  openings: [
    {storey: 1, x0: -6.6, x1: -4.2, top: 2.3},
    {storey: 2, x0: 4.2, x1: 6.6, top: 2.3},
    {storey: 3, x0: -1.2, x1: 1.2, top: 2.3},
  ],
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
let ST = 0; // storey every new box belongs to (for the cut-away view)
const B = (b) => ((b.st = ST), BOXES.push(b), b);

// wall along x at z = zc from x0..x1 on storey base y, gaps = [[a, b, top], …] (doors 2.1 m, balcony openings 2.3 m)
function hwall(y, x0, x1, zc, gaps = [], t = 0.2, h = STOREY.clear) {
  let a = x0;
  for (const [d0, d1, top = 2.1] of gaps.slice().sort((p, q) => p[0] - q[0])) {
    if (d0 > a) B(aab(a, d0, y, y + h, zc - t / 2, zc + t / 2, 'wall', 'plaster'));
    B(aab(d0, d1, y + top, y + h, zc - t / 2, zc + t / 2, 'wall', 'plaster'));
    a = d1;
  }
  if (a < x1) B(aab(a, x1, y, y + h, zc - t / 2, zc + t / 2, 'wall', 'plaster'));
}
function vwall(y, z0, z1, xc, gaps = [], t = 0.2, h = STOREY.clear) {
  let a = z0;
  for (const [d0, d1, top = 2.1] of gaps.slice().sort((p, q) => p[0] - q[0])) {
    if (d0 > a) B(aab(xc - t / 2, xc + t / 2, y, y + h, a, d0, 'wall', 'plaster'));
    B(aab(xc - t / 2, xc + t / 2, y + top, y + h, d0, d1, 'wall', 'plaster'));
    a = d1;
  }
  if (a < z1) B(aab(xc - t / 2, xc + t / 2, y, y + h, a, z1, 'wall', 'plaster'));
}
// a table: top on four thin legs (drive under a 0.74 m desk; a 0.56 m desk needs a crouch)
function table(y, x0, x1, z0, z1, top, mat = 'wood') {
  B(aab(x0, x1, y + top - 0.06, y + top, z0, z1, 'furn', mat));
  for (const x of [x0, x1 - 0.06]) for (const z of [z0, z1 - 0.06]) B(aab(x, x + 0.06, y, y + top - 0.06, z, z + 0.06, 'furn', mat));
}
// a slab (y0..y1) over a rectangle with rectangular holes: split on the hole edges, merged along x
function slab(y0, y1, r, holes, kind = 'floor', mat = 'tiles') {
  const xs = [...new Set([r.x0, r.x1, ...holes.flatMap((h) => [h.x0, h.x1])])].sort((a, b) => a - b);
  const zs = [...new Set([r.z0, r.z1, ...holes.flatMap((h) => [h.z0, h.z1])])].sort((a, b) => a - b);
  const inHole = (x, z) => holes.some((h) => x > h.x0 && x < h.x1 && z > h.z0 && z < h.z1);
  for (let k = 0; k < zs.length - 1; k++) {
    let a = null;
    for (let i = 0; i < xs.length - 1; i++) {
      const solid = !inHole((xs[i] + xs[i + 1]) / 2, (zs[k] + zs[k + 1]) / 2);
      if (solid && a === null) a = xs[i];
      if ((!solid || i === xs.length - 2) && a !== null) {
        const b = solid ? xs[i + 1] : xs[i];
        B(aab(a, b, y0, y1, zs[k], zs[k + 1], kind, mat));
        a = null;
      }
    }
  }
}

// door centres of the four rooms on the ground-floor corridor
const ROOM_DOORS = [-6.75, -2.25, 2.25, 6.75];
const SOFT = [[-6.4, -5.3]]; // the room-to-room doors (z range)

// ------------------------------------------------------------ victims (seeded among candidate spots, one per storey)
export const CAND = [
  [
    {x: -8.0, z: -4.5, yaw: 0.6, label: 'FLOOR 0 · ROOM 1 · BY THE WEST WALL'},
    {x: -5.5, z: 2.2, yaw: 2.4, label: 'FLOOR 0 · FLAT S1 · BEHIND THE SOFA'},
    {x: -1.2, z: -7.0, yaw: -0.8, label: 'FLOOR 0 · ROOM 2 · NORTH-EAST CORNER'},
    {x: 6.6, z: -7.0, yaw: -2.2, label: 'FLOOR 0 · ROOM 4 · NORTH WALL'},
    {x: 4.5, z: 1.4, yaw: 3.0, label: 'FLOOR 0 · FLAT S2 · BY THE TABLE'},
  ],
  [
    {x: -8.2, z: -3.4, yaw: 0.2, label: 'FLOOR 1 · OFFICE · WEST WALL'},
    {x: 7.6, z: -6.9, yaw: -2.0, label: 'FLOOR 1 · STORE ROOM'},
    {x: -1.0, z: -7.5, yaw: -1.2, label: 'FLOOR 1 · OFFICE · NORTH WALL'},
    {x: 8.2, z: 1.8, yaw: 2.6, label: 'FLOOR 1 · OFFICE · SOUTH-EAST CORNER'},
  ],
  [
    {x: -7.6, z: -7.0, yaw: 0.5, label: 'FLOOR 2 · MEETING ROOM · NEAR THE FIRE'},
    {x: 7.6, z: -6.9, yaw: -2.0, label: 'FLOOR 2 · STORE ROOM'},
    {x: 8.2, z: 1.8, yaw: 2.6, label: 'FLOOR 2 · OFFICE · SOUTH-EAST CORNER'},
    {x: -8.3, z: 1.6, yaw: 0.8, label: 'FLOOR 2 · OFFICE · SOUTH-WEST CORNER'},
  ],
  [
    {x: -8.2, z: -3.4, yaw: 0.2, label: 'FLOOR 3 · OFFICE · WEST WALL'},
    {x: 7.6, z: -6.9, yaw: -2.0, label: 'FLOOR 3 · STORE ROOM'},
    {x: 5.0, z: 1.8, yaw: 2.8, label: 'FLOOR 3 · OFFICE · SOUTH WALL'},
    {x: -7.6, z: -7.0, yaw: 0.5, label: 'FLOOR 3 · MEETING ROOM'},
  ],
];
const SPOTS = CAND.flatMap((c, k) => c.map((v) => [v.x, v.z, k]));

// ------------------------------------------------------------ the building
(function build() {
  const s = SITE;
  const b = s.bld;
  const H = STOREY.h;
  const r = rng(23);
  const F = s.foot;
  // ---- fence round the yard
  ST = 0;
  B(aab(s.x0 - 0.25, s.x1 + 0.25, 0, s.wallH, s.z0 - 0.25, s.z0, 'wall', 'plaster'));
  B(aab(s.x0 - 0.25, s.x1 + 0.25, 0, s.wallH, s.z1, s.z1 + 0.25, 'wall', 'plaster'));
  B(aab(s.x0 - 0.25, s.x0, 0, s.wallH, s.z0, s.z1, 'wall', 'plaster'));
  B(aab(s.x1, s.x1 + 0.25, 0, s.wallH, s.z0, s.z1, 'wall', 'plaster'));

  for (let k = 0; k < STOREY.n; k++) {
    ST = k;
    const y = k * H;
    // ---- slab under this storey (k ≥ 1), with its holes
    if (k > 0) slab(y - STOREY.slab, y, F, s.holes.filter((h) => h.slab === k));
    // ---- the shell: north, south (main door / balcony opening), west, east
    const south = k === 0 ? [[s.mainDoor.x0, s.mainDoor.x1, 2.1]] : s.openings.filter((o) => o.storey === k).map((o) => [o.x0, o.x1, o.top]);
    hwall(y, F.x0, F.x1, b.z0 - 0.1, []);
    hwall(y, F.x0, F.x1, b.z1 + 0.1, south);
    vwall(y, F.z0, F.z1, b.x0 - 0.1, []);
    vwall(y, F.z0, F.z1, b.x1 + 0.1, []);
    if (k === 0) ground(y, r);
    else offices(k, y, r);
  }
  // ---- roof slab + parapet (hidden in the cut-away view)
  ST = STOREY.n;
  const yR = STOREY.n * H;
  B(aab(F.x0, F.x1, yR - STOREY.slab, yR, F.z0, F.z1, 'floor', 'concrete'));
  B(aab(F.x0, F.x1, yR, yR + 0.6, F.z0, F.z0 + 0.2, 'wall', 'plaster'));
  B(aab(F.x0, F.x1, yR, yR + 0.6, F.z1 - 0.2, F.z1, 'wall', 'plaster'));

  // ---- yard: a burnt-out car, a rubble heap, a couple of scattered blocks
  ST = 0;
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

// ground floor: the v4.1 flats, the burning pile replaced by a cold rubble heap
function ground(y, r) {
  const s = SITE;
  const b = s.bld;
  hwall(y, b.x0, b.x1, -3.4, ROOM_DOORS.map((c) => [c - 0.55, c + 0.55]));
  vwall(y, b.z0, -3.4, -4.5, []);
  vwall(y, b.z0, -3.4, 0, SOFT);
  vwall(y, b.z0, -3.4, 4.5, SOFT); // R3 - R4: the bypass round the heap
  hwall(y, b.x0, -2, -1.4, []);
  hwall(y, 2, b.x1, -1.4, []);
  // hall ↔ flats: door frames blown out to 1.4 m (v4.1: 1.1 m)
  vwall(y, -1.4, b.z1, -2, [[0.25, 1.65]]);
  vwall(y, -1.4, b.z1, 2, [[0.25, 1.65]]);
  // corridor: a fallen beam resting on two lumps of rubble at the walls (underside 0.48 m → crouch)
  const bx = s.beam.x;
  B(aab(bx - 0.3, bx + 0.3, s.beam.under, s.beam.under + 0.22, -3.3, -1.5, 'slab', 'concrete'));
  B(aab(bx - 0.25, bx + 0.25, 0, s.beam.under, -3.3, -3.0, 'rubble', 'debris'));
  B(aab(bx - 0.25, bx + 0.25, 0, s.beam.under, -1.8, -1.5, 'rubble', 'debris'));
  // corridor: a 0.55 m heap of ceiling rubble wall to wall between the R3 and R4 doors (fly over it, or go round)
  B(obb([s.heap.x, 0.275, -2.4], [0.7, 0.275, 0.92], [0, 0.05, 0], 'rubble', 'debris'));
  B(obb([s.heap.x - 0.35, 0.5, -2.6], [0.35, 0.1, 0.3], [0.1, 0.5, 0.1], 'rubble', 'concrete'));
  // furniture: R1 bed + wardrobe, R2 table + low desk, R3 sofa, R4 bed + shelf, S1 sofa/table/TV, S2 kitchen
  B(aab(-8.9, -7.0, 0, 0.45, -7.9, -6.8, 'furn', 'fabric'));
  B(aab(-5.4, -4.6, 0, 1.9, -7.9, -7.0, 'furn', 'wood'));
  table(y, -3.2, -1.6, -6.2, -5.2, 0.74);
  table(y, -4.4, -3.5, -4.3, -3.75, 0.56);
  B(aab(0.3, 2.3, 0, 0.8, -7.9, -7.1, 'furn', 'fabric'));
  B(obb([3.0, 0.2, -4.0], [0.45, 0.2, 0.35], [0.1, 0.5, 0.05], 'rubble', 'debris'));
  B(aab(8.0, 8.9, 0, 0.45, -7.9, -5.5, 'furn', 'fabric'));
  B(aab(5.0, 5.8, 0, 1.8, -7.9, -7.6, 'furn', 'wood'));
  B(aab(-8.9, -6.9, 0, 0.8, 0.0, 0.9, 'furn', 'fabric'));
  table(y, -6.0, -4.6, 0.5, 1.4, 0.72);
  B(aab(-8.9, -8.4, 0, 0.5, 1.8, 2.9, 'furn', 'wood'));
  B(aab(2.4, 8.9, 0, 0.9, 2.3, 2.9, 'furn', 'wood'));
  table(y, 5.5, 7.1, -0.2, 0.9, 0.74);
  B(aab(8.3, 8.9, 0, 1.8, -1.3, -0.7, 'furn', 'metal'));
  // the hall ceiling came down in pieces: small chunks in the hall corners (clear of the middle)
  for (const [x, z] of [[-1.6, -0.9], [1.5, 2.5], [-1.5, 2.6]]) B(obb([x, 0.09, z], [0.22, 0.09, 0.18], [0.1, r() * 3, 0.05], 'rubble', 'concrete'));
  scatter(0, y, r, 14);
}

// offices on storey k: columns, a store room (NE), a glass meeting room (NW), desks, cabinets, fallen ceiling
function offices(k, y, r) {
  const s = SITE;
  for (const [x, z] of [[-4.5, -5.2], [0, -5.2], [4.5, -5.2], [-4.5, -0.2], [4.5, -0.2]]) B(aab(x - 0.2, x + 0.2, y, y + STOREY.clear, z - 0.2, z + 0.2, 'wall', 'concrete'));
  // store room x 6..9, z -8..-4.6: door in its south wall
  vwall(y, -8, -4.6, 6.0, []);
  hwall(y, 6.0, 9.0, -4.6, [[7.0, 8.1]]);
  B(aab(8.5, 8.95, y, y + 1.9, -7.95, -5.0, 'furn', 'metal'));
  // meeting room x -9..-5.6, z -8..-4.6: door in its east wall
  vwall(y, -8, -4.6, -5.6, [[-6.6, -5.5]]);
  hwall(y, -9.0, -5.6, -4.6, []);
  table(y, -8.4, -6.6, -6.8, -5.8, 0.74);
  // desks (drive under at 0.74 m), low cabinets (fly-over), per storey a little different
  const desks = [
    [-3.6, -2.0, -7.6, -6.4],
    [-7.8, -6.2, -2.9, -1.7],
    [5.2, 6.8, -2.9, -1.7],
    [-3.4, -1.8, 1.2, 2.4],
    [2.4, 4.0, 1.2, 2.4],
  ];
  desks.forEach((d, i) => {
    if ((i + k) % 4 === 3) return;
    table(y, d[0], d[1], d[2], d[3], 0.74);
  });
  B(aab(-2.2, -1.0, y, y + 0.9, -3.6, -3.2, 'furn', 'metal'));
  B(aab(1.0 + 0.4 * k, 2.2 + 0.4 * k, y, y + 0.9, -2.4, -2.0, 'furn', 'metal'));
  // floor 1: the piece of the floor-2 slab that fell through, lying tilted under its hole
  if (k === 1) {
    const h = s.holes[1];
    B(obb([(h.x0 + h.x1) / 2, y + 0.22, (h.z0 + h.z1) / 2], [1.0, 0.1, 0.95], [0.18, 0.3, -0.12], 'slab', 'concrete'));
    B(obb([h.x0 + 0.3, y + 0.15, h.z1 - 0.2], [0.3, 0.15, 0.25], [0.2, 1.1, 0.1], 'rubble', 'debris'));
  }
  // floor 2: the burning desk cluster (charred, solid: the source of the fire)
  if (k === 2) {
    B(obb([-3.2, y + 0.4, -2.8], [0.8, 0.4, 0.6], [0, 0.2, 0], 'rubble', 'char'));
    B(obb([-2.6, y + 0.62, -3.1], [0.35, 0.1, 0.3], [0.2, 0.6, 0.1], 'rubble', 'char'));
  }
  // floor 3: ceiling tiles and a fallen light rail
  if (k === 3) B(obb([2.0, y + 0.12, -1.0], [1.1, 0.06, 0.12], [0, 0.7, 0], 'rubble', 'metal'));
  scatter(k, y, r, 8);
}

// small debris on the floor of storey k, kept clear of victims, doors, holes and furniture
function scatter(k, y, r, count) {
  const b = SITE.bld;
  const near = (x, z) => SPOTS.some(([vx, vz, vk]) => vk === k && Math.hypot(vx - x, vz - z) < 1.1);
  const doorZone = (x, z) =>
    k === 0
      ? ROOM_DOORS.some((c) => Math.abs(x - c) < 1.0 && z > -5.2 && z < -2.4) || ([0, 4.5].some((c) => Math.abs(x - c) < 1.4) && z > -7.0 && z < -4.7) || (Math.abs(x) < 3.2 && z > 1.2) || (z > -3.9 && z < -0.9) || (Math.abs(Math.abs(x) - 2) < 1.8 && z > -0.8 && z < 2.7)
      : (x > 6.5 && x < 8.6 && z > -5.4 && z < -3.6) || (x > -6.0 && x < -4.6 && z > -7.0 && z < -5.0) || SITE.openings.some((o) => o.storey === k && x > o.x0 - 1 && x < o.x1 + 1 && z > 0.6);
  const hole = (x, z) => SITE.holes.some((h) => (h.slab === k || h.slab === k + 1) && x > h.x0 - 0.8 && x < h.x1 + 0.8 && z > h.z0 - 0.8 && z < h.z1 + 0.8);
  for (let i = 0, n = 0; i < 300 && n < count; i++) {
    const x = b.x0 + 0.8 + r() * (b.x1 - b.x0 - 1.6);
    const z = b.z0 + 0.8 + r() * (b.z1 - b.z0 - 1.6);
    if (near(x, z) || doorZone(x, z) || hole(x, z)) continue;
    if (BOXES.some((q) => q.st === k && q.kind !== 'floor' && x > q.min[0] - 0.55 && x < q.max[0] + 0.55 && z > q.min[2] - 0.55 && z < q.max[2] + 0.55)) continue;
    B(obb([x, y + 0.1, z], [0.2 + 0.2 * r(), 0.08 + 0.08 * r(), 0.15 + 0.2 * r()], [0.2 * (r() - 0.5), r() * 3, 0.2 * (r() - 0.5)], 'rubble', r() < 0.5 ? 'debris' : 'concrete'));
    n++;
  }
}

export const SOLIDS = BOXES.filter((b) => b.kind !== 'deco');
const SLABS = BOXES.filter((b) => b.kind === 'floor');

export function placeVictims(seed) {
  const r = rng(seed * 7919 + 13);
  const pick = (a) => a[Math.floor(r() * a.length) % a.length];
  return CAND.map((c, k) => {
    const v = pick(c);
    return {id: `V${k + 1}`, ...v, yaw: v.yaw + (r() - 0.5) * 0.6, base: k * STOREY.h, storey: k};
  });
}

// body box of a sitting victim (for the LiDAR and the collision check) and points on the upper body
export function victimBox(v) {
  const ca = Math.cos(v.yaw);
  const sa = Math.sin(v.yaw);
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

// what holds the robot up at (x, z): the highest slab top at or below yFrom (+6 cm), else the ground (0)
export function groundAt(x, z, yFrom = 0) {
  let g = 0;
  for (const b of SLABS) {
    const top = b.max[1];
    if (top > yFrom + 0.06 || top <= g) continue;
    if (x >= b.min[0] && x <= b.max[0] && z >= b.min[2] && z <= b.max[2]) g = top;
  }
  return g;
}

// does a robot body of half length a, half width w at (x, z, yaw), occupying heights y0..y1, hit a solid?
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
  inflate: 0.42,
  bodyA: 0.42,
  bodyW: 0.2,
};
export {D2R};
