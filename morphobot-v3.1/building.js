// v3.0 scenario: a five-storey residential block after an earthquake and a gas fire, in numbers.
// Every solid is an oriented box in BOXES. The same boxes are drawn (world.js), scanned by the LiDARs and stand
// under the wheels and feet (terrain.js), so the picture, the sensor readings and the contacts cannot disagree.
// x = along the route (robot drives +x), y = up, z = across (+z = camera side, wall cut away). Metres. No three.js.
//
//   floor 0  door → fallen beam (crouch) → V1 sitting against the heap; stairwell behind the far wall is collapsed
//   floor 1  sealed: the floor above has pancaked onto it (window blocked 0.7 m behind the glass line)
//   floor 2  window (the way in from outside) → block field (crawl) → hole A → hole B → fallen wall (wheelie) → V2
//   floor 3  fire corridor (x 0.5..3.5) → landing from hole B → closet door (0.55 m gap, crouch) → V3
//   floor 4  shell, seen from outside

export const FLOOR = {h: 3.0, slab: 0.2, clear: 2.8};

// the in-path pieces of the block field: a fallen partition wall, 10 cm hollow blocks lying flat in rows across the
// route (both wheel tracks), with narrow cracks a 20 cm tyre bridges
const PIECES = [
  {x: -3.1, d: 0.2, h: 0.1, zh: 0.3, yaw: 2, roll: 1.5},
  {x: -2.875, d: 0.19, h: 0.105, zh: 0.28, yaw: -2, roll: -1.5},
  {x: -2.655, d: 0.2, h: 0.096, zh: 0.29, yaw: 1.5, roll: 1},
  {x: -2.43, d: 0.2, h: 0.102, zh: 0.27, yaw: -1.5, roll: -1},
];

const HOLE_A = {x0: -1.9, x1: -0.3, z0: -0.7, z1: 0.7};
const HOLE_B = {x0: 3.9, x1: 5.3, z0: -0.7, z1: 0.7};

export const SCN = {
  name: 'EARTHQUAKE + GAS FIRE · 5-STOREY RESIDENTIAL BLOCK',
  start: -9.6,
  door: -7.5,
  end: 9.0,
  half: 1.3, // inside face of the walls
  beam: {x0: -5.6, x1: -5.0, under: 0.48},
  blocks: {x0: -3.2, x1: -2.33, hMin: 0.08, hMax: 0.12, zHalf: 0.22, y: 6.0},
  blockPieces: PIECES,
  holeA: HOLE_A,
  holeB: HOLE_B,
  opening: HOLE_A, // v2 name: the first ceiling opening
  wall: {x: 6.6, t: 0.2, h: 0.55, y: 6.0},
  sagOver: 0.45,
  victim: null, // set below (V1)
};

// storeys: floor k has its slab top at y = 3k
export const BUILD = {
  storeys: 5,
  floorY: [0, 3, 6, 9, 12],
  window: {z0: -0.75, z1: 0.75, sill: 0.9, top: 2.4}, // above each storey's floor, on the facade x = door
  closet: {floor: 3, doorX: 6.9, gapW: 1.4, gapH: 0.55, x0: 6.9, x1: 9.0},
  stairs: {floor: 0, x0: -4.8, x1: -3.2, z0: -4.3, z1: -1.5, collapsed: true},
  holes: {A: HOLE_A, B: HOLE_B, floor: 2},
  fireCorridor: {x0: 0.5, x1: 3.5},
};

export const VICTIMS = [
  {id: 'V1', floor: 0, base: 0, x: -1.5, z: 0.08, label: 'GROUND FLOOR · AGAINST THE HEAP'},
  {id: 'V2', floor: 2, base: 6, x: 7.7, z: 0.08, label: 'FLOOR 2 · BEHIND THE FALLEN WALL'},
  {id: 'V3', floor: 3, base: 9, x: 8.6, z: 0.1, label: 'FLOOR 3 · CLOSET ROOM · NEEDS OXYGEN'},
];
SCN.victim = VICTIMS[0];

// pass/fail numbers for the decision layer (heights relative to the floor the robot stands on)
export const RULES = {
  step: 0.05, // [A] tallest step the N20 wheel drive climbs
  crawlMax: 0.12, // tallest obstacle the creep gait steps over (≈ 13 cm foot lift)
  margin: 0.03, // [A] head-room margin
  look: 2.0, // m ahead of the front LiDAR the decision layer considers
  stopAt: 0.85, // halt distance (front LiDAR → obstacle) before transforming
  crawlAt: 0.4, // halt distance before crawling (the front tyre sits 0.215 m ahead of the LiDAR)
  scoutAt: 0.6, // halt distance before the wheelie (kneeling reach)
  alignMin: 0.55, // closest the LiDAR may get to the debris while aligning under the opening
  impGate: 0.85, // [R] MobileNetV2 impassable gate
  personGate: 0.8, // [A] person detector gate (FYP2 addition)
  flyOverClear: 0.8, // [A] clearance above an obstacle needed to fly over it
  openMargin: 0.2, // [A] margin each end of the flight footprint inside an opening
  flatRun: 0.6, // flat ground needed past the front tyres to leave the crawl
};
// flight footprint (props): measured from the posed robot, asserted in tools/check-place.mjs
export const FOOTPRINT = {len: 0.79, wid: 1.03};

// ---------------------------------------------------------------- oriented boxes
const rotXYZ = (rx, ry, rz) => {
  // three.js Euler 'XYZ': R = Rx * Ry * Rz. Stored column-major: R[0..2] = local x axis in world, etc.
  const [a, b, c] = [Math.cos(rx), Math.cos(ry), Math.cos(rz)];
  const [d, e, f] = [Math.sin(rx), Math.sin(ry), Math.sin(rz)];
  // rows of Rx*Ry*Rz
  const m = [
    [b * c, -b * f, e],
    [a * f + d * e * c, a * c - d * e * f, -d * b],
    [d * f - a * e * c, d * c + a * e * f, a * b],
  ];
  return Float64Array.from([m[0][0], m[1][0], m[2][0], m[0][1], m[1][1], m[2][1], m[0][2], m[1][2], m[2][2]]);
};

export function obb(c, h, rot = [0, 0, 0], kind = 'rubble', mat = null) {
  const R = rotXYZ(...rot);
  const ext = [0, 1, 2].map((r) => Math.abs(R[r]) * h[0] + Math.abs(R[3 + r]) * h[1] + Math.abs(R[6 + r]) * h[2]);
  return {c, h, R, rot, kind, mat: mat ?? kind, min: c.map((v, i) => v - ext[i]), max: c.map((v, i) => v + ext[i])};
}
// axis-aligned box from extents
const aab = (x0, x1, y0, y1, z0, z1, kind, mat) => obb([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2], [(x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2], [0, 0, 0], kind, mat);
// a slab whose underside runs from (xa, ya) to (xb, yb) along x, thickness t, across z0..z1
const tilted = (xa, ya, xb, yb, t, z0, z1, kind, mat) => {
  const ang = Math.atan2(yb - ya, xb - xa);
  const len = Math.hypot(xb - xa, yb - ya);
  // centre of the slab: middle of the underside, moved t/2 along the slab normal (pointing up)
  const nx = -Math.sin(ang);
  const ny = Math.cos(ang);
  return obb([(xa + xb) / 2 + (nx * t) / 2, (ya + yb) / 2 + (ny * t) / 2, (z0 + z1) / 2], [len / 2, t / 2, (z1 - z0) / 2], [0, 0, ang], kind, mat);
};

const rng = (seed) => () => {
  seed |= 0;
  seed = (seed + 0x6d2b79f5) | 0;
  let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
  t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
  return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
};
export {rng};

export const BOXES = [];
const B = (b) => (BOXES.push(b), b);

// the victim as boxes for the sensors (torso, head, legs), sitting with the back to +x and the legs toward -x
function victimBoxes(v) {
  B(aab(v.x - 0.08, v.x + 0.16, v.base, v.base + 0.56, v.z - 0.2, v.z + 0.2, 'victim')); // torso
  B(aab(v.x - 0.02, v.x + 0.18, v.base + 0.56, v.base + 0.76, v.z - 0.09, v.z + 0.09, 'victim')); // head
  B(aab(v.x - 0.62, v.x - 0.08, v.base, v.base + 0.15, v.z - 0.2, v.z + 0.2, 'victim')); // legs
}
// slab chunk pinning the legs + what holds it up (picture and obstacle; low, beside the robot's path)
function pinChunk(v) {
  B(obb([v.x - 0.42, v.base + 0.19, v.z - 0.05], [0.16, 0.05, 0.3], [0.1, 0.2, 0.12], 'slab', 'concrete'));
  B(aab(v.x - 0.6, v.x - 0.3, v.base, v.base + 0.13, -SCN.half, -0.45, 'rubble', 'debris'));
}

{
  const {door, end, half} = SCN;
  const WT = 0.2; // wall thickness (block + plaster)
  const F = FLOOR;
  const Z0 = -half - WT;
  const Z1 = half + WT;
  const r = rng(5);
  const W = BUILD.window;
  const gapA = BUILD.stairs; // far-wall breach into the stairwell (floor 0)

  // ---- façade (x = door): doorway on floor 0, a window on each storey above
  B(aab(door - WT, door, 0, F.clear, Z0, -0.7, 'wall', 'plaster'));
  B(aab(door - WT, door, 0, 1.1, 0.7, Z1, 'wall', 'plaster')); // near side, broken low
  B(aab(door - WT, door, 2.2, F.clear, -0.7, 0.7, 'wall', 'plaster')); // lintel
  for (let k = 1; k <= 4; k++) {
    const y = k * F.h;
    const top = k === 4 ? y + F.clear * 0.8 : y + F.clear;
    B(aab(door - WT, door, y, top, Z0, W.z0, 'wall', 'plaster')); // far pier
    B(aab(door - WT, door, y, k === 4 ? y + 1.2 : top, W.z1, Z1, 'wall', 'plaster')); // near pier
    B(aab(door - WT, door, y, y + W.sill, W.z0, W.z1, 'wall', 'plaster')); // sill
    if (k < 4) B(aab(door - WT, door, y + W.top, top, W.z0, W.z1, 'wall', 'plaster')); // lintel
  }

  for (let k = 0; k <= 4; k++) {
    const y = k * F.h;
    // ---- far wall (ragged on the top storey; floor 0 has the breach into the stairwell)
    const segs = k === 0 ? [[door, gapA.x0], [gapA.x1, end]] : [[door, end]];
    for (const [sx0, sx1] of segs)
      for (let x = sx0; x < sx1 - 1e-6; x += 1.25) {
        const x1 = Math.min(sx1, x + 1.25);
        B(aab(x, x1, y, y + (k === 4 ? F.clear * (0.55 + 0.4 * r()) : F.clear), Z0, -half, 'wall', 'plaster'));
      }
    // ---- near wall: cut away, jagged remnants on each storey
    for (let x = door; x < end - 1e-6; x += 0.62) {
      const x1 = Math.min(end, x + 0.62);
      B(aab(x, x1, y, y + 0.05 + 0.2 * r(), half, half + WT, 'wall', 'blocks'));
    }
    // ---- RC columns 0.3 x 0.3 (near ones are broken stubs, far ones full height)
    for (const cx of [door + 0.15, -3.5, 0.5, 4.5, end - 0.15])
      for (const s of [-1, 1]) {
        const zc = s * (half - 0.15);
        B(aab(cx - 0.15, cx + 0.15, y, y + (s > 0 ? 0.12 + 0.2 * r() : k === 4 ? 1.9 : F.clear), zc - 0.15, zc + 0.15, 'column', 'concrete'));
      }
    // ---- slab above the storey (y + 2.8 .. y + 3.0), with the two openings on floor 2
    if (k === 2) {
      const a = HOLE_A;
      const b = HOLE_B;
      B(aab(door - WT, a.x0, y + F.clear, y + F.h, Z0, Z1, 'floor', 'tiles'));
      B(aab(a.x1, b.x0, y + F.clear, y + F.h, Z0, Z1, 'floor', 'tiles'));
      B(aab(b.x1, end, y + F.clear, y + F.h, Z0, Z1, 'floor', 'tiles'));
      for (const o of [a, b]) {
        B(aab(o.x0, o.x1, y + F.clear, y + F.h, Z0, o.z0, 'floor', 'tiles'));
        B(aab(o.x0, o.x1, y + F.clear, y + F.h, o.z1, Z1, 'floor', 'tiles'));
      }
    } else if (k === 4) {
      B(aab(door - WT, 2.4, y + F.clear, y + F.h, Z0, Z1, 'slab', 'concrete')); // roof, partly gone
      B(tilted(2.4, y + F.clear, 5.2, y + F.clear - 0.9, 0.2, Z0, Z1, 'slab', 'concrete'));
    } else {
      B(aab(door - WT, end, y + F.clear, y + F.h, Z0, Z1, 'floor', 'tiles'));
    }
    if (k === 0) B(aab(gapA.x0 - 0.1, gapA.x1 + 0.1, F.clear, F.h, Z0 - 3, Z0, 'floor', 'tiles')); // stairwell ceiling
  }

  // ======================================================== floor 0: beam, stairwell, V1
  const be = SCN.beam;
  const bx = (be.x0 + be.x1) / 2;
  B(obb([bx, be.under + 0.225, 0], [0.15, 0.225, half], [0.0174533, 0, 0], 'slab', 'concrete'));
  B(aab(be.x0, be.x1, 0, be.under - 0.02, -half, -0.78, 'rubble', 'debris'));
  B(aab(be.x0 + 0.05, be.x1 - 0.05, 0, be.under - 0.04, 0.82, half, 'rubble', 'debris'));
  B(obb([bx + 0.42, 0.42, -1.0], [0.42, 0.06, 0.28], [0, 0, -0.75], 'slab', 'concrete')); // fragment leaning from the beam
  // the stairwell behind the far wall: side walls, back wall, the flight pancaked into a heap (no way up)
  const st = BUILD.stairs;
  B(aab(st.x0 - 0.2, st.x0, 0, F.clear, st.z0, Z0, 'wall', 'plaster'));
  B(aab(st.x1, st.x1 + 0.2, 0, F.clear, st.z0, Z0, 'wall', 'plaster'));
  B(aab(st.x0 - 0.2, st.x1 + 0.2, 0, F.clear, st.z0 - 0.2, st.z0, 'wall', 'plaster'));
  B(aab(st.x0, st.x1, 0, 1.0, st.z0, Z0 - 0.15, 'rubble', 'debris'));
  B(aab(st.x0 + 0.1, st.x1 - 0.1, 1.0, 1.9, st.z0, Z0 - 0.7, 'rubble', 'debris'));
  B(tilted(st.x0 + 0.1, 1.9, st.x1 - 0.1, 2.5, 0.16, st.z0 + 0.1, Z0 - 1.0, 'slab', 'concrete')); // fallen stair flight
  const rs = rng(29);
  for (let i = 0; i < 9; i++) B(obb([st.x0 + 0.2 + rs() * (st.x1 - st.x0 - 0.4), 1.0 + rs() * 1.2, Z0 - 0.3 - rs() * 1.7], [0.1 + rs() * 0.12, 0.08 + rs() * 0.08, 0.1 + rs() * 0.15], [rs(), rs(), rs()], 'rubble', rs() < 0.5 ? 'blocks' : 'debris'));
  // debris heap from x -0.7 to the end: floor to ceiling, the slab it came from leaning on it
  const d = {x0: -1.0, x1: end};
  B(aab(d.x0 + 0.3, d.x1, 0, 1.0, -half, half, 'rubble', 'debris'));
  B(aab(d.x0 + 0.65, d.x1, 1.0, 2.0, -half, half, 'rubble', 'debris'));
  B(aab(d.x0 + 1.05, d.x1, 2.0, F.clear, -half, half, 'rubble', 'debris'));
  B(tilted(d.x0 + 0.18, 0, d.x0 + 1.05, F.clear - 0.02, 0.18, -0.95, 0.75, 'slab', 'concrete'));
  const rd = rng(23);
  const slabFaceX = (yy) => d.x0 + 0.01 + (yy / (F.clear - 0.02)) * 0.87;
  for (let i = 0; i < 24; i++) {
    const yy = 0.15 + rd() * 2.45;
    const z = -half + 0.2 + rd() * (2 * half - 0.4);
    const b = obb([0, yy, z], [0.1 + rd() * 0.16, 0.06 + rd() * 0.1, 0.1 + rd() * 0.22], [rd() * 0.6, rd() * 0.8, rd() * 0.7], 'rubble', rd() < 0.45 ? 'blocks' : 'debris');
    const xmin = Math.max(d.x0 + 0.02, slabFaceX(yy) - 0.12);
    B(obb([xmin - b.min[0], yy, z], b.h, b.rot, b.kind, b.mat));
  }
  // V1: sitting against a small heap in front of the big one, legs toward the door, pinned under a slab chunk
  const v1 = VICTIMS[0];
  B(aab(v1.x + 0.18, d.x0 + 0.3, 0, 0.75, -half, half, 'rubble', 'debris'));
  victimBoxes(v1);
  pinChunk(v1);

  // ======================================================== floor 1: pancaked (sealed)
  {
    const y = F.h;
    const rp = rng(31);
    B(aab(-6.7, end, y, y + 1.2, -half, half, 'rubble', 'debris'));
    B(aab(-6.5, end, y + 1.2, y + 2.3, -half, half, 'rubble', 'debris'));
    B(aab(-6.3, end, y + 2.3, y + F.clear, -half, half, 'rubble', 'debris'));
    for (let i = 0; i < 18; i++) {
      const xx = -6.9 + rp() * 0.5;
      const yy = y + 0.2 + rp() * 2.4;
      B(obb([xx, yy, -1.1 + rp() * 2.2], [0.1 + rp() * 0.14, 0.06 + rp() * 0.1, 0.1 + rp() * 0.2], [rp(), rp(), rp()], 'rubble', rp() < 0.5 ? 'blocks' : 'debris'));
    }
  }

  // ======================================================== floor 2: window, block field, holes, fallen wall, V2
  {
    const y = 2 * F.h;
    for (const p of PIECES) B(obb([p.x, y + p.h / 2, 0], [p.d / 2, p.h / 2, p.zh], [(p.roll * Math.PI) / 180, (p.yaw * Math.PI) / 180, 0], 'rubble', 'blocks'));
    const rc = rng(17);
    for (let i = 0; i < 14; i++) {
      const s = rc() < 0.5 ? -1 : 1;
      const x = SCN.blocks.x0 - 0.3 + rc() * 1.5;
      const hh = 0.03 + 0.05 * rc();
      B(obb([x, y + hh, s * (0.5 + 0.45 * rc())], [0.06 + 0.08 * rc(), hh, 0.04 + 0.08 * rc()], [0, rc() * 3, 0.1 * (rc() - 0.5)], 'rubble', rc() < 0.5 ? 'blocks' : 'debris'));
    }
    // the fallen block wall (0.55 m) and the slab hanging above it, held up by a broken column
    const w = SCN.wall;
    const wx = w.x + w.t / 2;
    B(aab(w.x, w.x + w.t, y, y + w.h, -half, half, 'wall', 'blocks'));
    const yUnder = y + w.h + SCN.sagOver; // 7.00 at the wall
    B(tilted(HOLE_B.x1, y + F.clear, wx, yUnder, 0.2, Z0, Z1, 'slab', 'concrete'));
    B(tilted(wx, yUnder, 8.1, yUnder - 0.15, 0.2, Z0, Z1, 'slab', 'concrete'));
    B(aab(7.1, 7.35, y, yUnder - 0.03, -half, -half + 0.3, 'column', 'concrete')); // broken column holding it
    B(aab(8.1, end, y, yUnder - 0.15, -half, half, 'rubble', 'debris')); // heap at the end
    const v2 = VICTIMS[1];
    victimBoxes(v2);
    pinChunk(v2);
  }

  // ======================================================== floor 3: fire corridor, closet, V3
  {
    const y = 3 * F.h;
    const fc = BUILD.fireCorridor;
    const rf = rng(43);
    // burnt furniture and a collapsed ceiling tile line along both walls of the fire corridor (outside the route)
    for (let i = 0; i < 9; i++) {
      const s = i % 2 ? -1 : 1;
      const xx = fc.x0 + 0.2 + (i / 8) * (fc.x1 - fc.x0 - 0.4);
      B(obb([xx, y + 0.18 + 0.1 * rf(), s * (0.95 + 0.15 * rf())], [0.2 + 0.15 * rf(), 0.15 + 0.1 * rf(), 0.12 + 0.1 * rf()], [rf() * 0.4, rf() * 3, rf() * 0.3], 'rubble', 'char'));
    }
    // closet: partition with the doorway; the lintel and wall above it have dropped to 0.55 m above the floor
    const c = BUILD.closet;
    const halfG = c.gapW / 2;
    B(aab(c.doorX, c.doorX + 0.2, y, y + F.clear, -half, -halfG, 'wall', 'plaster'));
    B(aab(c.doorX, c.doorX + 0.2, y, y + F.clear, halfG, half, 'wall', 'plaster'));
    B(aab(c.doorX, c.doorX + 0.2, y + c.gapH, y + F.clear, -halfG, halfG, 'wall', 'plaster')); // dropped lintel
    // the door leaf, off its hinges, lying against the near jamb outside (not in the way)
    B(obb([c.doorX - 0.25, y + 0.45, 1.05], [0.04, 0.9, 0.35], [0.2, 0.1, -0.55], 'slab', 'plaster'));
    const v3 = VICTIMS[2];
    victimBoxes(v3);
    B(aab(v3.x - 0.5, v3.x - 0.2, y, y + 0.12, 0.35, half, 'rubble', 'debris'));
  }

  // ---- street: kerb behind the start
  B(aab(-10.3, -10.1, 0, 0.12, -3, 3, 'rubble', 'concrete'));
}

// sample points on a victim's upper body (head, torso front, arms): the person detector's occlusion test
export function victimPts(v) {
  const pts = [];
  const wp = (x, y, z) => pts.push([v.x + x, v.base + y, v.z + z]);
  for (let i = 0; i < 6; i++) wp(0.12 + 0.04 * Math.cos((i / 6) * Math.PI * 2) - 0.05, 0.66 + 0.07 * Math.sin((i / 6) * Math.PI * 2), 0.06 * Math.cos(i));
  for (const y of [0.24, 0.32, 0.4, 0.48]) for (const z of [-0.1, 0, 0.1]) wp(-0.06 + y * 0.18, y, z);
  for (const [x, y, z] of [[0.05, 0.4, -0.2], [0.0, 0.28, -0.23], [-0.05, 0.42, 0.2], [-0.18, 0.36, 0.22], [-0.24, 0.33, 0.24], [-0.02, 0.56, 0]]) wp(x, y, z);
  return pts;
}
export const VICTIM_PTS = victimPts(VICTIMS[0]);

// test bay: a short strip of the same pieces for the manual crawl, starting at x0
export const testbayAt = (x0) => PIECES.map((p) => obb([p.x - SCN.blocks.x0 + x0, p.h / 2, 0], [p.d / 2, p.h / 2, p.zh], [(p.roll * Math.PI) / 180, (p.yaw * Math.PI) / 180, 0], 'rubble', 'blocks'));
export const TESTBAY = testbayAt(0.4);
