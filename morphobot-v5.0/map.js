// v5.0 map built only from the robot's own sensors (it does not read the scene): a STACK of v4.0 2.5-D maps, one per
// storey, each relative to that storey's floor.
//   top LiDAR   (horizontal plane, 360°)        → "something at my LiDAR height" (walls, tall things) + free space
//   front LiDAR (vertical plane, 360°)          → the height profile ahead: lowest and highest surface per cell,
//                                                 the ceiling above, the floor below, and holes in the slabs
//   camera      (what the person detector has looked at) → search coverage
// Every LiDAR point goes onto the storey it belongs to (by its height and which way its surface faces), so the robot
// on floor 1 that looks down a hole maps floor 0's floor, and the robot in the yard looking up maps the façade.
// Each 0.1 m cell is then classed for the planner exactly by the FYP decision rules (PROJECT_KNOWLEDGE §5):
//   step ≤ 0.05 m → FREE · gap ≥ 0.565 m → FREE · gap ≥ 0.473 m → CROUCH · obstacle ≤ flyMax → FLY · else WALL,
// plus v5.0: DROP = no floor on this storey (a hole in the slab, or open air outside the building above the yard).
import {SITE, STOREY} from './site.js';

export const RES = 0.1;
export const CLS = {UNKNOWN: 0, FREE: 1, CROUCH: 2, FLY: 3, WALL: 4, DROP: 5};
export const RULE = {
  step: 0.05, // [A] wheels roll over it
  gapDrive: 0.565, // drive height 0.535 + 3 cm
  gapCrouch: 0.473, // crouch height 0.443 + 3 cm
  flyMax: 1.6, // [A] v5.0: highest obstacle flown over under a 2.8 m ceiling (body 0.25 m + margins). v4.x: 2.0 m, no ceiling
  ceilZone: 2.6, // [A] returns this high above a storey's floor are its ceiling / slab, not an obstacle
};
export const COV = 0.5; // camera-coverage cell (m)
export const CAM_RANGE = 6.0; // [A] the person detector's useful range on this camera (box ≥ ~40 px)

export function createMap(site, storey = 0) {
  const x0 = site.x0 - 0.6;
  const z0 = site.z0 - 0.6;
  const nx = Math.ceil((site.x1 - site.x0 + 1.2) / RES);
  const nz = Math.ceil((site.z1 - site.z0 + 1.2) / RES);
  const n = nx * nz;
  const cx = Math.ceil((site.x1 - site.x0 + 1.2) / COV);
  const cz = Math.ceil((site.z1 - site.z0 + 1.2) / COV);
  const M = {
    storey,
    base: storey * STOREY.h,
    x0,
    z0,
    nx,
    nz,
    known: new Uint8Array(n), // 0 unknown, 1 swept by the top LiDAR, 2 profiled by the front LiDAR
    lo: new Float32Array(n).fill(99), // lowest obstacle surface the front LiDAR saw (above the floor)
    hi: new Float32Array(n).fill(-1), // highest
    tall: new Uint8Array(n), // top LiDAR return here
    tallY: new Float32Array(n).fill(-1), // highest top-LiDAR return here (above the floor)
    block: new Uint8Array(n), // marked impassable by a decision (camera refused, bumper, hot air, operator no-go)
    noFly: new Uint8Array(n), // around confirmed victims, where the props touched something, operator no-go
    noLand: new Uint8Array(n), // a landing scan found it not flat
    cls: new Uint8Array(n),
    body: new Uint8Array(n), // under the robot right now: physically free at drive height
    unkH: new Uint8Array(n), // WALL only because its height is unknown (seen by the top LiDAR alone)
    flrC: new Uint8Array(n), // floor returns on this storey (the slab is there)
    holeC: new Uint8Array(n), // beams that crossed this storey's slab level here without a return (the slab is NOT there)
    ceilC: new Uint8Array(n), // ceiling returns (the slab above is there)
    prior: new Uint8Array(n), // pre-mission outline [A]: 1 = open air outside the building (storeys ≥ 1), 2 = façade band
    heat: new Float32Array(n), // hot air the barometer felt here (the robot's track), 0..1, for the operators
    dirty: true,
    cx,
    cz,
    cam: new Uint8Array(cx * cz), // camera coverage: 1 = looked at by the detector
    camTop: new Float32Array(cx * cz).fill(-1), // highest standing surface in the coverage cell (from hi)
    version: 0,
  };
  // the operating area [A]: never leave the fenced yard, on any storey (one floor up there is no fence to see)
  for (let k = 0; k < nz; k++)
    for (let i = 0; i < nx; i++) {
      const x = x0 + (i + 0.5) * RES;
      const z = z0 + (k + 0.5) * RES;
      if (x < site.x0 + 0.1 || x > site.x1 - 0.1 || z < site.z0 + 0.1 || z > site.z1 - 0.1) M.noFly[k * nx + i] = M.block[k * nx + i] = 1;
    }
  // what the crew outside tells the robot [A]: the outline and storey count. Above the yard there is no floor.
  if (storey > 0) {
    const F = site.foot;
    for (let k = 0; k < nz; k++)
      for (let i = 0; i < nx; i++) {
        const x = x0 + (i + 0.5) * RES;
        const z = z0 + (k + 0.5) * RES;
        const out = x < F.x0 - 0.05 || x > F.x1 + 0.05 || z < F.z0 - 0.05 || z > F.z1 + 0.05;
        const band = !out && (x < F.x0 + 0.3 || x > F.x1 - 0.3 || z < F.z0 + 0.3 || z > F.z1 - 0.3);
        M.prior[k * nx + i] = out ? 1 : band ? 2 : 0;
      }
  }
  return M;
}

// the whole stack
export function createMulti(site) {
  const floors = [];
  for (let s = 0; s < STOREY.n; s++) floors.push(createMap(site, s));
  return {floors, n: STOREY.n, H: STOREY.h, version: () => floors.reduce((a, M) => a + M.version, 0)};
}

export const idx = (M, x, z) => {
  const i = Math.floor((x - M.x0) / RES);
  const k = Math.floor((z - M.z0) / RES);
  return i < 0 || k < 0 || i >= M.nx || k >= M.nz ? -1 : k * M.nx + i;
};
export const cellX = (M, i) => M.x0 + ((i % M.nx) + 0.5) * RES;
export const cellZ = (M, i) => M.z0 + (Math.floor(i / M.nx) + 0.5) * RES;
const sat = (a, i) => a[i] < 250 && a[i]++;

// which storey a LiDAR return belongs to: a down-facing surface (ceiling, slab underside) is the storey below it
export function storeyOfHit(y, ny) {
  const s = ny < -0.5 ? Math.floor((y - 0.05) / STOREY.h) : Math.floor((y + 0.05) / STOREY.h);
  return Math.max(0, Math.min(STOREY.n - 1, s));
}

function seeFree(M, x, z) {
  const i = idx(M, x, z);
  if (i >= 0 && !M.known[i]) {
    M.known[i] = 1;
    M.dirty = true;
  }
}
// cells along the ray from (ax, az) to (bx, bz), the last one excluded
function freeLine(M, ax, az, bx, bz) {
  const d = Math.hypot(bx - ax, bz - az);
  const n = Math.floor(d / (RES * 0.7));
  for (let k = 0; k < n; k++) seeFree(M, ax + ((bx - ax) * k) / n, az + ((bz - az) * k) / n);
}

// top LiDAR: hits = [{x, z, hit}] from origin (ox, oz), scan plane at absolute height planeY
export function addTop(MM, ox, oz, hits, planeY) {
  const s = Math.max(0, Math.min(MM.n - 1, Math.floor((planeY + 0.3) / MM.H)));
  addTopOn(MM.floors[s], ox, oz, hits, planeY - s * MM.H);
}
export function addTopOn(M, ox, oz, hits, y) {
  for (const h of hits) {
    freeLine(M, ox, oz, h.x, h.z);
    if (h.hit) {
      if (y >= RULE.ceilZone) continue;
      const i = idx(M, h.x, h.z);
      if (i >= 0) {
        if (!M.tall[i] || y > M.tallY[i] + 0.05) M.dirty = true;
        M.tall[i] = 1;
        M.tallY[i] = Math.max(M.tallY[i], y);
        if (!M.known[i]) M.known[i] = 1;
      }
    }
  }
}

// a front-LiDAR ray that passed through a cell at the top-LiDAR plane height (0.3-0.75 m) proves nothing is
// there at that height: clear a top-LiDAR mark (range noise smears a face into the empty cell in front of it)
function carve(M, ox, oz, oy, p) {
  const d = Math.hypot(p.x - ox, p.z - oz);
  const n = Math.floor((d - 0.07) / (RES * 0.5));
  for (let k = 1; k < n; k++) {
    const f = (k * RES * 0.5) / d;
    const h = oy + (p.y - oy) * f;
    if (h < 0.3 || h > 0.75) continue;
    const c = idx(M, ox + (p.x - ox) * f, oz + (p.z - oz) * f);
    if (c >= 0 && M.tall[c] && M.hi[c] < 0) {
      M.tall[c] = 0;
      M.tallY[c] = -1;
      M.dirty = true;
    }
  }
}

// the robot's own footprint (centre disc) is free space: it is standing there
export function markBody(M, x, z, r = 0.2) {
  const old = M.bodyList || [];
  for (const i of old) M.body[i] = 0;
  const now = [];
  for (let dz = -r; dz <= r + 1e-6; dz += RES)
    for (let dx = -r; dx <= r + 1e-6; dx += RES) {
      if (dx * dx + dz * dz > r * r) continue;
      const i = idx(M, x + dx, z + dz);
      if (i >= 0) {
        now.push(i);
        M.body[i] = 1;
        sat(M.flrC, i); // standing on it: the floor is there
      }
    }
  if (now.length !== old.length || now.some((v, k) => v !== old[k])) M.dirty = true;
  M.bodyList = now;
  for (const i of now) if (!M.known[i]) M.known[i] = 2;
}
export function clearBody(M) {
  for (const i of M.bodyList || []) M.body[i] = 0;
  if (M.bodyList?.length) M.dirty = true;
  M.bodyList = [];
}

// front LiDAR: {pts: [{x, y, z, ny, plane}], cross: [{j, x, z}]} in world coordinates, from origin o (world)
export function addFront(MM, o, scan) {
  const so = Math.max(0, Math.min(MM.n - 1, Math.floor((o[1] + 0.3) / MM.H)));
  for (const p of scan.pts) {
    const s = storeyOfHit(p.y, p.ny);
    const M = MM.floors[s];
    const rel = p.y - s * MM.H;
    const q = {x: p.x, z: p.z, y: rel, ground: p.plane || (p.ny > 0.7 && Math.abs(rel) <= 0.05 + 2.5 * 0.02), top: p.ny > 0.7};
    q.top = q.top && !q.ground;
    if (rel >= RULE.ceilZone) {
      const i = idx(M, p.x, p.z);
      if (i >= 0 && p.ny < -0.5) sat(M.ceilC, i);
      continue;
    }
    addPoint(M, o[0], o[2], s === so ? o[1] - s * MM.H : null, q);
  }
  for (const c of scan.cross) {
    const M = MM.floors[c.j];
    const i = idx(M, c.x, c.z);
    if (i < 0) continue;
    sat(M.holeC, i);
    if (M.holeC[i] === M.flrC[i] + 2) M.dirty = true;
    if (!M.known[i]) M.known[i] = 1;
  }
}

// single-storey version (the v4 call; also used by the tests): pts = [{x, y, z, ground, top}], y above the floor
export function addFrontOn(M, ox, oz, pts, oy = 0.45) {
  for (const p of pts) addPoint(M, ox, oz, oy, p);
}

// oy = LiDAR height above this storey's floor when the robot is ON this storey, else null (a return from another
// storey: mark its cell only, nothing along the way)
function addPoint(M, ox, oz, oy, p) {
  const i = idx(M, p.x, p.z);
  if (i < 0) return;
  if (oy != null && oy < 1) carve(M, ox, oz, oy, p);
  if (p.ground) {
    if (oy != null) freeLine(M, ox, oz, p.x, p.z);
    sat(M.flrC, i);
    if (M.known[i] < 2) {
      M.known[i] = 2;
      M.dirty = true;
    }
    return;
  }
  if (p.y <= RULE.step) {
    if (p.y > -0.1) sat(M.flrC, i);
    if (M.known[i] < 2) (M.known[i] = 2), (M.dirty = true);
    return;
  }
  if (p.y > M.hi[i] + 0.005) M.dirty = true;
  M.hi[i] = Math.max(M.hi[i], p.y);
  M.known[i] = 2;
  // a top surface seen from above says nothing about a gap under it: only side / underside returns set 'lo'
  if (p.top) return;
  const lo = p.y;
  if (lo < M.lo[i] - 0.005) M.dirty = true;
  // robust lowest surface: a first return sets it; later lower returns pull it down by half the difference
  M.lo[i] = M.lo[i] > 98 || lo < M.lo[i] - 0.06 ? lo : lo < M.lo[i] ? M.lo[i] + 0.5 * (lo - M.lo[i]) : M.lo[i];
}

// no floor on this storey here: open air outside the building, or more beams crossed the slab level than hit a floor
export const floorGone = (M, i) => M.storey > 0 && ((M.prior[i] === 1 && M.flrC[i] < 3) || (M.holeC[i] >= 2 && M.holeC[i] > M.flrC[i] + 1));

export function classify(M) {
  if (!M.dirty) return false;
  const {known, lo, hi, tall, tallY, block, cls, unkH} = M;
  for (let i = 0; i < cls.length; i++) {
    let c;
    unkH[i] = 0;
    if (block[i] && !M.body[i]) c = CLS.WALL;
    else if (floorGone(M, i) && !M.body[i]) c = CLS.DROP;
    else if (!known[i]) c = CLS.UNKNOWN;
    else if (hi[i] > RULE.step) {
      if (lo[i] > 98) c = Math.max(hi[i], tallY[i]) <= RULE.flyMax ? CLS.FLY : CLS.WALL; // only seen from above
      else if (lo[i] >= RULE.gapDrive) c = CLS.FREE;
      else if (lo[i] >= RULE.gapCrouch) c = CLS.CROUCH;
      else c = Math.max(hi[i], tallY[i]) <= RULE.flyMax ? CLS.FLY : CLS.WALL;
    } else if (tall[i]) {
      c = CLS.WALL; // seen only by the top LiDAR: height unknown, a wall to the wheels
      unkH[i] = tallY[i] <= 1.0 ? 1 : 0;
    } else c = CLS.FREE;
    if (M.body[i] && (c === CLS.WALL || c === CLS.FLY)) (c = CLS.FREE), (unkH[i] = 0);
    cls[i] = c;
  }
  // gap continuation: a top-LiDAR-only cell beside a measured crawl gap is that gap's face smeared by range noise
  for (let pass = 0; pass < 2; pass++) {
    const add = [];
    for (let i = 0; i < cls.length; i++) {
      if (!unkH[i] || cls[i] !== CLS.WALL) continue;
      const nx = M.nx;
      if (cls[i - 1] === CLS.CROUCH || cls[i + 1] === CLS.CROUCH || cls[i - nx] === CLS.CROUCH || cls[i + nx] === CLS.CROUCH) add.push(i);
    }
    for (const i of add) cls[i] = CLS.CROUCH;
  }
  // coverage cells: the highest STANDING surface measured inside (an overhang the camera sees under is not one)
  M.camTop.fill(-1);
  for (let i = 0; i < cls.length; i++) {
    if (hi[i] < 0 || lo[i] >= RULE.gapDrive) continue;
    const c = covIdx(M, cellX(M, i), cellZ(M, i));
    if (c >= 0 && hi[i] > M.camTop[c]) M.camTop[c] = hi[i];
  }
  M.dirty = false;
  M.version++;
  return true;
}
export const classifyAll = (MM) => MM.floors.map(classify).some(Boolean);

export const covIdx = (M, x, z) => {
  const i = Math.floor((x - M.x0) / COV);
  const k = Math.floor((z - M.z0) / COV);
  return i < 0 || k < 0 || i >= M.cx || k >= M.cz ? -1 : k * M.cx + i;
};
export const covX = (M, c) => M.x0 + ((c % M.cx) + 0.5) * COV;
export const covZ = (M, c) => M.z0 + (Math.floor(c / M.cx) + 0.5) * COV;

// does cell i hide what is behind it from a camera at height camY?
const blocksView = (M, i, camY) => (M.cls[i] === CLS.WALL && !(M.hi[i] > 0 && M.hi[i] < camY - 0.1)) || (M.hi[i] > camY + 0.05 && M.lo[i] < camY);

// is the view from (ox, oz) at height camY to the point blocked by a wall/tall obstacle? (2-D march on the map)
export function lineOfSight(M, ox, oz, camY, tx, tz) {
  const d = Math.hypot(tx - ox, tz - oz);
  const n = Math.ceil(d / RES);
  for (let k = 2; k < n - 2; k++) {
    const i = idx(M, ox + ((tx - ox) * k) / n, oz + ((tz - oz) * k) / n);
    if (i < 0) return false;
    if (blocksView(M, i, camY)) return false;
  }
  return true;
}

// mark what the camera has just looked at: rays across its horizontal field of view, up to CAM_RANGE.
// A surface counts as seen only from above it (a ground camera cannot see the top of a 1.6 m slab).
export function addCamera(M, ox, oz, camY, yaw, hfov, range = CAM_RANGE) {
  let fresh = 0;
  for (let a = -hfov / 2; a <= hfov / 2 + 1e-6; a += hfov / 24) {
    const dx = Math.cos(yaw + a);
    const dz = -Math.sin(yaw + a);
    for (let r = 0.6; r <= range; r += COV * 0.6) {
      const x = ox + dx * r;
      const z = oz + dz * r;
      const i = idx(M, x, z);
      if (i < 0) break;
      if (!M.known[i]) break; // not mapped yet: there may be a wall here, so nothing beyond counts as searched
      if (M.cls[i] === CLS.WALL && blocksView(M, i, camY)) break;
      if (M.cls[i] === CLS.DROP) continue; // nobody to find in mid-air
      const c = covIdx(M, x, z);
      const top = M.camTop[c];
      if (top > camY - 0.3 && top > 0.9) {
        if (M.hi[i] > camY) break; // its face blocks the view behind it
        continue; // seen edge-on, not its top
      }
      if (!M.cam[c]) {
        M.cam[c] = 1;
        fresh++;
      }
      if (M.hi[i] > camY + 0.05 && M.lo[i] < camY) break;
    }
  }
  return fresh;
}

// mark a disc (centre, radius) in a layer
export function markDisc(M, layer, x, z, r, v = 1) {
  for (let dz = -r; dz <= r; dz += RES)
    for (let dx = -r; dx <= r; dx += RES) {
      if (dx * dx + dz * dz > r * r) continue;
      const i = idx(M, x + dx, z + dz);
      if (i >= 0) M[layer][i] = v;
    }
  M.dirty = true;
}
export function markRect(M, layer, x0, z0, x1, z1, v = 1) {
  for (let z = Math.min(z0, z1); z <= Math.max(z0, z1); z += RES)
    for (let x = Math.min(x0, x1); x <= Math.max(x0, x1); x += RES) {
      const i = idx(M, x, z);
      if (i >= 0) M[layer][i] = v;
    }
  M.dirty = true;
}
export {SITE};
