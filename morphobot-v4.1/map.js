// v4.0 2.5-D map built only from the robot's own sensors (it does not read the scene):
//   top LiDAR   (horizontal plane, 360°)        → "something at my LiDAR height" (walls, tall things) + free space
//   front LiDAR (vertical plane, ±70° fore)     → the height profile ahead: lowest and highest surface per cell,
//                                                 so a beam with a gap under it, a 0.6 m ridge and a 1.6 m slab differ
//   camera      (what the person detector has looked at) → search coverage
// Each 0.1 m cell is then classed for the planner exactly by the FYP decision rules (PROJECT_KNOWLEDGE §5):
//   step ≤ 0.05 m → FREE · gap ≥ 0.565 m → FREE · gap ≥ 0.473 m → CROUCH · obstacle ≤ 2.0 m → FLY · else WALL.
export const RES = 0.1;
export const CLS = {UNKNOWN: 0, FREE: 1, CROUCH: 2, FLY: 3, WALL: 4};
export const RULE = {
  step: 0.05, // [A] wheels roll over it
  gapDrive: 0.565, // drive height 0.535 + 3 cm
  gapCrouch: 0.473, // crouch height 0.443 + 3 cm
  flyMax: 2.0, // [A] highest obstacle the robot flies over (perimeter and house walls are 2.4-2.6 m: never)
};
export const COV = 0.5; // camera-coverage cell (m)
export const CAM_RANGE = 6.0; // [A] the person detector's useful range on this camera (box ≥ ~40 px)

export function createMap(site) {
  const x0 = site.x0 - 0.6;
  const z0 = site.z0 - 0.6;
  const nx = Math.ceil((site.x1 - site.x0 + 1.2) / RES);
  const nz = Math.ceil((site.z1 - site.z0 + 1.2) / RES);
  const n = nx * nz;
  const cx = Math.ceil((site.x1 - site.x0 + 1.2) / COV);
  const cz = Math.ceil((site.z1 - site.z0 + 1.2) / COV);
  return {
    x0,
    z0,
    nx,
    nz,
    known: new Uint8Array(n), // 0 unknown, 1 swept by the top LiDAR, 2 profiled by the front LiDAR
    lo: new Float32Array(n).fill(99), // lowest obstacle surface the front LiDAR saw (above the floor)
    hi: new Float32Array(n).fill(-1), // highest
    tall: new Uint8Array(n), // top LiDAR return here
    tallY: new Float32Array(n).fill(-1), // highest top-LiDAR return here (above the floor)
    block: new Uint8Array(n), // marked impassable by a decision (camera refused, bumper)
    noFly: new Uint8Array(n), // around confirmed victims, and where the props touched something
    noLand: new Uint8Array(n), // a landing scan found it not flat
    cls: new Uint8Array(n),
    body: new Uint8Array(n), // under the robot right now: physically free at drive height
    unkH: new Uint8Array(n), // WALL only because its height is unknown (seen by the top LiDAR alone)
    dirty: true,
    cx,
    cz,
    cam: new Uint8Array(cx * cz), // camera coverage: 1 = looked at by the detector
    camTop: new Float32Array(cx * cz).fill(-1), // highest surface in the coverage cell (from hi)
    version: 0,
  };
}

export const idx = (M, x, z) => {
  const i = Math.floor((x - M.x0) / RES);
  const k = Math.floor((z - M.z0) / RES);
  return i < 0 || k < 0 || i >= M.nx || k >= M.nz ? -1 : k * M.nx + i;
};
export const cellX = (M, i) => M.x0 + ((i % M.nx) + 0.5) * RES;
export const cellZ = (M, i) => M.z0 + (Math.floor(i / M.nx) + 0.5) * RES;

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

// top LiDAR: hits = [{x, z, hit:bool}] from origin (ox, oz), scan plane at height y above the floor
export function addTop(M, ox, oz, hits, y) {
  for (const h of hits) {
    freeLine(M, ox, oz, h.x, h.z);
    if (h.hit) {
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
      if (i >= 0) now.push(i), (M.body[i] = 1);
    }
  if (now.length !== old.length || now.some((v, k) => v !== old[k])) M.dirty = true;
  M.bodyList = now;
  if (M.known) for (const i of now) if (!M.known[i]) M.known[i] = 2;
}

// front LiDAR: points = [{x, y, z, ground:bool}] (y above the floor the robot stands on / took off from)
export function addFront(M, ox, oz, pts, oy = 0.45) {
  for (const p of pts) {
    const i = idx(M, p.x, p.z);
    if (i < 0) continue;
    if (oy < 1) carve(M, ox, oz, oy, p);
    if (p.ground) {
      freeLine(M, ox, oz, p.x, p.z);
      if (M.known[i] < 2) {
        M.known[i] = 2;
        M.dirty = true;
      }
      continue;
    }
    if (p.y <= RULE.step) {
      if (M.known[i] < 2) (M.known[i] = 2), (M.dirty = true);
      continue;
    }
    if (p.y > M.hi[i] + 0.005) M.dirty = true;
    M.hi[i] = Math.max(M.hi[i], p.y);
    M.known[i] = 2;
    // a top surface seen from above says nothing about a gap under it: only side / underside returns set 'lo'
    // (a cell seen only from above keeps lo = 99 and is classed by its height: solid)
    if (p.top) continue;
    const lo = p.y;
    if (lo < M.lo[i] - 0.005) M.dirty = true;
    // robust lowest surface: a first return sets it; later lower returns pull it down by half the difference
    // (a real low obstacle gets there in a few scans, one noisy return does not close a gap)
    M.lo[i] = M.lo[i] > 98 || lo < M.lo[i] - 0.06 ? lo : lo < M.lo[i] ? M.lo[i] + 0.5 * (lo - M.lo[i]) : M.lo[i];
  }
}

export function classify(M) {
  if (!M.dirty) return false;
  const {known, lo, hi, tall, tallY, block, cls, unkH} = M;
  for (let i = 0; i < cls.length; i++) {
    let c;
    unkH[i] = 0;
    if (block[i] && !M.body[i]) c = CLS.WALL;
    else if (!known[i]) c = CLS.UNKNOWN;
    else if (hi[i] > RULE.step) {
      if (lo[i] > 98) c = Math.max(hi[i], tallY[i]) <= RULE.flyMax ? CLS.FLY : CLS.WALL; // only seen from above
      else if (lo[i] >= RULE.gapDrive) c = CLS.FREE;
      else if (lo[i] >= RULE.gapCrouch) c = CLS.CROUCH;
      else c = Math.max(hi[i], tallY[i]) <= RULE.flyMax ? CLS.FLY : CLS.WALL;
    } else if (tall[i]) {
      c = CLS.WALL; // seen only by the top LiDAR: height unknown, a wall to the wheels
      // seen from the ground (plane ≈ 0.5 m): the air layer may plan over it and measures it when facing it.
      // Seen from the air: it reaches the flight level, so it is a wall to the air layer too.
      unkH[i] = tallY[i] <= 1.0 ? 1 : 0;
    }
    else c = CLS.FREE;
    if (M.body[i] && (c === CLS.WALL || c === CLS.FLY)) (c = CLS.FREE), (unkH[i] = 0);
    cls[i] = c;
  }
  // gap continuation: a top-LiDAR-only cell beside a measured crawl gap is that gap's face smeared by range noise
  // (the top plane at ~0.5 m hits the beam, not what is under it). Two cells deep; the front LiDAR re-measures it
  // as the robot approaches, and the bumper backs it up.
  for (let pass = 0; pass < 2; pass++) {
    const add = [];
    for (let i = 0; i < cls.length; i++) {
      if (!unkH[i] || cls[i] !== CLS.WALL) continue;
      const nx = M.nx;
      if (cls[i - 1] === CLS.CROUCH || cls[i + 1] === CLS.CROUCH || cls[i - nx] === CLS.CROUCH || cls[i + nx] === CLS.CROUCH) add.push(i);
    }
    for (const i of add) cls[i] = CLS.CROUCH;
  }
  // coverage cells: the highest surface measured inside
  M.camTop.fill(-1);
  for (let i = 0; i < cls.length; i++) {
    if (hi[i] < 0) continue;
    const c = covIdx(M, cellX(M, i), cellZ(M, i));
    if (c >= 0 && hi[i] > M.camTop[c]) M.camTop[c] = hi[i];
  }
  M.dirty = false;
  M.version++;
  return true;
}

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
export function markDisc(M, layer, x, z, r) {
  for (let dz = -r; dz <= r; dz += RES)
    for (let dx = -r; dx <= r; dx += RES) {
      if (dx * dx + dz * dz > r * r) continue;
      const i = idx(M, x + dx, z + dz);
      if (i >= 0) M[layer][i] = 1;
    }
  M.dirty = true;
}
