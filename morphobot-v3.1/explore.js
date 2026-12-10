// What the robot learns about the building, and how it goes into the route planner.
// It starts with the building file the fire brigade holds (the PLAN: where the stairwell, the windows and the closet
// are, every link marked "assumed") and corrects it with what its own sensors measure. Pure functions: the measurements
// come from LiDAR scans (perception.js), the results go into the planner (planner.js).
import {FOOTPRINT, RULES} from './building.js';
import {LIDAR_RANGE} from './perception.js';
const FLY_H = 0.976; // [m] flight pose bounding height (check-place)

export const NODE = {
  STREET: 'street', DOOR: 'door', HALL: 'hall', V1: 'v1', STAIRS: 'stairs',
  WIN1: 'win1', WIN2: 'win2', WIN3: 'win3',
  F2L: 'f2_land', HA: 'f2_holeA', HB: 'f2_holeB', V2: 'v2',
  F3A: 'f3_landA', F3B: 'f3_landB', CLOSET: 'closet', V3: 'v3',
};
const N = NODE;
const ASSUMED = 0.3; // hazard on a link nobody has checked yet (+3 s of cost)

// "door gap 0.90 m < footprint 1.03 m" (null when it fits)
export const fitReason = (width, what, need) => (width >= need ? null : `${what} ${width.toFixed(2)} m < footprint ${need.toFixed(2)} m`);

// ---------------------------------------------------------------- measurements
// the stairwell behind the far-wall breach: the top LiDAR's returns through the breach. Rubble right behind the far
// wall (within 1.5 m of it) = the flight has pancaked; the back wall 3 m away = an open stairwell.
export function stairsFilled(scn, st) {
  const T = scn.T;
  let n = 0;
  let near = 0;
  for (let i = 0; i < T.length / 4; i++) {
    if (!T[i * 4 + 3]) continue;
    const x = T[i * 4];
    const z = T[i * 4 + 2];
    if (x < st.x0 || x > st.x1 || z > -1.31) continue;
    n++;
    if (z > st.z0 + 1.5) near++;
  }
  return {collapsed: n >= 6 && near / n >= 0.7, hits: n};
}

// a window seen from outside: width (top LiDAR ring at the façade), height (front LiDAR: sill to lintel), depth (how far the
// front LiDAR sees straight in). The façade plane is x = door - 0.2 .. door.
export function windowFit(scn, door) {
  const inBand = (x) => x > door - 0.35 && x < door + 0.1;
  const T = scn.T;
  let zl = -Infinity;
  let zr = Infinity;
  for (let i = 0; i < T.length / 4; i++) {
    if (!T[i * 4 + 3] || !inBand(T[i * 4])) continue;
    const z = T[i * 4 + 2];
    if (z < -0.2) zl = Math.max(zl, z);
    else if (z > 0.2) zr = Math.min(zr, z);
  }
  const width = isFinite(zl) && isFinite(zr) ? zr - zl : 0;
  const F = scn.F;
  const mid = scn.front.y;
  let sill = -Infinity;
  let lintel = Infinity;
  for (let i = 0; i < F.length / 5; i++) {
    if (!F[i * 5 + 4] || !inBand(F[i * 5])) continue;
    const y = F[i * 5 + 1];
    if (y < mid) sill = Math.max(sill, y);
    else lintel = Math.min(lintel, y);
  }
  const height = isFinite(sill) && isFinite(lintel) ? lintel - sill : 0;
  const depth = F[4] ? Math.max(0, F[0] - door) : LIDAR_RANGE; // the ray straight ahead
  const needW = FOOTPRINT.wid + 2 * RULES.openMargin;
  const needH = FLY_H + 2 * RULES.openMargin * 0.5;
  const needD = FOOTPRINT.len + 1.5;
  let reason = null;
  if (depth < needD) reason = `debris ${depth.toFixed(2)} m behind window`;
  else reason = fitReason(width, 'window', needW) ?? (height < needH ? `window ${height.toFixed(2)} m tall < ${needH.toFixed(2)} m` : null);
  return {width, height, depth, fits: reason === null, reason};
}

// ---------------------------------------------------------------- the plan (building file) and what the robot learns
export function seedPlan(P) {
  const nodes = [
    [N.STREET, {floor: 0, x: -9.6, z: 0, kind: 'outside'}], [N.DOOR, {floor: 0, x: -7.5, z: 0, kind: 'door'}], [N.HALL, {floor: 0, x: -3, z: 0, kind: 'corridor'}],
    [N.STAIRS, {floor: 0, x: -4, z: -2.5, kind: 'stairs'}],
    [N.WIN1, {floor: 1, x: -7.5, z: 0, kind: 'window'}], [N.WIN2, {floor: 2, x: -7.5, z: 0, kind: 'window'}], [N.WIN3, {floor: 3, x: -7.5, z: 0, kind: 'window'}],
    [N.F2L, {floor: 2, x: -6.5, z: 0, kind: 'room'}], [N.HA, {floor: 2, x: -1.1, z: 0, kind: 'corridor'}], [N.HB, {floor: 2, x: 4.6, z: 0, kind: 'corridor'}],
    [N.F3A, {floor: 3, x: -1.1, z: 0, kind: 'corridor'}], [N.F3B, {floor: 3, x: 5.6, z: 0, kind: 'corridor'}], [N.CLOSET, {floor: 3, x: 7.6, z: 0, kind: 'room'}],
    [N.V3, {floor: 3, x: 8.6, z: 0.1, kind: 'victim'}],
  ];
  for (const [id, n] of nodes) P.addNode(id, n);
  const e = (id, a, b, len, mode, hazard = 0) => P.addEdge(id, a, b, {len, mode, hazard});
  e('e_door', N.STREET, N.DOOR, 2.1, 'drive');
  e('e_hall', N.DOOR, N.HALL, 4.5, 'drive');
  e('e_hall_stairs', N.HALL, N.STAIRS, 3, 'drive');
  e('e_stairs', N.STAIRS, N.F3A, 9, 'fly', ASSUMED); // up the stairwell shaft, floor 0 → 3
  e('e_win1', N.STREET, N.WIN1, 4, 'fly', ASSUMED);
  e('e_win2', N.STREET, N.WIN2, 7, 'fly', ASSUMED);
  e('e_win3', N.STREET, N.WIN3, 10, 'fly', ASSUMED);
  e('e_win2_in', N.WIN2, N.F2L, 1.5, 'fly');
  e('e_win3_in', N.WIN3, N.F3A, 2, 'fly');
  e('e_blocks', N.F2L, N.HA, 4, 'crawl');
  e('e_ha_hb', N.HA, N.HB, 6.5, 'drive');
  e('e_ha_up', N.HA, N.F3A, 3, 'fly', ASSUMED);
  e('e_hb_up', N.HB, N.F3B, 3, 'fly', ASSUMED);
  e('e_fire', N.F3A, N.CLOSET, 6.4, 'drive', 0.2); // the brigade's report: gas fire in the floor-3 corridor
  e('e_closet_b', N.F3B, N.CLOSET, 1.5, 'crouch');
  e('e_v3', N.CLOSET, N.V3, 1.7, 'drive');
}

export function learnStairs(P, {collapsed, hits}) {
  if (collapsed) P.block('e_stairs', 'stairs collapsed');
  else P.unblock('e_stairs');
  void hits;
}
export function learnWindow(P, k, fit) {
  const id = `e_win${k}`;
  const old = P.snapshot().edges.find((x) => x.id === id);
  if (!old) return;
  P.addEdge(id, old.a, old.b, {len: old.len, mode: old.mode, hazard: 0});
  if (fit.fits) P.unblock(id);
  else P.block(id, fit.reason);
}
export function learnHole(P, which, fit, smoke) {
  const id = `e_h${which.toLowerCase()}_up`;
  const old = P.snapshot().edges.find((x) => x.id === id);
  if (!old) return;
  P.addEdge(id, old.a, old.b, {len: old.len, mode: old.mode, hazard: 2 * smoke}); // smoke above = a hazard, not a wall
  if (fit.fits) P.unblock(id);
  else P.block(id, fit.reason ?? `hole ${which} too small`);
}
export function learnFire(P, {heat, dist}) {
  P.block('e_fire', `fire ${dist.toFixed(1)} m · heat ${heat.toFixed(2)}`);
}
