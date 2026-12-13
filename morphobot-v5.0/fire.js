// v5.0 office fire on floor 2 of the block, and the smoke it makes. Not a flow simulation: smooth analytic fields
// that grow with time (same idea as v3.1 / v4.1 fire.js), now per storey:
//   floor 2  the fire's own storey: smoke thickest near the source, layer comes down from the ceiling; hot air
//   floor 3  smoke-logged: the smoke rose through the service shafts and the stair core [A] (delayed, more uniform)
//   floor 1  a little smoke near the collapsed bay (the hole up to floor 2)
//   floor 0  none
// Used for (a) the flame / smoke visuals, (b) what the robot's own sensors feel: camera haze, LiDAR dropout + range
// noise, hot air shifting the barometer, extra battery drain. The hardware has NO thermal camera (PROJECT_KNOWLEDGE §2):
// heat is INFERRED from the barometer / IMU reading. Every number here is [A].
import {SITE, STOREY, storeyOf} from './site.js';

export const CEIL = STOREY.clear; // ceiling above each storey's floor
export const FIRE = {x: -3.2, z: -2.8, storey: 2, y: 2 * STOREY.h, sigma: 1.4, flag: 0.35, flameR: 0.9};

const clamp01 = (x) => Math.min(1, Math.max(0, x));
const smooth = (x) => {
  const t = clamp01(x);
  return t * t * (3 - 2 * t);
};
const F = SITE.foot;
const inBuilding = (x, z) => x > F.x0 + 0.2 && x < F.x1 - 0.2 && z > F.z0 + 0.2 && z < F.z1 - 0.2;
// closed rooms on the office floors (doors kept shut-ish by debris): they get a fraction of the smoke
const inRoom = (x, z) => (x > 6 && z < -4.6) || (x < -5.6 && z < -4.6);
const hole2 = SITE.holes.find((h) => h.slab === 2);

// smoke density 0..1 at an absolute point
export function smokeDensity(x, y, z, T) {
  if (!inBuilding(x, z) || y < 0 || y > STOREY.n * STOREY.h) return 0;
  const s = storeyOf(y);
  const rel = y - s * STOREY.h;
  const comp = inRoom(x, z) ? 0.45 : 1;
  let horiz = 0;
  let growth = 0;
  let bottom = CEIL;
  if (s === FIRE.storey) {
    growth = 0.2 + 0.8 * smooth(T / 150);
    horiz = Math.exp(-Math.hypot(x - FIRE.x, z - FIRE.z) / 7) * comp;
    bottom = CEIL - 1.9 * smooth(T / 300);
  } else if (s === FIRE.storey + 1) {
    growth = 0.7 * smooth((T - 40) / 200);
    horiz = (0.55 + 0.45 * Math.exp(-Math.hypot(x - FIRE.x, z - FIRE.z) / 10)) * comp;
    bottom = CEIL - 2.1 * smooth((T - 40) / 300);
  } else if (s === FIRE.storey - 1 && hole2) {
    growth = 0.4 * smooth(T / 200);
    horiz = Math.exp(-Math.hypot(x - (hole2.x0 + hole2.x1) / 2, z - (hole2.z0 + hole2.z1) / 2) / 3);
    bottom = CEIL - 0.8;
  } else return 0;
  const vert = 0.2 + 0.8 * smooth((rel - (bottom - 1.0)) / 1.0);
  return clamp01(growth * horiz * vert * 1.15);
}

// hot air 0..1 at an absolute point (the fire's storey; a little on the floor above, through the slab)
export function heatAt(x, y, z, T) {
  if (!inBuilding(x, z)) return 0;
  const s = storeyOf(y);
  const rel = y - s * STOREY.h;
  const d = Math.hypot(x - FIRE.x, z - FIRE.z);
  const base = Math.exp(-(d * d) / (2 * FIRE.sigma * FIRE.sigma)) * (0.7 + 0.3 * smooth(T / 60)) * 1.05;
  const comp = inRoom(x, z) ? 0.35 : 1;
  const up = 0.85 + 0.3 * clamp01(Math.min(rel, CEIL) / CEIL); // hot air collects under the ceiling
  if (s === FIRE.storey) return clamp01(base * comp * up);
  if (s === FIRE.storey + 1) return clamp01(0.2 * base * comp);
  return 0;
}

export const camVisibility = (density) => 1 - 0.85 * clamp01(density);
export const lidarDrop = (density) => 0.01 + 0.55 * clamp01(density); // chance a beam gets no echo
export const lidarNoise = (density, r) => 0.08 * clamp01(density) * clamp01(r); // bounded: smoke never invents a wall
export const heatFlag = (heat) => heat >= FIRE.flag; // the flight controller's "fire" call, from the barometer reading
export const batteryHeatW = (heat) => 15 * clamp01(heat); // W: cooling losses and cell resistance
