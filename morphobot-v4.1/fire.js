// v4.1 gas fire in the corridor of a burning apartment building, and the smoke it makes. Not a flow simulation:
// smooth analytic fields that grow with time (same idea as v3.1 fire.js), used for
//   (a) the flame / smoke visuals,
//   (b) what the robot's own sensors feel: camera haze, LiDAR dropout + range noise, hot air shifting the
//       barometer, extra battery drain.
// The hardware has NO thermal camera (PROJECT_KNOWLEDGE §2): heat is INFERRED from the barometer / IMU reading, so
// the robot only learns where the fire is by driving up to the edge of the hot air (mission.js: heat flag).
export const CEIL = 2.8;
// source in the corridor between the doors of rooms 3 and 4; flames fill the burning pile (site.js 'pile')
export const FIRE = {x: 4.5, z: -2.4, sigma: 1.4, flag: 0.35, flameR: 0.9};
// compartments: the corridor (z -3.4..-1.4) is the fire's own; rooms behind walls get a fraction through the doors
const CORR = {z0: -3.4, z1: -1.4};

const clamp01 = (x) => Math.min(1, Math.max(0, x));
const smooth = (x) => {
  const t = clamp01(x);
  return t * t * (3 - 2 * t);
};
const inBuilding = (x, z) => x > -9 && x < 9 && z > -8 && z < 3;
const inCorridor = (z) => z >= CORR.z0 && z <= CORR.z1;

// smoke density 0..1: grows over 2.5 minutes, thickest near the source and under the ceiling; the smoke layer
// comes down (its bottom edge falls from the ceiling to 0.9 m over 5 minutes), so flying in it is the worst place.
export function smokeDensity(x, y, z, T) {
  if (!inBuilding(x, z) || y > CEIL + 0.2) return 0;
  const growth = 0.2 + 0.8 * smooth(T / 150);
  const d = Math.hypot(x - FIRE.x, z - FIRE.z);
  const comp = inCorridor(z) ? 1 : 0.45; // rooms get it through the doors
  const horiz = Math.exp(-d / 6) * comp;
  const bottom = CEIL - 1.9 * smooth(T / 300);
  const vert = 0.2 + 0.8 * smooth((y - (bottom - 1.0)) / 1.0);
  return clamp01(growth * horiz * vert * 1.15);
}

// hot air 0..1 at the height of the robot (walls shield the rooms)
export function heatAt(x, y, z, T) {
  if (!inBuilding(x, z)) return 0;
  const d = Math.hypot(x - FIRE.x, z - FIRE.z);
  const comp = inCorridor(z) ? 1 : 0.35;
  const up = 0.85 + 0.3 * clamp01(Math.min(y, CEIL) / CEIL); // hot air collects under the ceiling
  return clamp01(Math.exp(-(d * d) / (2 * FIRE.sigma * FIRE.sigma)) * (0.7 + 0.3 * smooth(T / 60)) * 1.05 * comp * up);
}

export const camVisibility = (density) => 1 - 0.85 * clamp01(density);
export const lidarDrop = (density) => 0.01 + 0.55 * clamp01(density); // chance a beam gets no echo
export const lidarNoise = (density, r) => 0.08 * clamp01(density) * clamp01(r); // bounded: smoke never invents a wall
export const heatFlag = (heat) => heat >= FIRE.flag; // the flight controller's "fire" call, from the barometer reading
export const batteryHeatW = (heat) => 15 * clamp01(heat); // W: cooling losses and cell resistance
