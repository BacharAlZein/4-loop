// Gas fire on floor 3 and the smoke it makes. Not a flow simulation: smooth analytic fields that grow with time,
// used for (a) the smoke / fire visuals and (b) what the robot's own sensors would feel:
//   camera: smoke hides the picture          LiDAR: range noise (bounded)
//   barometer + IMU: hot air shifts the reading    battery: heat costs extra power
// There is no thermal camera on the hardware, so heat is INFERRED from those readings (explore.js).
export const FLOOR_H = 3.0;
// fire zone: the floor-3 main corridor (building.js lays the corridor and a bypass around it)
export const FIRE = {floor: 3, x0: 0.5, x1: 3.5, z0: -1.3, z1: 1.3, sourceX: 2.0, sourceZ: 0.0};

const clamp01 = (x) => Math.min(1, Math.max(0, x));
const smooth = (x) => {
  const t = clamp01(x);
  return t * t * (3 - 2 * t);
};
const y0 = FIRE.floor * FLOOR_H; // slab top of the fire floor
const dist = (x, z) => Math.hypot(x - FIRE.sourceX, z - FIRE.sourceZ);

// smoke density 0..1: grows over 2 minutes, thickest near the source and under the ceiling, leaks down the stairwell
export function smokeDensity(x, y, z, T) {
  const growth = 0.25 + 0.75 * smooth(T / 120);
  const horiz = Math.exp(-dist(x, z) / 6);
  const vert = y >= y0 ? 0.6 + 0.4 * smooth((y - y0) / FLOOR_H) : 0.3 * Math.exp(-(y0 - y) / 1.5);
  return clamp01(growth * horiz * vert);
}

// heat 0..1 (only on the fire floor)
export function heatAt(x, y, z, T) {
  if (y < y0 || y > y0 + FLOOR_H) return 0;
  const d = dist(x, z);
  return clamp01(Math.exp(-(d * d) / (2 * 2.2 * 2.2)) * (0.7 + 0.3 * smooth(T / 60)) * 1.05);
}

export const camVisibility = (density) => 1 - 0.85 * clamp01(density);
// LiDAR range noise (m); r in 0..1 is a random draw. Bounded by 0.08 m so smoke never invents a wall
export const lidarNoise = (density, r) => 0.08 * clamp01(density) * clamp01(r);
export const baroShift = (heat) => 12 * clamp01(heat); // Pa: hot air expands, the pressure reading drifts (≈ 1 m of apparent altitude)
export const heatFlag = (heat) => heat >= 0.35; // the flight controller calls it "fire" from this reading
export const batteryHeatW = (heat) => 15 * clamp01(heat); // W: cooling losses and cell resistance
