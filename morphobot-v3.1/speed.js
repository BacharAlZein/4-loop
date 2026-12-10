// Simulation speed: a float 0.5..16. One render frame covers speed*dt of sim time in at most MAX_N physics steps of
// at most 1/30 s each (placement, balance and the gait guard run once per step). A frame that would need more
// simply advances less sim time (the sim slows down instead of the physics going unstable).
export const SPEED_MIN = 0.5;
export const SPEED_MAX = 16;
export const SPEED_STOPS = [0.5, 1, 2, 4, 8, 16];
const H_MAX = 1 / 30;
const H_TARGET = 1 / 60;
const MAX_N = 8;

export const clampSpeed = (x) => (Number.isFinite(x) ? Math.min(SPEED_MAX, Math.max(SPEED_MIN, x)) : 1);

export function subSteps(speed, dt) {
  const total = clampSpeed(speed) * dt;
  const n = Math.min(MAX_N, Math.max(1, Math.ceil(total / H_TARGET - 1e-9)));
  const h = Math.min(H_MAX, total / n);
  return {n, h};
}

// step to the next (dir = 1) or previous (dir = -1) stop; wraps around
export function nextStop(speed, dir) {
  const s = clampSpeed(speed);
  if (dir > 0) return SPEED_STOPS.find((x) => x > s + 1e-9) ?? SPEED_STOPS[0];
  const lower = SPEED_STOPS.filter((x) => x < s - 1e-9);
  return lower.length ? lower[lower.length - 1] : SPEED_STOPS[SPEED_STOPS.length - 1];
}
