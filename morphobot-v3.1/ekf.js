// v3.1 item 3: what the robot knows about its own position. A reduced EKF on the position error along the route (x)
// and across it (z), plus heading error. Matches the FYP1 design: GNSS (global) fused with IMU + wheel odometry (local).
//   predict  ground: odometry random walk (σ = k·√distance), heading random walk turns into cross-track error
//            flight: no wheel odometry, along-track σ grows with time (IMU + LiDAR only)
//   update   GNSS fix (outdoors, or degraded near a window / doorway): Kalman update with R = (σ_GNSS · HDOP)²
//            corridor walls seen on both sides by the top LiDAR: cross-track σ held at REAL.wallFix
// The covariance (the ellipse) is a model and runs in both modes. The actual error ex / ez is drawn from the seeded
// stream only with realism ON (OFF: the estimate is exact, but the robot still knows how unsure it should be).
import {gauss, REAL} from './realism.js';

const D2R = Math.PI / 180;
export const createEKF = () => ({sx2: 0.25, sz2: 0.25, st2: (2 * D2R) ** 2, ex: 0, ez: 0, et: 0, fix: true});

// o = {dt, dd (m driven this step), grounded, flying, gnss: {fix, hdop} | null, walls (both corridor walls seen), r (seeded stream or null)}
export function stepEKF(E, o) {
  const g = () => (o.r ? gauss(o.r) : 0);
  if (o.grounded && o.dd > 0) {
    // odometry random walk: variance grows with the distance driven (σ = k·√d)
    const q = REAL.odoWalk.v ** 2 * o.dd;
    E.sx2 += q;
    E.ex += Math.sqrt(q) * g();
    E.sz2 += o.dd * o.dd * E.st2 + 1e-6;
    E.ez += o.dd * Math.sin(E.et);
  }
  if (!o.gnss || o.gnss.fix !== '3D') {
    const w = (REAL.gyroWalk.v * D2R) ** 2 * o.dt;
    E.st2 += w;
    E.et += Math.sqrt(w) * g();
  }
  if (o.flying) {
    const q = REAL.flightDrift.v ** 2 * o.dt;
    E.sx2 += q;
    E.sz2 += q;
    E.ex += Math.sqrt(q) * g();
    E.ez += Math.sqrt(q) * g();
  }
  if (o.walls) {
    const wf = REAL.wallFix.v ** 2;
    if (E.sz2 > wf) {
      E.sz2 = wf;
      E.ez = REAL.wallFix.v * g();
    }
  }
  E.fix = !!(o.gnss && o.gnss.fix === '3D');
  E.gT = (E.gT || 0) + o.dt;
  if (E.fix && E.gT >= 0.2) {
    // 5 Hz fixes. GNSS errors are correlated over seconds (multipath, atmosphere), so averaging cannot beat R/4
    E.gT = 0;
    const R = (REAL.gnssCep.v * o.gnss.hdop) ** 2;
    for (const [s, e] of [['sx2', 'ex'], ['sz2', 'ez']]) {
      const K = E[s] / (E[s] + R);
      E[e] = (1 - K) * E[e] + K * Math.sqrt(R) * g();
      E[s] = Math.max((1 - K) * E[s], Math.min(E[s], R / 4)); // never below R/4, never raised by a poor fix
    }
    E.st2 = (2 * D2R) ** 2; // compass heading outdoors
    E.et = 2 * D2R * g();
  }
  return E;
}
// the LiDAR sees the doorway / window frame while passing it: position relative to the building is re-anchored there
// (the doorway is the report's origin, eq. 10-11). σ = REAL.frameFix
export function anchorEKF(E, r) {
  const s = REAL.frameFix.v;
  E.sx2 = E.sz2 = s * s;
  E.ex = r ? s * gauss(r) : 0;
  E.ez = r ? s * gauss(r) : 0;
}
// 95 % radius along each axis (2.45 σ for a 2D Gaussian)
export const k95 = 2.45;
export const ellipse = (E) => ({ax: k95 * Math.sqrt(E.sx2), az: k95 * Math.sqrt(E.sz2)});
