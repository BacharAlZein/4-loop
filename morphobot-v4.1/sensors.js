// v4.0 LiDARs in 3D. Both are 2 × YDLIDAR T-mini Plus [R][D]: 360°, 0.05-12 m, 10 Hz.
//   top   : flat on the lid, scans the horizontal plane through its centre (all round the robot)
//   front : on its side on the nose, scans the VERTICAL plane through the robot's forward axis, all 360°: the floor
//           ahead, obstacle faces, gaps and overhangs, the ground under and behind the robot, what is above it.
//           A 20° wedge towards the body (behind and slightly up, along the lid) is masked by the robot itself.
// Range noise σ = 2 cm (v3.1 lidarSigma [A]). Rays are cast against the same boxes that are drawn.
import {gauss} from './lib.js';
import {raycast} from './site.js';
import {lidarDrop, lidarNoise} from './fire.js';

export const LID = {range: 12, min: 0.05, sigma: 0.02, topStep: 1, frontFrom: -170, frontTo: 170, frontStep: 1.5, hz: 10};

// o = LiDAR centre (world), yaw = robot heading, floorY = floor the robot stands on (or took off from)
// smoke(x, y, z) → density 0..1 (optional): smoke drops echoes and adds bounded range noise (it never invents a wall)
export function scanTop(o, yaw, floorY, extra, r, smoke = null) {
  const out = [];
  for (let a = 0; a < 360; a += LID.topStep) {
    const ang = yaw + (a * Math.PI) / 180;
    const d = [Math.cos(ang), 0, -Math.sin(ang)];
    let h = raycast(o, d, LID.range, extra);
    if (h && smoke && r) {
      const dn = smoke(o[0] + d[0] * h.t * 0.5, o[1], o[2] + d[2] * h.t * 0.5);
      if (dn > 0.02 && r() < lidarDrop(dn)) continue; // no echo in smoke: NO data (never 'free space')
      if (dn > 0.02) h = {...h, t: h.t + lidarNoise(dn, r())};
    }
    const t = h ? Math.max(LID.min, h.t + (r ? gauss(r) * LID.sigma : 0)) : LID.range;
    out.push({x: o[0] + d[0] * t, z: o[2] + d[2] * t, y: o[1] - floorY, hit: !!h, p: [o[0] + d[0] * t, o[1], o[2] + d[2] * t]});
  }
  return out;
}

// the vertical scan, then a 5-beam median filter on the ranges (ROS laser_filters LaserScanMedianFilter, as in v3.1)
// before anything is measured: the 0.48 m beam gap is only 7 mm above the crouch threshold, raw noise would close it
export function scanFront(o, yaw, floorY, extra, r, smoke = null) {
  const out = [];
  const f = [Math.cos(yaw), -Math.sin(yaw)];
  const raw = [];
  for (let a = LID.frontFrom; a <= LID.frontTo; a += LID.frontStep) {
    if (a > 95 && a < 150) continue; // masked by the robot's own body (rear-up wedge)
    const e = (a * Math.PI) / 180;
    const d = [f[0] * Math.cos(e), Math.sin(e), f[1] * Math.cos(e)];
    let h = raycast(o, d, LID.range, extra);
    if (h && smoke && r) {
      const dn = smoke(o[0] + d[0] * h.t * 0.5, o[1] + d[1] * h.t * 0.5, o[2] + d[2] * h.t * 0.5);
      if (dn > 0.02 && r() < lidarDrop(dn)) continue; // no echo in smoke: no data
      if (dn > 0.02) h = {...h, t: h.t + lidarNoise(dn, r())};
    }
    raw.push({d, h, t: h ? Math.max(LID.min, h.t + (r ? gauss(r) * LID.sigma : 0)) : null});
  }
  for (let k = 0; k < raw.length; k++) {
    const {d, h} = raw[k];
    if (!h) continue;
    // median of the neighbours that hit the same surface (within 10 cm), so edges are kept
    const nb = [];
    for (let j = k - 2; j <= k + 2; j++) if (raw[j]?.t != null && Math.abs(raw[j].h.t - h.t) < 0.1) nb.push(raw[j].t - raw[j].h.t);
    nb.sort((a, b) => a - b);
    const t = h.t + nb[nb.length >> 1];
    const p = [o[0] + d[0] * t, o[1] + d[1] * t, o[2] + d[2] * t];
    const y = p[1] - floorY;
    // floor: the ground plane, or any up-facing surface within the 5 cm step of the floor
    // (the ground plane always; other up-facing surfaces within the step + 2.5 σ of range noise, so a noisy floor
    // return is not taken for a 6 cm obstacle)
    const ground = !h.b || (h.n[1] > 0.7 && Math.abs(y) <= 0.05 + 2.5 * LID.sigma);
    // an up-facing surface higher than the step is seen from above: solid under it as far as we know
    out.push({x: p[0], y, z: p[2], ground, top: h.n[1] > 0.7 && !ground, p});
  }
  return out;
}
