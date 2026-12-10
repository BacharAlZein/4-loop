// v2.0 sensor models (only the robot's own hardware). Pure functions, no three.js.
//   GNSS (HGLRC M100-5883)   fix in the open street, lost under the concrete at the doorway
//   barometer (flight ctrl)  ISA pressure at the site, relative altitude, floor number
//   IMU (flight ctrl)        attitude + rates from the body pose
//   4 × N20 encoders         wheel rpm and odometry (not while the wheels are locked or in the air)
//   6S battery               current from the motors, servos, drive and electronics; voltage sag; mAh used
import {FLOOR} from './building.js';
import {P} from './morph.js';
import {baroShift} from './fire.js';
import {REAL} from './realism.js';

const R2D = 180 / Math.PI;
const wob = (T, f, a) => a * Math.sin(T * f) + 0.5 * a * Math.sin(T * f * 2.37 + 1.3);

// satellites fall away over the last metre before the door; inside, no fix
export function gnss(x, door, T) {
  const u = Math.min(1, Math.max(0, (x - (door - 1)) / 1)); // 0 open sky … 1 at the doorway
  if (x > door) return {fix: 'NONE', sats: Math.max(0, Math.round(2 + wob(T, 0.7, 1))), hdop: null};
  const sats = Math.round(14 - 10 * u + wob(T, 0.5, 0.6));
  return {fix: sats >= 5 ? '3D' : 'NONE', sats, hdop: sats >= 5 ? +(0.8 + 2.5 * u * u + wob(T, 0.9, 0.04)).toFixed(2) : null};
}

const SITE = 30; // [A] m above sea level (Beirut)
const isa = (h) => 1013.25 * (1 - 2.25577e-5 * h) ** 5.25588;
const isaInv = (p) => (1 - (p / 1013.25) ** (1 / 5.25588)) / 2.25577e-5;
// y: height above the ground floor (m); alt: altitude above the start, read back from the pressure
export function baro(y, T, heat = 0) {
  const hPa = isa(SITE + y) + wob(T, 3.1, 0.012) + baroShift(heat) / 100; // hot air near the fire shifts the reading
  return {hPa, alt: isaInv(hPa) - SITE};
}
export const floorOf = (alt) => Math.round(alt / FLOOR.h);

// attitudes in degrees; rates in deg/s
export function imu(e, prev, dt) {
  const d = (k) => (prev && dt > 0 ? (e[k] - prev[k]) / dt : 0);
  return {roll: e.roll, pitch: e.pitch, yaw: e.yaw, p: d('roll'), q: d('pitch'), r: d('yaw')};
}

export const createOdometry = () => ({prev: null, dist: 0});
// wheelAngles: rad, per wheel; grounded: on the floor; locked: wheels held (crawl)
export function odometry(O, wheelAngles, dt, grounded, locked) {
  const rpm = [0, 0, 0, 0];
  if (O.prev && dt > 0) {
    let mean = 0;
    for (let i = 0; i < 4; i++) {
      const w = (wheelAngles[i] - O.prev[i]) / dt;
      rpm[i] = (w * 60) / (2 * Math.PI);
      mean += Math.abs(wheelAngles[i] - O.prev[i]) / 4;
    }
    if (grounded && !locked) O.dist += mean * P.wheelR;
  }
  O.prev = [...wheelAngles];
  return {rpm, dist: O.dist};
}

// v3.1 item 4: Thevenin pack model V = OCV(SoC) − I·R_int with a LiPo resting-voltage curve. Capacity, R_int and the
// land-now reserve are [A] until the thrust / battery test (elec-1); see realism.js REAL.capMah / rInt / reserve.
export const BATT = {cells: 6, mAh: REAL.capMah.v /* [A] */, Rint: REAL.rInt.v /* [A] Ω */, gPerW: 9 /* [A] hover efficiency */, idleW: 25 /* [A] Jetson + RPi 5 + FC + Pico + sensors */};
// generic LiPo cell resting voltage at SoC 0, 5, …, 100 % [A]
export const OCV_TABLE = [3.27, 3.61, 3.69, 3.71, 3.73, 3.75, 3.77, 3.79, 3.8, 3.82, 3.84, 3.85, 3.87, 3.91, 3.95, 3.98, 4.02, 4.08, 4.11, 4.15, 4.2];
export function ocvCell(soc) {
  const u = Math.min(1, Math.max(0, soc)) * 20;
  const i = Math.min(19, Math.floor(u));
  return OCV_TABLE[i] + (OCV_TABLE[i + 1] - OCV_TABLE[i]) * (u - i);
}
// soc0: charge at dispatch, health: capacity factor (realism ON: drawn per trial; OFF: 1, 1)
export const createBattery = (soc0 = 1, health = 1) => ({used: 0, soc0, cap: BATT.mAh * health, wh: 0, vMin: Infinity});
// power: motors ∝ (throttle/hover)^3 scaled so hover = mass / efficiency; each servo 1 W + 0.6 W per kg·cm held
export function battery(B, {thr, servoKgcm, driveW, dt, heatW = 0}) {
  const hoverW = (P.mass * 1000) / BATT.gPerW;
  const motorW = thr.reduce((s, t) => s + (hoverW / 4) * Math.max(0, t / P.hover) ** 3, 0);
  const servoW = servoKgcm.reduce((s, k) => s + 1 + 0.6 * k, 0);
  const W = BATT.idleW + motorW + servoW + (driveW || 0) + heatW;
  const cap = B.cap ?? BATT.mAh;
  const soc = Math.max(0, (B.soc0 ?? 1) - B.used / cap);
  const ocv = BATT.cells * ocvCell(soc);
  // I from P = V·I with V = ocv − I·R  →  R·I² − ocv·I + W = 0
  const I = (ocv - Math.sqrt(Math.max(0, ocv * ocv - 4 * BATT.Rint * W))) / (2 * BATT.Rint);
  B.used += (I * dt * 1000) / 3600;
  B.wh = (B.wh ?? 0) + (W * dt) / 3600;
  const V = ocv - I * BATT.Rint;
  if (dt > 0) B.vMin = Math.min(B.vMin ?? Infinity, V);
  const pct = Math.max(0, (B.soc0 ?? 1) - B.used / cap);
  return {V, ocv, I, usedMAh: B.used, pct, W, wh: B.wh, whLeft: (pct * cap * BATT.cells * 3.7) / 1000};
}

// where the position estimate comes from right now
export function positionSource(S, door) {
  if (S.mode === 'rescue' && S.x + 0.2 < door) return 'GNSS';
  if (S.alt > 0.002 || ['spun', 'air'].includes(S.node)) return 'LIDAR + IMU + BARO';
  if (S.node === 'gait') return 'LIDAR + LEG KINEMATICS';
  return 'ODOMETRY + LIDAR';
}
