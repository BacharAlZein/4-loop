// v3.1 item 8: radio link to the operator at the street, and store-and-forward of the reports.
// Link budget (COST 231 multi-wall model [S]):
//   RSSI = P_tx + G_ant − FSPL(d, 2.4 GHz) − n_w·L_w − n_f^((n_f+2)/(n_f+1) − b)·L_f + X_σ
// n_w and n_f are counted on the straight line robot → base station, against the same boxes the LiDARs see:
// 'wall' boxes (façade, partitions, block walls) are walls, 'floor' boxes (storey slabs) are floors.
// X_σ is slow log-normal shadowing (an AR(1) process on the seeded comms stream, realism ON only).
// Below REAL.rxMin the link is DOWN: reports are queued on the Pi and sent, oldest first, when the link is back
// (with 3 dB hysteresis). The robot keeps going on its own meanwhile (it does not need the link to act).
import {BOXES} from './building.js';
import {gauss, REAL} from './realism.js';

const F_MHZ = 2437; // Wi-Fi channel 6 [A]
export const fspl = (d) => 20 * Math.log10(Math.max(d, 1)) + 20 * Math.log10(F_MHZ) - 27.55; // free space [S]

// segment p → q against one oriented box: true if it passes through the box
function crosses(b, p, q) {
  const R = b.R;
  let t0 = 0;
  let t1 = 1;
  for (let ax = 0; ax < 3; ax++) {
    const ux = R[3 * ax];
    const uy = R[3 * ax + 1];
    const uz = R[3 * ax + 2];
    const o = (p[0] - b.c[0]) * ux + (p[1] - b.c[1]) * uy + (p[2] - b.c[2]) * uz;
    const d = (q[0] - p[0]) * ux + (q[1] - p[1]) * uy + (q[2] - p[2]) * uz;
    const h = b.h[ax];
    if (Math.abs(d) < 1e-12) {
      if (o < -h || o > h) return false;
      continue;
    }
    let a = (-h - o) / d;
    let c = (h - o) / d;
    if (a > c) [a, c] = [c, a];
    t0 = Math.max(t0, a);
    t1 = Math.min(t1, c);
    if (t0 > t1) return false;
  }
  return true;
}

// walls and floors on the line; boxes of one storey slab split around holes are merged by their height
export function obstructions(p, q) {
  let walls = 0;
  const floors = new Set();
  for (const b of BOXES) {
    if (b.kind !== 'wall' && b.kind !== 'floor') continue;
    if (!crosses(b, p, q)) continue;
    if (b.kind === 'wall') walls++;
    else floors.add(Math.round(b.max[1] * 10));
  }
  return {walls, floors: floors.size};
}

export function linkBudget(p, q, shadow = 0) {
  const d = Math.hypot(q[0] - p[0], q[1] - p[1], q[2] - p[2]);
  const {walls, floors} = obstructions(p, q);
  const Lf = floors ? floors ** ((floors + 2) / (floors + 1) - 0.46) * REAL.floorDb.v : 0;
  const rssi = REAL.txDbm.v + REAL.antDbi.v - fspl(d) - walls * REAL.wallDb.v - Lf + shadow;
  return {rssi, d, walls, floors};
}

export const BASE = () => REAL.basePos.v; // operator's base station (on a mast at the street)

export function createComms() {
  return {up: true, low: 0, high: 0, rssi: -40, walls: 0, floors: 0, d: 0, shadow: 0, queue: [], sent: [], downT: 0, downs: 0, maxDelay: 0};
}

// a report the robot wants to send (victim found, false positive rejected, final report)
export function sendReport(S, msg) {
  const C = S.comms;
  if (!C) return;
  const r = {...msg, tMade: S.mT};
  if (C.up) {
    r.tSent = S.mT;
    C.sent.push(r);
  } else C.queue.push(r);
}

// 10 Hz: link budget, hysteresis, flush the queue on recovery. Returns a note for the log, or null.
export function commsTick(S, pos, dt, rnd) {
  const C = S.comms;
  if (!S.rnd.on) {
    // ideal world: the link is always there
    Object.assign(C, {up: true, rssi: null, walls: 0, floors: 0});
    if (C.queue.length) flush(S);
    return null;
  }
  // slow shadowing: AR(1) with a 3 s correlation time [A]
  const a = Math.exp(-dt / 3);
  C.shadow = a * C.shadow + Math.sqrt(1 - a * a) * REAL.shadowDb.v * gauss(rnd);
  const L = linkBudget(pos, BASE(), C.shadow);
  Object.assign(C, L);
  let msg = null;
  // debounce: 1 s below the threshold to call it lost, 2 s above (+3 dB) to call it back [A]
  C.low = L.rssi < REAL.rxMin.v ? C.low + dt : 0;
  C.high = L.rssi > REAL.rxMin.v + 3 ? C.high + dt : 0;
  if (C.up && C.low >= 1) {
    C.up = false;
    C.downT = S.mT;
    C.downs++;
    msg = `LINK LOST: ${L.rssi.toFixed(0)} dBm < ${REAL.rxMin.v} dBm [A] for 1 s (${L.walls} walls, ${L.floors} floors) · reports are queued (store-and-forward) · continuing on its own`;
  } else if (!C.up && C.high >= 2) {
    C.up = true;
    const n = C.queue.length;
    flush(S);
    msg = `LINK BACK: ${L.rssi.toFixed(0)} dBm after ${(S.mT - C.downT).toFixed(0)} s · ${n ? `${n} queued report${n > 1 ? 's' : ''} sent` : 'nothing queued'}`;
  }
  return msg;
}

function flush(S) {
  const C = S.comms;
  for (const r of C.queue) {
    r.tSent = S.mT;
    C.maxDelay = Math.max(C.maxDelay, r.tSent - r.tMade);
    C.sent.push(r);
  }
  C.queue = [];
}
