// v2.0 crawl: the statically stable four-legged creep gait, on wheel-legs.
//   stance: the wheel is locked, so wheel + arm is one rigid body rolling on its tyre. For the body to move dx with
//           no slip, the hip pitch of every stance leg changes by  dk = −dx / (L·cos k + R).
//   swing:  the roll servo lifts the wheel (CRAWL.lift° ≈ 13 cm), the hip pitch swings it forward, the roll servo
//           sets it down. One leg at a time, in the order RL → FL → RR → FR (GAIT_OFFSET).
// J1 (hip pitch) is positive with the foot forward for every leg; front legs live around +splay, rear around −splay.
// Pure functions, no three.js.
import {CRAWL, GAIT_OFFSET, LEGS, P} from './morph.js';

const D2R = Math.PI / 180;
const SW = 1 - CRAWL.duty; // swing fraction of the cycle
const TILT = (90 - CRAWL.roll0) * D2R; // stance legs lean out by this much
// height of the hip pitch axis above the contact of a locked stance wheel: the radius the leg + wheel roll about
const pivot = (kDeg) => P.L * Math.cos(TILT) * Math.cos(kDeg * D2R) + P.wheelR * Math.cos(TILT) + (P.wheelW / 2) * Math.sin(TILT);
const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
const frac = (x) => ((x % 1) + 1) % 1;
// trapezoidal 0 → 1 (20 % accelerate, 20 % brake): peak slope 1.25
const ramp = (x) => {
  const u = clamp(x, 0, 1);
  const a = 0.2;
  const v = 1 / (1 - a);
  if (u < a) return ((0.5 * v) / a) * u * u;
  if (u > 1 - a) return 1 - ((0.5 * v) / a) * (1 - u) * (1 - u);
  return v * (u - a / 2);
};

export const base = (i) => LEGS[i].fx * CRAWL.splay;

export function legPhase(i, phi) {
  const u = frac(phi - GAIT_OFFSET[i]);
  return u < SW ? {swing: true, s: u / SW} : {swing: false, s: (u - SW) / CRAWL.duty};
}

// roll lifts over the first 40 % of the swing, pitch moves while the foot is high (30–70 %), roll lowers over the last
// 40 %. rFrom / rTo: the leg's stance roll at lift-off and at touchdown (they differ by the side sway).
export function swingPose(s, kFrom, kTo, rFrom = CRAWL.roll0, rTo = CRAWL.roll0) {
  const lift = s < 0.4 ? ramp(s / 0.4) : s < 0.6 ? 1 : 1 - ramp((s - 0.6) / 0.4);
  return {k: kFrom + (kTo - kFrom) * ramp((s - 0.3) / 0.4), r: rFrom + (rTo - rFrom) * ramp(s) - CRAWL.lift * lift};
}

export function stanceDk(kDeg, dx) {
  return -(dx / pivot(kDeg)) / D2R;
}

// average body speed: one stance sweeps 2·amp of hip pitch, i.e. ∫ pivot(k) dk over the stride
export function bodySpeed() {
  const a = CRAWL.amp * D2R;
  const b = CRAWL.splay * D2R;
  const r0 = P.wheelR * Math.cos(TILT) + (P.wheelW / 2) * Math.sin(TILT);
  return (2 * P.L * Math.cos(TILT) * Math.cos(b) * Math.sin(a) + 2 * r0 * a) / (CRAWL.duty * CRAWL.cycle);
}

// pose of leg i at gait phase phi (used to step into the gait from the drive pose)
export function gaitInitPose(i, phi) {
  const ph = legPhase(i, phi);
  const b = base(i);
  const r = sideRoll(i, sideAt(phi));
  if (ph.swing) return swingPose(ph.s, b - CRAWL.amp, b + CRAWL.amp, r, r);
  return {k: b + CRAWL.amp - 2 * CRAWL.amp * ph.s + stanceDk(b, swayAt(phi)), r};
}

// weight shift: the body runs ahead of its average while a REAR foot is up and behind it while a FRONT foot is up,
// so the centre of gravity sits inside the triangle of the three feet on the ground. Rear and front swings
// alternate every quarter cycle; the shift is held through each swing and moved only while all four feet are down.
export const SWAY = 0.025; // m
export const swayAt = (phi) => {
  const q = 2 * SW; // swing share of a half cycle
  const psi = frac(phi / 0.5);
  if (psi < q) return SWAY;
  if (psi < 0.5) return SWAY * (1 - 2 * ramp((psi - q) / (0.5 - q)));
  if (psi < 0.5 + q) return -SWAY;
  return SWAY * (-1 + 2 * ramp((psi - 0.5 - q) / (0.5 - q)));
};

// side sway: every stance leg rolls by the same angle (left legs out, right legs in, or the reverse), which slides the
// body sideways over the feet. Body to the RIGHT (+side roll) while a LEFT foot is up (RL, FL: first half cycle),
// to the LEFT while a right foot is up; it moves while all four feet are down (0.4–0.5, 0.9–1.0).
export const SIDE = 5; // degrees of roll ≈ 20 mm of body shift
export const sideAt = (phi) => {
  const u = frac(phi);
  const a = 0.25 + SW; // the second left swing (FL) ends here; right swings are the same half a cycle later
  if (u < a) return SIDE;
  if (u < 0.5) return SIDE * (1 - 2 * ramp((u - a) / (0.5 - a)));
  if (u < 0.5 + a) return -SIDE;
  return SIDE * (-1 + 2 * ramp((u - 0.5 - a) / (0.5 - a)));
};
// stance roll of leg i for a side sway of d degrees (left legs lean out more, right legs less, or the reverse)
export const sideRoll = (i, d) => CRAWL.roll0 - LEGS[i].side * d;
// body offset across (+z = left) that the side sway produces with the feet fixed on the ground
export const sideOffset = (d) => -P.L * Math.cos(TILT) * Math.sin(d * D2R);

// start just after the rear-left foot has landed
export function createGait() {
  const phi = SW + 0.01;
  return {phi, e: swayAt(phi), k0: [0, 0, 0, 0], kTo: [0, 0, 0, 0], r0: [90, 90, 90, 90], sw: [false, false, false, false]};
}

// prefer a touchdown point at least 1 cm from any edge in the remembered ground profile (absolute heights)
export function pickFoothold(hipX, kWant, profileAt, b = kWant - CRAWL.amp) {
  const ok = (k) => {
    const c = hipX + P.L * Math.sin(k * D2R);
    const h = [-0.01, 0, 0.01].map((d) => profileAt(c + d));
    if (h.some((v) => v === null || v === undefined)) return false;
    return Math.max(...h) - Math.min(...h) <= 0.015;
  };
  for (const dk of [0, -1, 1, -2, 2, -3, -4]) {
    const k = kWant + dk;
    if (k < b + CRAWL.amp - 4 || k > b + CRAWL.amp + 2) continue;
    if (ok(k)) return k;
  }
  return kWant;
}

// advance the gait by dt. legs[i].j1/j2 are set directly. hipX[i] = world x of each hip (for footholds).
// pitch: the IMU body pitch (kept for the panels; the guard below does the balancing)
export const CG_H = 0.35;
// stability guard: a foot only lifts once the centre of gravity is at least LIFT_MARGIN inside the triangle of the
// other three feet (measured on the real contacts); until then the gait holds and shifts the body toward it
export const LIFT_MARGIN = 0.03;
const SHIFT_RATE = 0.04; // m/s
const HOLD_MAX = 1.5; // s
const clampS = (x, a) => Math.max(-a, Math.min(a, x));
export function stepGait(G, legs, dt, profileAt = null, hipX = null, pitch = 0, guard = null, footC = null) {
  const phiNext = G.phi + dt / CRAWL.cycle;
  let hold = false;
  G.ex = G.ex ?? 0;
  G.ez = G.ez ?? 0;
  if (guard)
    for (let i = 0; i < 4; i++) {
      if (legPhase(i, G.phi).swing || !legPhase(i, phiNext).swing) continue; // not lifting off this step
      const g = guard(i);
      if (!g || g.m >= LIFT_MARGIN) continue;
      // never wait forever: after HOLD_MAX the foot lifts with the best shift found
      if ((G.held ?? 0) > HOLD_MAX) continue;
      hold = true;
      G.ex = clampS(G.ex + g.dir[0] * SHIFT_RATE * dt, 0.05);
      G.ez = clampS(G.ez + g.dir[1] * SHIFT_RATE * dt, 0.03);
    }
  G.held = hold ? (G.held ?? 0) + dt : 0;
  if (!hold) G.phi = phiNext;
  const anySwing = legs.some((_, i) => legPhase(i, G.phi).swing);
  if (!hold && !anySwing) {
    // all four down and nothing waiting: let the extra shift ease back
    G.ex -= clampS(G.ex, 0.01 * dt);
    G.ez -= clampS(G.ez, 0.01 * dt);
  }
  G.hold = hold;
  const v = bodySpeed();
  // (no open-loop slope lean: without knees, moving the body changes its own pitch; the guard measures instead)
  void pitch;
  // discontinuous crawl (Hirose): the body only moves while all four feet are down, so the margin checked at lift-off
  // holds through the swing; it covers the same distance per cycle in those phases (1 − 4·swing of the cycle)
  const fourDown = !anySwing;
  const e = swayAt(G.phi) + G.ex;
  const dx = (hold || !fourDown ? 0 : (v * dt) / (1 - 4 * SW)) + (e - G.e);
  G.e = e;
  // side: the sway rhythm plus the guard's extra shift (body +z needs the stance legs rolled by −z / (L cos tilt))
  const d = sideAt(G.phi) - G.ez / (P.L * Math.cos(TILT)) / D2R;
  const lock = [];
  const stance = [];
  legs.forEach((l, i) => {
    const ph = legPhase(i, G.phi);
    if (ph.swing) {
      if (!G.sw[i]) {
        G.sw[i] = true;
        G.td = G.td ?? [false, false, false, false];
        G.td[i] = false;
        G.k0[i] = l.j1;
        G.r0[i] = l.j2;
        const want = base(i) + CRAWL.amp;
        // where the hip will be when this foot lands
        G.kTo[i] = profileAt && hipX ? pickFoothold(hipX[i] + v * (1 - ph.s) * SW * CRAWL.cycle, want, profileAt, base(i)) : want;
      }
      // land on the roll the other stance legs will have at touchdown
      const p = swingPose(ph.s, G.k0[i], G.kTo[i], G.r0[i], sideRoll(i, sideAt(G.phi + (1 - ph.s) * SW) - G.ez / (P.L * Math.cos(TILT)) / D2R));
      l.j1 = p.k;
      // touchdown sensing: once a lowering foot touches (servo load rises) it stops going down
      if (ph.s > 0.55 && footC && footC[i] < 0.003) G.td[i] = true;
      // final approach: the last 4 cm are lowered slowly (30 °/s) so the touch is caught, as a real controller does
      const near = ph.s > 0.55 && footC && footC[i] < 0.04;
      l.j2 = G.td && G.td[i] ? Math.min(p.r, l.j2) : near ? Math.min(p.r, l.j2 + 30 * dt) : p.r;
      lock[i] = false;
      stance[i] = false;
    } else {
      if (G.sw[i]) {
        G.sw[i] = false;
        l.j1 = G.kTo[i];
      }
      l.j1 += stanceDk(l.j1, dx);
      l.j2 = sideRoll(i, d);
      // (the stance roll includes the sprawl: CRAWL.roll0)
      lock[i] = true;
      stance[i] = true;
    }
  });
  return {dx, lock, stance, side: d, bz: sideOffset(d), hold};
}
