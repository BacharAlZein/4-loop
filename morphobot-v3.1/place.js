// v2.0 body placement on the building's terrain, wheel rolling, servo loads and static balance.
// A tyre is a rigid disc: its centre must stay at least R above every terrain point under it (so a tyre that meets a
// step rides up onto the corner, like a real wheel); a landing foot is a point. On the ground the body is rested like
// a rigid body under gravity (settle); in the air it holds its altitude above the floor it took off from
// (S.floorY + S.alt); in the wheelie the rear tyres stay put while the nose pitches.
import * as THREE from 'three';
import {LEGS, P} from './morph.js';
import {contactForces, hull2, margin} from './stability.js';
import {groundAt} from './terrain.js';

const D2R = Math.PI / 180;
const G = 9.81;
const V3 = THREE.Vector3;
const NS = 21; // samples across a tyre footprint (1.9 cm apart: a block corner is never missed by more than a few mm)

export function createPlacer(robot) {
  const root = robot.root;
  let prevY = null;
  let prevRot = null; // last grounded pitch / roll (warm start)
  let lastSup = null;
  let lastSettle = null;
  let scrub = 0;
  const prev = [null, null, null, null];
  const up = new V3(0, 1, 0);

  const clearance = (p) => p.y - groundAt(p.x, p.y, p.z);
  // disc contact for tyre i, per tread edge: {c (m), p (contact point), cx, cz (edge centre, for the rest model)}
  const disc = (i) => {
    const w = robot.wheelLow(i);
    const ax = w.axis;
    if (Math.abs(ax.y) > 0.9) {
      // wheel lying flat (thruster pose): its lowest rim
      let best = null;
      for (const p of robot.tyreArc(i)) {
        const c = clearance(p);
        if (!best || c < best.c) best = {c, p, cx: p.x, cz: p.z};
      }
      return [best];
    }
    const u = up.clone().cross(ax).setY(0).normalize(); // rolling direction
    const cosT = Math.sqrt(Math.max(0, 1 - ax.y * ax.y)); // wheel plane tilt
    const R = P.wheelR;
    const out = [];
    for (const e of [-1, 1]) {
      const c0 = w.centre.clone().addScaledVector(ax, (e * P.wheelW) / 2);
      let need = -Infinity;
      let ps = null;
      for (let k = 0; k < NS; k++) {
        const s = (-0.95 + (1.9 * k) / (NS - 1)) * R;
        const dz = Math.sqrt(R * R - s * s) * cosT;
        const x = c0.x + u.x * s;
        const z = c0.z + u.z * s;
        const t = groundAt(x, c0.y - dz, z);
        if (t + dz > need) {
          need = t + dz;
          ps = new V3(x, t, z);
        }
      }
      out.push({c: c0.y - need, p: ps, cx: c0.x, cz: c0.z});
    }
    return out;
  };
  // 4 tyres (lower tread edge) then 4 feet: {c, p, front, left, wheel}
  const supports = () => {
    const out = [];
    for (let i = 0; i < 4; i++) {
      const best = disc(i).reduce((a, b) => (b.c < a.c ? b : a));
      out.push({c: best.c, p: best.p, front: LEGS[i].fx > 0, left: LEGS[i].side > 0, wheel: i});
    }
    // landing feet: order (-x,-z) (-x,+z) (+x,-z) (+x,+z)
    robot.footPoints().forEach((p, k) => out.push({c: clearance(p), p, front: k >= 2, left: k % 2 === 1, wheel: -1}));
    return out;
  };
  const lowestRel = () => {
    let lo = Infinity;
    for (let i = 0; i < 4; i++) for (const p of robot.tyreArc(i)) lo = Math.min(lo, p.y);
    for (const p of robot.footPoints()) lo = Math.min(lo, p.y);
    return lo;
  };
  const cgWorld = () => {
    let m = 0;
    const s = new V3();
    for (const q of robot.cgParts()) {
      m += q.m;
      s.addScaledVector(q.p, q.m);
    }
    return s.multiplyScalar(1 / m);
  };

  // rest the rigid body: the pose (height h, pitch a about z, roll b about x, small increments) that puts the centre
  // of gravity lowest with every constraint satisfied. Linear in (h, a, b): a point at (x, z) relative to the body
  // centre rises by h + a·x − b·z. Constraints: each tyre tread edge (disc) and each foot. The optimum rests on three:
  // try every triple of support constraints, check it against all of them, keep the feasible one with the lowest CG.
  // Warm-started from the last frame's pitch and roll, so the steps are small and converge.
  // v3.1: the same determinant on scalars, and the triple solve (Cramer) without allocating matrices; the
  // arithmetic is the same, operation for operation, so the poses are bit-identical to v3.0 (just faster)
  const d3n = (a00, a01, a02, a10, a11, a12, a20, a21, a22) => a00 * (a11 * a22 - a12 * a21) - a01 * (a10 * a22 - a12 * a20) + a02 * (a10 * a21 - a11 * a20);
  const SOL = {h: 0, a: 0, b: 0};
  const solve3 = (X, Z, C, i, j, k) => {
    const x0 = X[i], x1 = X[j], x2 = X[k];
    const z0 = -Z[i], z1 = -Z[j], z2 = -Z[k];
    const r0 = -C[i], r1 = -C[j], r2 = -C[k];
    const det = d3n(1, x0, z0, 1, x1, z1, 1, x2, z2);
    if (Math.abs(det) < 1e-6) return false;
    SOL.h = d3n(r0, x0, z0, r1, x1, z1, r2, x2, z2) / det;
    SOL.a = d3n(1, r0, z0, 1, r1, z1, 1, r2, z2) / det;
    SOL.b = d3n(1, x0, r0, 1, x1, r1, 1, x2, r2) / det;
    return true;
  };
  // while crawling only the stance feet hold the body up (a swinging foot is never a support: the gait guard keeps the
  // centre of gravity inside the stance feet, and support() reports the real margin)
  let stanceOnly = null;
  const constraints = () => {
    const all = [];
    for (let i = 0; i < 4; i++) {
      if (stanceOnly && !stanceOnly[i]) continue;
      for (const q of disc(i)) all.push({c: q.c, x: q.cx, z: q.cz});
    }
    for (const p of robot.footPoints()) all.push({c: clearance(p), x: p.x, z: p.z});
    return all;
  };
  // crawling: plant the body on its stance tyres, from a level start every frame (no state carried over): one disc
  // contact per stance tyre; of the (at most four) tripods, the feasible one that best holds the centre of gravity
  // (the fourth tyre may hang, never sink). No gravity tipping: the gait guard keeps the CG inside, support() reports it.
  const plant = () => {
    root.rotation.set(0, 0, 0);
    root.updateMatrixWorld(true);
    const stanceC = () => {
      const out = [];
      for (let i = 0; i < 4; i++) {
        if (!stanceOnly[i]) continue;
        const d = disc(i).reduce((p, q) => (q.c < p.c ? q : p));
        out.push({c: d.c, x: d.cx, z: d.cz});
      }
      return out;
    };
    for (let it = 0; it < 8; it++) {
      const all = stanceC();
      if (all.length < 3) break;
      const o = root.position;
      const g = cgWorld();
      const X = all.map((q) => q.x - o.x);
      const Z = all.map((q) => q.z - o.z);
      const C = all.map((q) => q.c);
      const cg = [g.x - o.x, g.z - o.z];
      const n = all.length;
      let best = null;
      let low = null; // lowest-CG feasible tripod: where the body rocks to when no tripod holds the CG
      for (let i = 0; i < n; i++)
        for (let j = i + 1; j < n; j++)
          for (let k = j + 1; k < n; k++) {
            if (!solve3(X, Z, C, i, j, k)) continue;
            const r = [i, j, k];
            const h = SOL.h;
            const a = SOL.a;
            const bb = SOL.b;
            let worst = 0;
            for (let q = 0; q < n; q++) worst = Math.min(worst, C[q] + h + a * X[q] - bb * Z[q]);
            const feas = worst > -0.001;
            const m = margin(hull2(r.map((q) => [X[q], Z[q]])), cg);
            const e = h + a * cg[0] - bb * cg[1];
            if (!best || (feas && !best.feas) || (feas === best.feas && m > best.m + 1e-6)) best = {m, h, a, b: bb, feas};
            if (feas && Math.abs(a) < 0.35 && Math.abs(bb) < 0.35 && (!low || e < low.e)) low = {e, m, h, a, b: bb, feas};
          }
      if (best && best.m < 0 && low) best = low;
      if (!best) break;
      root.position.y += best.h;
      root.rotation.z += best.a;
      root.rotation.x += best.b;
      root.updateMatrixWorld(true);
      if (Math.abs(best.a) < 1e-4 && Math.abs(best.b) < 1e-4 && Math.abs(best.h) < 2e-4) break;
    }
    root.position.y -= Math.min(...stanceC().map((q) => q.c));
    root.updateMatrixWorld(true);
  };
  const settle = () => {
    if (stanceOnly) return plant();
    for (let it = 0; it < 8; it++) {
      const all = constraints();
      const o = root.position;
      const g = cgWorld();
      const xg = g.x - o.x;
      const zg = g.z - o.z;
      const X = all.map((q) => q.x - o.x);
      const Z = all.map((q) => q.z - o.z);
      const C = all.map((q) => q.c);
      let best = null;
      const n = all.length;
      for (let i = 0; i < n; i++)
        for (let j = i + 1; j < n; j++)
          for (let k = j + 1; k < n; k++) {
            if (!solve3(X, Z, C, i, j, k)) continue;
            const h = SOL.h;
            const a = SOL.a;
            const b = SOL.b;
            if (Math.abs(a) > 0.5 || Math.abs(b) > 0.5) continue;
            let worst = 0;
            for (let q = 0; q < n; q++) worst = Math.min(worst, C[q] + h + a * X[q] - b * Z[q]);
            const e = h + a * xg - b * zg;
            const feas = worst > -0.001;
            if (!best || (feas && !best.feas) || (feas === best.feas && (feas ? e < best.e - 1e-9 : worst > best.worst))) best = {e, h, a, b, feas, worst};
          }
      if (!best) break;
      const f = Math.min(1, 0.08 / Math.max(Math.abs(best.a), Math.abs(best.b), 1e-9)); // small-angle steps
      lastSettle = {it, feas: best.feas, worst: +best.worst.toFixed(4), a: +best.a.toFixed(4), b: +best.b.toFixed(4)};
      root.position.y += best.h * f;
      root.rotation.z += best.a * f;
      root.rotation.x += best.b * f;
      root.updateMatrixWorld(true);
      if (f === 1 && Math.abs(best.a) < 2e-4 && Math.abs(best.b) < 2e-4 && Math.abs(best.h) < 2e-4) break;
    }
    // exact touch after the small-angle steps
    root.position.y -= Math.min(...supports().filter((q) => !stanceOnly || q.wheel < 0 || stanceOnly[q.wheel]).map((q) => q.c));
    root.updateMatrixWorld(true);
  };
  const rearContactX = () => (robot.wheelLow(2).point.x + robot.wheelLow(3).point.x) / 2;

  const place = (S, o = {}) => {
    robot.pose(S, {...o, explode: 0});
    const floorY = S.floorY ?? 0;
    root.position.set(S.x, prevY ?? floorY + 0.45, (S.bz ?? 0) + (S.alt > 0.002 ? S.wz || 0 : 0)); // v3.1: wind drift
    root.rotation.set(0, 0, 0);
    root.updateMatrixWorld(true);
    if (S.alt > 0.002) {
      root.rotation.z = S.pitch * D2R;
      root.position.y = 0;
      root.updateMatrixWorld(true);
      root.position.y = floorY + S.alt - lowestRel();
    } else if (S.holdNose) {
      const x0 = rearContactX();
      root.rotation.z = S.pitch * D2R;
      root.updateMatrixWorld(true);
      if (S.pitch > 0.01) root.position.x = S.x + x0 - rearContactX();
      root.updateMatrixWorld(true);
      root.position.y -= Math.min(...supports().filter((q) => !q.front).map((q) => q.c));
    } else {
      if (prevRot) root.rotation.set(prevRot.x, 0, prevRot.z);
      root.updateMatrixWorld(true);
      // standing on wheels (drive, crouch, crawl): rest on the best-supporting tripod of the tyres in use
      stanceOnly = Array.isArray(S.lockWheels) && S.node === 'gait' ? S.lockWheels : ['drive', 'crouch'].includes(S.node) && !S.to ? [true, true, true, true] : null;
      settle();
      stanceOnly = null;
    }
    root.updateMatrixWorld(true);
    prevY = root.position.y;
    prevRot = S.alt > 0.002 || S.holdNose ? null : {x: root.rotation.x, z: root.rotation.z};
    lastSup = supports();
  };

  // wheels roll by the distance their contact moves along the rolling direction (unless locked); anything else is scrub
  const rollWheels = (S, reset) => {
    S.legs.forEach((l, i) => {
      const touching = lastSup && lastSup[i].c < 0.003 && S.alt < 0.002;
      const w = robot.wheelLow(i);
      if (!touching || reset) {
        prev[i] = touching ? w.point.clone() : null;
        return;
      }
      if (prev[i]) {
        const d = w.point.clone().sub(prev[i]);
        d.y = 0;
        const roll = up.clone().cross(w.axis).setY(0).normalize().multiplyScalar(LEGS[i].side);
        const along = d.dot(roll);
        const locked = Array.isArray(S.lockWheels) ? S.lockWheels[i] : S.lockWheels;
        if (!locked) l.wheel += along / P.wheelR;
        // scrub = sideways sliding of a free-rolling wheel (a locked crawl foot rolls across its tread instead)
        if (!locked && S.node !== 'gait') scrub += d.addScaledVector(roll, -along).length();
      }
      prev[i] = w.point.clone();
    });
  };

  const cg2 = () => {
    const g = cgWorld();
    return [g.x, g.z];
  };
  // the support polygon (legged-robot convention): everything touching (within 3 mm), plus, while crawling, every
  // foot the gait has in stance that is within 5 cm of the ground (a rigid robot without knees rocks on three of its
  // four stance feet; the fourth catches it)
  const grounded = (S) => {
    if (!lastSup || S.alt >= 0.002) return [];
    const st = Array.isArray(S.lockWheels) ? S.lockWheels : null;
    return lastSup.filter((q) => q.c < 0.003 || (st && q.wheel >= 0 && st[q.wheel] && q.c < 0.05));
  };

  // vertical contact forces from static equilibrium, then the torque each hip-pitch (J1) and roll (J2) servo holds
  const loads = (S) => {
    const lows = [0, 1, 2, 3].map((i) => robot.wheelLow(i));
    const thrustKg = S.legs.map((l) => (P.mass / 4) * (l.thr / P.hover) ** 2);
    const liftKg = thrustKg.reduce((s, t, i) => s + t * Math.abs(lows[i].axis.y), 0);
    const gs = grounded(S);
    const F = gs.length ? contactForces(gs.map((q) => [q.p.x, q.p.z]), cg2(), Math.max(0, P.mass + robot.payloadKg() - liftKg)) : [];
    const j1 = [];
    const j2 = [];
    for (let i = 0; i < 4; i++) {
      const k = gs.findIndex((q) => q.wheel === i);
      // a free-rolling wheel cannot carry a moment: its support force acts through the axle; a locked wheel (crawl
      // foot) is rigid with the arm, so the force acts at the real contact point
      const locked = Array.isArray(S.lockWheels) ? S.lockWheels[i] : !!S.lockWheels;
      const at = k >= 0 ? (locked ? gs[k].p : lows[i].centre.clone().setY(gs[k].p.y)) : null;
      const torque = ({o, a}) => {
        let tau = 0;
        if (k >= 0) tau += a.dot(at.clone().sub(o).cross(new V3(0, F[k] * G, 0)));
        tau += a.dot(robot.propCentre(i).sub(o).cross(lows[i].axis.clone().multiplyScalar(thrustKg[i] * G)));
        const armCg = robot.rollAxis(i).o.lerp(lows[i].centre, 0.8);
        tau += a.dot(armCg.sub(o).cross(new V3(0, -P.armMass * G, 0)));
        return (Math.abs(tau) / G) * 100;
      };
      j2.push(torque(robot.rollAxis(i)));
      j1.push(torque(robot.pitchAxis(i)));
    }
    return {j1, j2};
  };

  // balance: support polygon of everything touching, centre of gravity, signed margin (m)
  const support = (S) => {
    const contacts = grounded(S).map((q) => [q.p.x, q.p.z]);
    const hull = hull2(contacts);
    const cg = cg2();
    return {contacts, hull, cg, margin: margin(hull, cg)};
  };

  // for each leg: how far the CG is inside the triangle of the OTHER three tyres' contacts, and which way to move
  const liftGuard = () => {
    if (!lastSup) return null;
    const cg = cg2();
    return [0, 1, 2, 3].map((i) => {
      const tri = [0, 1, 2, 3].filter((j) => j !== i).map((j) => [lastSup[j].p.x, lastSup[j].p.z]);
      const cx = (tri[0][0] + tri[1][0] + tri[2][0]) / 3;
      const cz = (tri[0][1] + tri[1][1] + tri[2][1]) / 3;
      const n = Math.hypot(cx - cg[0], cz - cg[1]) || 1;
      // only lift a foot that is already unloaded: the other three must be touching (else the body would rock onto
      // them after the lift); until then report "not yet" and keep shifting toward them
      const touching = [0, 1, 2, 3].filter((j) => j !== i).every((j) => lastSup[j].c < 0.015); // a 1.5 cm rock is caught at once
      const m = margin(hull2(tri), cg);
      return {m: touching ? m : Math.min(m, -0.001), dir: [(cx - cg[0]) / n, (cz - cg[1]) / n]};
    });
  };

  const wheelieThrust = (S) => {
    const xr = rearContactX();
    const xcg = root.position.x;
    const xf = (robot.propCentre(0).x + robot.propCentre(1).x) / 2;
    const tv = ((P.mass + robot.payloadKg()) * Math.max(0, xcg - xr)) / Math.max(0.05, xf - xr);
    return tv / 2 / Math.cos(S.pitch * D2R);
  };

  return {
    place,
    rollWheels,
    loads,
    support,
    wheelieThrust,
    // standing supports only (a lifted, steeply tilted swing wheel is checked by the page's penetration probe)
    minClearance: (S) => {
      if (!lastSup) return 0;
      const st = S && Array.isArray(S.lockWheels) && S.node === 'gait' ? S.lockWheels : null;
      return Math.min(...lastSup.filter((q) => !st || q.wheel < 0 || st[q.wheel]).map((q) => q.c));
    },
    supports: () => lastSup,
    liftGuard,
    settleInfo: () => lastSettle,
    get scrub() {
      return scrub;
    },
    resetScrub() {
      scrub = 0;
    },
    resetY() {
      prevY = null;
      prevRot = null;
    },
  };
}
