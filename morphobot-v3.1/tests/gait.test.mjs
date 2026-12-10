import {test} from 'node:test';
import assert from 'node:assert/strict';
import {CRAWL, LEGS, P} from '../morph.js';
import {bodySpeed, createGait, gaitInitPose, legPhase, pickFoothold, SIDE, stanceDk, stepGait, swingPose} from '../gait.js';

const D2R = Math.PI / 180;
// run the gait from its start pose for n cycles, sampling every dt
function run(cycles, dt = 0.01, profileAt = null) {
  const G = createGait();
  const legs = LEGS.map((_, i) => ({j1: gaitInitPose(i, G.phi).k, j2: 90}));
  const samples = [];
  let x = 0;
  for (let t = 0; t < cycles * CRAWL.cycle; t += dt) {
    const hip = LEGS.map((l) => x + l.fx * P.ax);
    const r = stepGait(G, legs, dt, profileAt, hip);
    x += r.dx;
    samples.push({phi: G.phi, k: legs.map((l) => l.j1), r: legs.map((l) => l.j2), stance: r.stance, x});
  }
  return samples;
}

test('gait order: swings start RL, FL, RR, FR at 0, 1/4, 1/2, 3/4', () => {
  const starts = [];
  for (let k = 0; k < 4000; k++) {
    const phi = k / 4000;
    for (let i = 0; i < 4; i++) if (legPhase(i, phi).swing && !legPhase(i, phi - 1 / 4000).swing) starts.push([LEGS[i].name, Math.round(phi * 4) / 4]);
  }
  assert.deepEqual(starts, [['RL', 0], ['FL', 0.25], ['RR', 0.5], ['FR', 0.75]]);
});

test('never fewer than three feet down', () => {
  for (const s of run(2)) assert.ok(s.stance.filter(Boolean).length >= 3, `phi ${s.phi}`);
});

const TILT = (90 - CRAWL.roll0) * D2R;
test('same-side tyres never touch', () => {
  for (const s of run(2)) {
    for (const [f, r] of [[0, 2], [1, 3]]) {
      const gap = 2 * P.ax + P.L * Math.cos(TILT) * (Math.sin(s.k[f] * D2R) - Math.sin(s.k[r] * D2R));
      assert.ok(gap >= 0.49, `phi ${s.phi.toFixed(3)} ${LEGS[f].name}/${LEGS[r].name} ${gap.toFixed(3)}`);
    }
  }
});

test('swing lifts the wheel by CRAWL.lift degrees of roll from its stance roll', () => {
  const rmin = Math.min(...run(1).flatMap((s) => s.r));
  assert.ok(Math.abs(rmin - (CRAWL.roll0 - SIDE - CRAWL.lift)) < 0.5, `min roll ${rmin}`);
});

test('swinging roll servo stays under its rate', () => {
  const S = run(1, 0.002);
  let peak = 0;
  for (let j = 1; j < S.length; j++) for (let i = 0; i < 4; i++) peak = Math.max(peak, Math.abs(S[j].r[i] - S[j - 1].r[i]) / 0.002);
  assert.ok(peak <= CRAWL.swingRate + 1, `peak ${peak.toFixed(0)} deg/s`);
});

test('body speed 3.5-6 cm/s (v3.0: 3.5 s cycle)', () => {
  assert.ok(bodySpeed() >= 0.035 && bodySpeed() <= 0.06, `${bodySpeed()}`);
  const S = run(2);
  const v = S[S.length - 1].x / (2 * CRAWL.cycle);
  assert.ok(Math.abs(v - bodySpeed()) < 0.002, `measured ${v}`);
});

test('no-slip stance step (leg leaning out by the sprawl)', () => {
  const pivot = 0.235 * Math.cos(TILT) * Math.cos(20 * D2R) + 0.2 * Math.cos(TILT) + 0.029 * Math.sin(TILT);
  assert.ok(Math.abs(stanceDk(20, 0.01) - -(0.01 / pivot) / D2R) < 1e-9);
});

test('swing pose starts and ends on the ground', () => {
  assert.deepEqual(swingPose(0, 8, 32), {k: 8, r: CRAWL.roll0});
  const end = swingPose(1, 8, 32);
  assert.ok(Math.abs(end.k - 32) < 1e-9 && Math.abs(end.r - CRAWL.roll0) < 1e-9);
});

test('foothold avoids an edge', () => {
  const hipX = 0;
  const edgeX = hipX + P.L * Math.sin(32 * D2R);
  const profileAt = (x) => (x < edgeX ? 0 : 0.1);
  const k = pickFoothold(hipX, 32, profileAt, 20);
  const c = hipX + P.L * Math.sin(k * D2R);
  // a tyre touches at a point: keep the contact at least 1 cm from the edge
  assert.ok(c + 0.01 < edgeX || c - 0.01 > edgeX, `contact ${c.toFixed(3)} vs edge ${edgeX.toFixed(3)} (k ${k})`);
});

test('centre of gravity stays ≥ 10 mm inside the feet on the ground', async () => {
  const {hull2, margin} = await import('../stability.js');
  const G = createGait();
  const legs = LEGS.map((_, i) => ({j1: gaitInitPose(i, G.phi).k, j2: 90}));
  let worst = 1;
  for (let t = 0; t < 2 * CRAWL.cycle; t += 0.005) {
    const r = stepGait(G, legs, 0.005);
    let cx = 0;
    let cm = 1.9; // body at its centre, arms 0.5 kg at 0.8 of their length
    const feet = [];
    // 3D-faithful: feet under the leaning legs, the arms' own sideways motion counted in the CG
    let cz = 1.9 * r.bz;
    legs.forEach((l, i) => {
      const hx = LEGS[i].fx * P.ax;
      const lean = (90 - l.j2) * D2R * LEGS[i].side; // signed lean out (+z for a left leg)
      const wx = hx + P.L * Math.cos(Math.abs(lean)) * Math.sin(l.j1 * D2R);
      const wz = r.bz + LEGS[i].side * 0.1 + P.L * Math.sin(lean);
      cx += 0.5 * (hx + 0.8 * (wx - hx));
      cz += 0.5 * (r.bz + LEGS[i].side * 0.1 + 0.8 * P.L * Math.sin(lean));
      cm += 0.5;
      // the tyre touches on its inner tread edge when the leg leans out
      if (r.stance[i]) feet.push([wx, wz - LEGS[i].side * 0.02]);
    });
    worst = Math.min(worst, margin(hull2(feet), [cx / cm, cz / cm]));
  }
  assert.ok(worst >= 0.01, `min margin ${(worst * 1000).toFixed(1)} mm`);
});
