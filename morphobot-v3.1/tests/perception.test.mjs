import {test} from 'node:test';
import assert from 'node:assert/strict';
import {BOXES, obb, SCN, VICTIMS, victimPts} from '../building.js';
import {groundAt, setSolids} from '../terrain.js';
import {createProfile, createScanner, decide, heightAt, measure, models, personConfidence, remember, sweep} from '../perception.js';

setSolids(BOXES);
const BODY_H = 0.435; // roll-axis plane above the floor in the drive pose
// scan with the drive-pose sensor offsets (robot.js anchors), body at x on a floor at floorY
function scanAt(x, floorY = 0, bodyH = BODY_H) {
  const scn = createScanner();
  const y = floorY + bodyH;
  sweep(scn, {x: x - 0.11, y: y + 0.073, z: 0}, {x: x + 0.2, y, z: -0.014, pitch: 0}, Math.PI * 2);
  return {scn, m: measure(scn, floorY)};
}
const ai = (m, imp) => ({...models(m, {conf: 0.03, vis: 0, d: 9}, 0, false), imp});

test('crouch before the beam', () => {
  const {m} = scanAt(SCN.beam.x0 - 0.2 - 0.85);
  const d = decide(m, models(m, {conf: 0.03, vis: 0, d: 9}, 0, false));
  assert.equal(d.action, 'CROUCH UNDER');
  assert.equal(d.near, true);
  assert.ok(Math.abs(m.gap - 0.48) < 0.01, `gap ${m.gap}`);
});

test('crawl before the blocks', () => {
  const {m} = scanAt(SCN.blocks.x0 - 0.38 - 0.2, 6.0);
  const d = decide(m, models(m, {conf: 0.03, vis: 0, d: 9}, 0, false));
  assert.equal(d.action, 'CRAWL');
  assert.ok(m.obs.h >= 0.08 && m.obs.h <= 0.125, `h ${m.obs.h}`);
  assert.equal(d.near, true);
});

test('blocks do not merge with the debris', () => {
  const {m} = scanAt(-2.8, 6.0);
  assert.ok(m.obs && m.obs.d1 < 1.0, `cluster ${JSON.stringify(m.obs)}`);
});

test('fly up at a debris wall under a ceiling opening (synthetic scene)', () => {
  const box = (x0, x1, y0, y1, kind = 'rubble') => obb([(x0 + x1) / 2, (y0 + y1) / 2, 0], [(x1 - x0) / 2, (y1 - y0) / 2, 1.3], [0, 0, 0], kind);
  setSolids([box(-6, -1.9, 2.8, 3.0, 'floor'), box(-0.3, 6, 2.8, 3.0, 'floor'), box(-0.3, 6, 0, 2.8)]);
  const {m} = scanAt(-0.3 - 0.8 - 0.2);
  setSolids(BOXES);
  const d = decide(m, ai(m, 0.9));
  assert.equal(d.action, 'FLY UP');
  assert.equal(d.near, true);
  assert.ok(m.opening && m.opening.len >= 1.19, `opening ${JSON.stringify(m.opening)}`);
});

test('scout at the wall', () => {
  const {m} = scanAt(SCN.wall.x - 0.58 - 0.2, 6.0);
  const d = decide(m, ai(m, 0.9));
  assert.equal(d.action, 'SCOUT');
  assert.equal(d.near, true);
  assert.ok(Math.abs(m.clearAbove - SCN.sagOver) < 0.03, `clearAbove ${m.clearAbove}`);
  assert.equal(m.opening, null);
});

test('flat sees the hole', () => {
  // flying 0.7 m over the 3rd floor (it climbed through hole A): the footprint over the opening edge is not flat, beyond it is
  assert.equal(scanAt(-0.4, 9.0, 0.95).m.flat, false);
  assert.equal(scanAt(0.8, 9.0, 0.95).m.flat, true);
});

test('person hidden, then seen from the wheelie', () => {
  const cam = (x, y, pitchDeg) => {
    const a = (pitchDeg * Math.PI) / 180;
    const f = [Math.cos(a), Math.sin(a) - 0.12, 0];
    const n = Math.hypot(...f);
    return {p: [x, y, 0.035], fwd: f.map((v) => v / n), up: [-Math.sin(a), Math.cos(a), 0], fovY: 64, aspect: 288 / 162};
  };
  const low = personConfidence(cam(SCN.wall.x - 0.6, 6.0 + 0.443, 0), victimPts(VICTIMS[1]), 0);
  const high = personConfidence(cam(SCN.wall.x - 0.57, 6.0 + 0.616, 30), victimPts(VICTIMS[1]), 0);
  assert.ok(low.conf < 0.4, `drive conf ${low.conf} vis ${low.vis}`);
  assert.ok(high.conf >= 0.8, `wheelie conf ${high.conf} vis ${high.vis}`);
});

test('profile memory matches the ground under the scan plane', () => {
  const prof = createProfile();
  for (const x of [-3.9, -3.6, -3.3]) remember(prof, scanAt(x, 6.0).scn, 6.0);
  let found = 0;
  const nearEdge = (x) => SCN.blockPieces.some((p) => Math.abs(x - (p.x - p.d / 2)) < 0.015 || Math.abs(x - (p.x + p.d / 2)) < 0.015);
  for (let i = 0; i < 20; i++) {
    const x = SCN.blocks.x0 + 0.02 + (i / 19) * (SCN.blocks.x1 - SCN.blocks.x0 - 0.04);
    const h = heightAt(prof, x);
    if (h === null || nearEdge(x)) continue;
    found++;
    assert.ok(Math.abs(h - groundAt(x, 6.5, -0.014)) < 0.012, `x ${x.toFixed(3)}: ${h} vs ${groundAt(x, 6.5, -0.014)}`);
  }
  assert.ok(found >= 12, `found ${found}/20`);
});

test('partial sweeps cover the revolution exactly once', () => {
  const scn = createScanner();
  const top = {x: -6, y: 0.508, z: 0};
  const front = {x: -5.8, y: 0.435, z: -0.014, pitch: 0};
  for (let k = 0; k < 6; k++) sweep(scn, top, front, (Math.PI * 2) / 6);
  const hits = Array.from({length: 360}, (_, i) => scn.F[i * 5 + 4]).filter(Boolean).length;
  assert.ok(hits > 300, `front returns ${hits}`);
});

// ---------------------------------------------------------------- v3.0: smoke
import {createDecisionFilter} from '../perception.js';
import {heatFlag} from '../fire.js';

test('LiDAR range noise of up to 8 cm moves a clean wall reading by less than 10 cm', () => {
  const clean = scanAt(SCN.wall.x - 1.3, 6.0).m;
  const scn = createScanner();
  const x = SCN.wall.x - 1.3;
  const y = 6.0 + BODY_H;
  let flip = 1;
  sweep(scn, {x: x - 0.11, y: y + 0.073, z: 0}, {x: x + 0.2, y, z: -0.014, pitch: 0}, Math.PI * 2, () => (flip = -flip) * 0.08);
  const noisy = measure(scn, 6.0);
  assert.ok(clean.obs && noisy.obs);
  assert.ok(Math.abs(noisy.obs.d0 - clean.obs.d0) < 0.1, `${clean.obs.d0} vs ${noisy.obs.d0}`);
});

test('decision filter: in thick smoke one odd sweep does not change the action, a sustained one does', () => {
  const f = createDecisionFilter();
  const D = (action) => ({action, branch: [], rules: {}, near: false});
  assert.equal(f.update(D('DRIVE'), 0, 0.5).action, 'DRIVE');
  assert.equal(f.update(D('BLOCKED'), 0.1, 0.5).action, 'DRIVE'); // one noisy sweep
  assert.equal(f.update(D('DRIVE'), 0.2, 0.5).action, 'DRIVE');
  assert.equal(f.update(D('BLOCKED'), 0.3, 0.5).action, 'DRIVE');
  assert.equal(f.update(D('BLOCKED'), 0.45, 0.5).action, 'DRIVE'); // 0.15 s so far
  assert.equal(f.update(D('BLOCKED'), 0.65, 0.5).action, 'BLOCKED'); // 0.35 s ≥ 0.3 s
});

test('decision filter: in clear air there is no delay', () => {
  const f = createDecisionFilter();
  const D = (action) => ({action, branch: [], rules: {}, near: false});
  f.update(D('DRIVE'), 0, 0);
  assert.equal(f.update(D('CRAWL'), 0.05, 0).action, 'CRAWL');
});

test('smoke lowers the person detector confidence for the same view', () => {
  const cam = {p: [7.0, 6.45, 0.035], fwd: [0.99, -0.1, 0], up: [0.1, 0.99, 0], fovY: 64, aspect: 288 / 162};
  const clear = personConfidence(cam, victimPts(VICTIMS[1]), 0, 1);
  const smoky = personConfidence(cam, victimPts(VICTIMS[1]), 0, 0.2);
  assert.ok(smoky.conf < clear.conf, `${smoky.conf} vs ${clear.conf}`);
});

test('heat flag at 0.35', () => {
  assert.equal(heatFlag(0.34), false);
  assert.equal(heatFlag(0.35), true);
});
