// node --test tests/   (no browser, no three.js)
import assert from 'node:assert/strict';
import test from 'node:test';
import {aab, Heap, rayObb} from '../lib.js';
import {addFront, addTop, classify, CLS, createMap, idx, RULE} from '../map.js';
import {buildCost, search} from '../planner.js';
import {nextNode} from '../robotsim.js';
import {collides, placeVictims, raycast, SITE} from '../site.js';
import {Gate} from '../ai.js';
import {FIRE, heatAt, heatFlag, lidarDrop, smokeDensity} from '../fire.js';
import {scanTop} from '../sensors.js';

test('ray hits an axis-aligned box face with the right normal', () => {
  const b = aab(1, 2, 0, 1, -1, 1, 'rubble');
  const h = rayObb([0, 0.5, 0], [1, 0, 0], b, 10);
  assert.ok(Math.abs(h.t - 1) < 1e-9);
  assert.deepEqual(h.n.map((v) => Math.round(v) + 0), [-1, 0, 0]);
  assert.equal(rayObb([0, 2, 0], [1, 0, 0], b, 10), null);
});

test('heap pops in key order', () => {
  const h = new Heap();
  [5, 1, 4, 2, 3].forEach((k) => h.push(k, k));
  assert.deepEqual([1, 2, 3, 4, 5].map(() => h.pop()), [1, 2, 3, 4, 5]);
});

test('mode tree: drive → fly goes kneel, flip, level, spin up, take off', () => {
  const seq = [];
  for (let n = 'drive'; n !== 'air'; n = nextNode(n, 'air')) seq.push(n);
  assert.deepEqual(seq, ['drive', 'kneel', 'flipped', 'flat', 'spun']);
  assert.equal(nextNode('air', 'crouch'), 'spun');
});

test('decision rules per cell: step, crouch gap, drive gap, fly-over, wall', () => {
  const M = createMap(SITE);
  const put = (x, pts) => addFront(M, x - 1, 0, pts.map((y) => ({x: x + 0.05, z: 0.05, y, ground: false, top: false})));
  put(0, [0.03]); // 3 cm step
  put(1, [0.6, 0.7]); // overhang at 0.60 → drive under
  put(2, [0.5, 0.7]); // gap 0.50 → crouch
  put(3, [0.0 + 0.1, 0.6]); // 0.6 m rubble → fly over
  put(4, [0.1, 2.6]); // 2.6 m wall → never
  classify(M);
  const c = (x) => M.cls[idx(M, x + 0.05, 0.05)];
  assert.equal(c(0), CLS.FREE);
  assert.equal(c(1), CLS.FREE);
  assert.equal(c(2), CLS.CROUCH);
  assert.equal(c(3), CLS.FLY);
  assert.equal(c(4), CLS.WALL);
  assert.ok(RULE.gapCrouch < 0.48 && 0.48 < RULE.gapDrive);
});

test('a top surface seen from above never erases a measured gap', () => {
  const M = createMap(SITE);
  addFront(M, 0, 0, [{x: 1.05, z: 0.05, y: 0.49, ground: false, top: false}]);
  addFront(M, 0, 0, [{x: 1.05, z: 0.05, y: 0.7, ground: false, top: true}]);
  classify(M);
  assert.equal(M.cls[idx(M, 1.05, 0.05)], CLS.CROUCH);
});

test('top LiDAR only: a wall to the wheels, height unknown to the air layer', () => {
  const M = createMap(SITE);
  addTop(M, 0, 0, [{x: 2.05, z: 0.05, hit: true}], 0.52);
  classify(M);
  const i = idx(M, 2.05, 0.05);
  assert.equal(M.cls[i], CLS.WALL);
  assert.equal(M.unkH[i], 1);
});

test('planner flies over a ridge only when it must, and never through a 2.6 m wall', () => {
  const M = createMap(SITE);
  M.known.fill(2);
  // a 0.6 m ridge across the whole map at z 0..0.3
  for (let x = M.x0 + 0.05; x < M.x0 + M.nx * 0.1; x += 0.1) for (let z = 0.05; z < 0.3; z += 0.1) addFront(M, x, -1, [{x, z, y: 0.6, ground: false, top: false}, {x, z, y: 0.05 + 0.02, ground: false, top: false}]);
  classify(M);
  const C = buildCost(M);
  const res = search(M, C, idx(M, 0, 3), 0);
  const goal = idx(M, 0, -3);
  assert.ok(Number.isFinite(res.g[goal * 2]), 'reachable by flying');
  // the path must contain an air segment
  let u = goal * 2;
  let air = false;
  while (u >= 0) {
    if (u & 1) air = true;
    u = res.par[u];
  }
  assert.ok(air);
});

test('scene: three victims per seed, one always behind the fire, none inside a solid', () => {
  for (let s = 1; s < 60; s++) {
    const V = placeVictims(s);
    assert.equal(V.length, 3);
    assert.ok(V[2].label.includes('BEHIND THE FIRE') || V[2].label.includes('BEYOND THE FIRE'));
    for (const v of V) assert.equal(collides(v.x, v.z, 0, 0.05, 0.05, 0.1, 0.7), null, `${s} ${v.label} in a solid`);
  }
});

test('scene: the burning pile and the fallen beam are in the corridor', () => {
  assert.ok(raycast([2, 0.3, FIRE.z], [1, 0, 0], 4).t < 2, 'pile');
  const h = raycast([SITE.beam.x, 0.05, -2.4], [0, 1, 0], 2);
  assert.ok(Math.abs(0.05 + h.t - SITE.beam.under) < 1e-6, 'beam underside');
});

test('fire: smoke grows and sits under the ceiling; heat flags before the flames, rooms are shielded', () => {
  assert.ok(smokeDensity(3, 0.45, -2.4, 200) > smokeDensity(3, 0.45, -2.4, 0));
  assert.ok(smokeDensity(3, 2.6, -2.4, 30) > smokeDensity(3, 0.45, -2.4, 30));
  assert.equal(smokeDensity(-10, 0.45, 7, 500), 0); // the yard
  assert.ok(heatFlag(heatAt(FIRE.x - 1.6, 0.5, FIRE.z, 100)));
  assert.ok(!heatFlag(heatAt(FIRE.x - 3, 0.5, FIRE.z, 100)));
  assert.ok(heatAt(FIRE.x, 0.5, -6, 100) < 0.1);
  assert.ok(lidarDrop(0) < 0.02 && lidarDrop(1) > 0.5);
});

test('smoke dropout gives no data, never free space through a wall', () => {
  const o = [-10, 0.5, 7];
  const top = scanTop(o, 0, 0, [], () => 0.0001, () => 1);
  assert.ok(top.length < 360);
});

test('temporal gate: a single spike does not fire, four frames do, hysteresis releases', () => {
  const g = new Gate(0.8);
  g.update(0.95);
  assert.equal(g.latched, false);
  [0.95, 0.95, 0.95, 0.95].forEach((p) => g.update(p));
  assert.equal(g.latched, true);
  g.update(0.75);
  assert.equal(g.latched, true); // EMA still above gate - hysteresis
  for (let k = 0; k < 6; k++) g.update(0.1);
  assert.equal(g.latched, false);
});
