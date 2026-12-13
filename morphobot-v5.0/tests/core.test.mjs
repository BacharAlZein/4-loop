// node --test tests/   (no browser, no three.js)
import assert from 'node:assert/strict';
import test from 'node:test';
import {aab, Heap, rayObb} from '../lib.js';
import {addFront, addFrontOn, addTop, addTopOn, classify, classifyAll, CLS, createMap, createMulti, idx, RULE, storeyOfHit} from '../map.js';
import {buildCost, gAt, search, shaftOK} from '../planner.js';
import {createRobot, nextNode, stepRobot} from '../robotsim.js';
import {collides, groundAt, placeVictims, raycast, SITE, STOREY, storeyOf} from '../site.js';
import {Gate} from '../ai.js';
import {FIRE, heatAt, heatFlag, lidarDrop, smokeDensity} from '../fire.js';
import {scanFront, scanTop} from '../sensors.js';
import {radioAt} from '../ops-link.js';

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
});

test('decision rules per cell: step, crouch gap, drive gap, fly-over, wall (flyMax 1.6 m under a ceiling)', () => {
  const M = createMap(SITE);
  const put = (x, pts) => addFrontOn(M, x - 1, 0, pts.map((y) => ({x: x + 0.05, z: 0.05, y, ground: false, top: false})));
  put(0, [0.03]);
  put(1, [0.6, 0.7]);
  put(2, [0.5, 0.7]);
  put(3, [0.1, 0.6]);
  put(4, [0.1, 2.4]);
  classify(M);
  const c = (x) => M.cls[idx(M, x + 0.05, 0.05)];
  assert.deepEqual([0, 1, 2, 3, 4].map(c), [CLS.FREE, CLS.FREE, CLS.CROUCH, CLS.FLY, CLS.WALL]);
  assert.ok(RULE.gapCrouch < 0.48 && 0.48 < RULE.gapDrive);
});

test('top LiDAR only: a wall to the wheels, height unknown to the air layer', () => {
  const M = createMap(SITE);
  addTopOn(M, 0, 0, [{x: 2.05, z: 0.05, hit: true}], 0.52);
  classify(M);
  const i = idx(M, 2.05, 0.05);
  assert.equal(M.cls[i], CLS.WALL);
  assert.equal(M.unkH[i], 1);
});

test('storeys: a return goes to the storey it belongs to (ceilings below, floors above)', () => {
  assert.equal(storeyOfHit(2.8, -1), 0); // ceiling of floor 0
  assert.equal(storeyOfHit(3.0, 1), 1); // floor 1 from above
  assert.equal(storeyOfHit(4.5, 0), 1); // a wall on floor 1
  assert.equal(storeyOfHit(0, 1), 0);
  assert.equal(storeyOf(6.0), 2);
  assert.equal(storeyOf(5.3), 1); // flying 2.3 m above floor 1
});

test('ceiling returns are not obstacles: indoor furniture under a ceiling stays FLY / FREE', () => {
  const MM = createMulti(SITE);
  // a 0.4 m box and the 2.8 m ceiling above the same cell, seen by the front LiDAR from floor 0
  addFront(MM, [-1, 0.45, 0.05], {pts: [{x: 0.05, y: 0.4, z: 0.05, ny: 0, plane: false}, {x: 0.05, y: 2.8, z: 0.05, ny: -1, plane: false}, {x: 1.05, y: 2.8, z: 0.05, ny: -1, plane: false}], cross: []});
  classifyAll(MM);
  const M = MM.floors[0];
  assert.equal(M.cls[idx(M, 0.05, 0.05)], CLS.FLY);
  assert.equal(M.ceilC[idx(M, 1.05, 0.05)], 1);
});

test('the building: four storeys, slabs hold the robot up, holes do not, the roof is closed', () => {
  assert.equal(STOREY.n, 4);
  assert.equal(groundAt(5, -6, 0.5), 0);
  assert.equal(groundAt(5, -6, 3.2), 3);
  assert.equal(groundAt(5, -6, 9.5), 9);
  const h = SITE.holes[0];
  assert.equal(groundAt((h.x0 + h.x1) / 2, (h.z0 + h.z1) / 2, 3.5), 0, 'hole in slab 1 over the hall');
  assert.equal(groundAt(0, 6, 9), 0, 'the yard');
  assert.ok(raycast([0, 10, -2], [0, 1, 0], 5).t < 2, 'roof above floor 3');
});

test('victims: one per storey, standing on its floor, none inside a solid', () => {
  for (let s = 1; s < 60; s++) {
    const V = placeVictims(s);
    assert.equal(V.length, STOREY.n);
    V.forEach((v, k) => {
      assert.equal(v.storey, k);
      assert.equal(v.base, k * STOREY.h);
      assert.equal(groundAt(v.x, v.z, v.base + 0.1), v.base, `${s} ${v.label} not on its floor`);
      assert.equal(collides(v.x, v.z, 0, 0.05, 0.05, v.base + 0.1, v.base + 0.7), null, `${s} ${v.label} in a solid`);
    });
  }
});

test('front LiDAR under the hall hole proves the slab is missing; the planner may then climb there', () => {
  const MM = createMulti(SITE);
  const h = SITE.holes[0];
  const cx = (h.x0 + h.x1) / 2;
  const cz = (h.z0 + h.z1) / 2;
  // stand under the hole and turn round once: vertical scans every 10°
  for (let a = 0; a < 360; a += 10) {
    const yaw = (a * Math.PI) / 180;
    const o = [cx + 0.2 * Math.cos(yaw), 0.45, cz - 0.2 * Math.sin(yaw)];
    addFront(MM, o, scanFront(o, yaw, [], null));
    const t = [cx, 0.52, cz];
    addTop(MM, t[0], t[2], scanTop(t, yaw, [], null), t[1]);
  }
  classifyAll(MM);
  const M1 = MM.floors[1];
  assert.equal(M1.cls[idx(M1, cx, cz)], CLS.DROP, 'no floor at the hole on floor 1');
  const C = buildCost(MM);
  assert.ok(shaftOK(C, 0, idx(M1, cx, cz)), 'wide enough to climb through');
  assert.ok(!shaftOK(C, 0, idx(M1, 4, -6)), 'no climbing through an unseen slab');
});

test('planner: from the yard, floor 1 is reached by flying up OUTSIDE the outline (open air known in advance)', () => {
  const MM = createMulti(SITE);
  const M0 = MM.floors[0];
  // the yard is mapped flat and free
  for (let z = 3.6; z < 8.8; z += 0.1) for (let x = -11.8; x < 11.8; x += 0.1) {
    const i = idx(M0, x, z);
    M0.known[i] = 2;
    M0.flrC[i] = 5;
  }
  M0.dirty = true;
  classifyAll(MM);
  const C = buildCost(MM);
  const res = search(MM, C, 0, idx(M0, -10, 7), 0);
  const tgt = idx(M0, 0, 5.6);
  assert.ok(Number.isFinite(gAt(res, 1, tgt, 1)), 'hover point outside floor 1');
  assert.ok(Number.isFinite(gAt(res, 3, tgt, 1)), 'and outside floor 3');
  assert.ok(!Number.isFinite(gAt(res, 1, idx(M0, 0, -2), 0)), 'but not into floor 1 (no opening seen yet)');
});

test('robot: drives on floor 1, falls through the hole if it drives over it', () => {
  const h = SITE.holes[0];
  const R = createRobot({x: h.x0 - 1.0, z: (h.z0 + h.z1) / 2, yaw: 0});
  R.y = 3;
  R.floorY = 3;
  R.cmd.v = 1;
  for (let k = 0; k < 120 && !R.crash; k++) stepRobot(R, 1 / 60, []);
  assert.ok(R.crash, 'fell');
  assert.equal(R.y, 0);
});

test('fire on floor 2: smoke grows, rises to floor 3, none on the ground floor; heat flags near it only', () => {
  const y2 = FIRE.y + 0.45;
  assert.ok(smokeDensity(FIRE.x + 2, y2, FIRE.z, 200) > smokeDensity(FIRE.x + 2, y2, FIRE.z, 0));
  assert.ok(smokeDensity(0, 9 + 2.4, -2, 400) > 0.2, 'floor 3 smoke-logged');
  assert.equal(smokeDensity(0, 0.45, -2, 400), 0);
  assert.equal(smokeDensity(-10, 6.45, 7, 500), 0, 'outside');
  assert.ok(heatFlag(heatAt(FIRE.x - 1.5, y2, FIRE.z, 100)));
  assert.ok(!heatFlag(heatAt(FIRE.x - 3.2, y2, FIRE.z, 100)));
  assert.equal(heatAt(FIRE.x, 0.45, FIRE.z, 100), 0, 'two floors down');
  assert.ok(lidarDrop(0) < 0.02 && lidarDrop(1) > 0.5);
});

test('radio (COST 231): strong in the yard, weaker through walls and floors', () => {
  const yard = radioAt(0, 0.5, 6);
  const f3 = radioAt(-7.6, 9.5, -7);
  assert.ok(yard.ok && yard.walls === 0 && yard.floors === 0);
  assert.ok(f3.dbm < yard.dbm - 30 && f3.floors >= 1);
});

test('temporal gate: a single spike does not fire, four frames do, hysteresis releases', () => {
  const g = new Gate(0.8);
  g.update(0.95);
  assert.equal(g.latched, false);
  [0.95, 0.95, 0.95, 0.95].forEach((p) => g.update(p));
  assert.equal(g.latched, true);
  g.update(0.75);
  assert.equal(g.latched, true);
  for (let k = 0; k < 6; k++) g.update(0.1);
  assert.equal(g.latched, false);
});
