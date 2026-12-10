// v3.1 realism layer: seeded streams, the opening-measurement fix, and the models added for the realism items.
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {BOXES, obb} from '../building.js';
import {setSolids} from '../terrain.js';
import {createScanner, measure, sweep} from '../perception.js';
import {createRealism, gauss, REAL} from '../realism.js';

const BODY_H = 0.435;

test('same seed, same draws; different seed, different draws; streams independent', () => {
  const a = createRealism({on: true, seed: 42});
  const b = createRealism({on: true, seed: 42});
  const c = createRealism({on: true, seed: 43});
  const da = Array.from({length: 5}, () => a.lidar());
  assert.deepEqual(da, Array.from({length: 5}, () => b.lidar()));
  assert.notDeepEqual(da, Array.from({length: 5}, () => c.lidar()));
  // drawing from one stream does not shift another
  const d = createRealism({on: true, seed: 42});
  for (let i = 0; i < 100; i++) d.wind();
  assert.equal(d.lidar(), createRealism({on: true, seed: 42}).lidar());
});

test('gauss: mean 0, sigma 1', () => {
  const r = createRealism({on: true, seed: 7}).lidar;
  let s = 0;
  let s2 = 0;
  const n = 20000;
  for (let i = 0; i < n; i++) {
    const g = gauss(r);
    s += g;
    s2 += g * g;
  }
  assert.ok(Math.abs(s / n) < 0.03, `mean ${s / n}`);
  assert.ok(Math.abs(Math.sqrt(s2 / n) - 1) < 0.03, `sigma ${Math.sqrt(s2 / n)}`);
});

test('every new number carries an [A] or [S] tag and a source', () => {
  for (const [k, e] of Object.entries(REAL)) {
    assert.ok(e.tag === 'A' || e.tag === 'S', k);
    assert.ok(e.src && e.what, k);
  }
});

test('opening fix: a 1.40 m hole in a 0.2 m slab measures 1.40 ± 0.10 m (v3.0 read 1.16-1.20)', () => {
  const box = (x0, x1, y0, y1, kind = 'rubble') => obb([(x0 + x1) / 2, (y0 + y1) / 2, 0], [(x1 - x0) / 2, (y1 - y0) / 2, 1.3], [0, 0, 0], kind);
  for (const x of [-1.3, -1.0, -0.7]) {
    setSolids([box(-6, 0, 2.8, 3.0, 'floor'), box(1.4, 8, 2.8, 3.0, 'floor'), box(3.0, 8, 0, 1.0)]);
    const scn = createScanner();
    sweep(scn, {x: x - 0.11, y: BODY_H + 0.073, z: 0}, {x: x + 0.2, y: BODY_H, z: -0.014, pitch: 0}, Math.PI * 2);
    const m = measure(scn, 0);
    assert.ok(m.opening && Math.abs(m.opening.len - 1.4) <= 0.1, `at x ${x}: ${JSON.stringify(m.opening)}`);
  }
  setSolids(BOXES);
});

// ---- items 8–11
import {fspl, linkBudget, obstructions} from '../comms.js';
import {evidence} from '../evidence.js';
import {insarag} from '../report.js';
import {SCN, FLOOR} from '../building.js';

test('radio: free-space loss at 2.4 GHz and the COST 231 wall/floor count', () => {
  assert.ok(Math.abs(fspl(1) - 40.2) < 0.2); // ≈ 40 dB at 1 m, 2437 MHz
  assert.ok(Math.abs(fspl(10) - fspl(1) - 20) < 1e-9);
  const base = REAL.basePos.v;
  // in the street, in front of the door: clear line of sight
  const out = obstructions([SCN.door - 2, 0.4, 0], base);
  assert.equal(out.floors, 0);
  // deep inside floor 3: behind floor slabs and walls, link below the threshold most of the time
  const deep = linkBudget([8.6, 3 * FLOOR.h + 0.35, 0.1], base);
  assert.ok(deep.floors >= 1 && deep.rssi < linkBudget([SCN.door - 2, 0.4, 0], base).rssi - 20);
});

test('evidence: a person is confirmed, the decoy is not; CO2 gate is 2000 ppm [S]', () => {
  const v = {id: 'V3', x: 8.6, y: 9, z: 0.1};
  const e = evidence(v, 0.9, 1.2, 100, null);
  assert.ok(e.ok && e.ppm > REAL.co2Gate.v && e.score > REAL.evGate.v);
  const f = evidence({id: 'FP', x: -5, y: 6, z: 0}, 0.13, 1.2, 70, null);
  assert.ok(!f.ok && f.score < 0.3);
});

test('INSARAG report: L-n per live victim, G for the ground floor, hazards line', () => {
  const S = {mT: 180, report: {t: 180}, victims: [{id: 'V1', floor: 0, distDoor: 6.3, err: 0.5, t: 11, moving: true}, {id: 'V3', floor: 3, distDoor: 15.5, err: 1, t: 170, moving: true}], o2: {state: 'delivered'}, learned: {fire: true, stairs: true}, log: [], fpLog: [{}], comms: {rssi: -70, downs: 2, queue: []}};
  const L = insarag(S);
  assert.match(L[1], /VICTIMS L-2 D-0/);
  assert.match(L[2], /^L-1 FL G /);
  assert.match(L[3], /^L-2 FL 3 .*O2 LEFT/);
  assert.ok(L.some((l) => /HAZARDS: FIRE FL 3/.test(l)));
  assert.match(L[0], /1400–1403h/);
});
