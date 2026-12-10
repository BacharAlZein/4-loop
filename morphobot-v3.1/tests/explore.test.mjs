import test from 'node:test';
import assert from 'node:assert/strict';
import {BOXES, BUILD, SCN, VICTIMS} from '../building.js';
import {setSolids} from '../terrain.js';
import {createScanner, sweep} from '../perception.js';
import {createPlanner} from '../planner.js';
import {fitReason, learnFire, learnHole, learnStairs, learnWindow, seedPlan, stairsFilled, windowFit, NODE} from '../explore.js';
import {canRelease, createOxygen, hoverScale, release} from '../oxygen.js';

const CTX = {batteryWh: 100, payloadKg: 0.8};
// a scan from a flying robot: body centre at (x, yb), the sensors at their drive-pose offsets
function scanAt(x, yb, floorSolids = BOXES) {
  setSolids(floorSolids);
  const scn = createScanner();
  sweep(scn, {x: x - 0.11, y: yb + 0.073, z: 0}, {x: x + 0.2, y: yb, z: -0.014, pitch: 0}, Math.PI * 2);
  setSolids(BOXES);
  return scn;
}

test('fitReason: names the narrow gap and the footprint it must fit', () => {
  assert.equal(fitReason(0.9, 'door gap', 1.03), 'door gap 0.90 m < footprint 1.03 m');
  assert.equal(fitReason(1.5, 'door gap', 1.03), null);
});

test('stairwell: rubble just inside the breach reads as collapsed; an empty stairwell does not', () => {
  const st = BUILD.stairs;
  assert.equal(stairsFilled(scanAt(-4.0, 0.5), st).collapsed, true);
  const emptied = BOXES.filter((b) => !(b.min[2] < -1.6 && b.max[0] > st.x0 - 0.1 && b.min[0] < st.x1 + 0.1 && b.max[1] < 3 && b.kind !== 'wall'));
  const r = stairsFilled(scanAt(-4.0, 0.5, emptied), st);
  assert.equal(r.collapsed, false, JSON.stringify(r));
});

test('window fit from the street: floor 2 is clear, floor 1 is sealed 0.7 m behind the glass line', () => {
  const w2 = windowFit(scanAt(-8.8, 6.0 + 1.05), SCN.door);
  assert.ok(w2.width >= 1.4 && w2.height >= 1.4 && w2.depth > 3, JSON.stringify(w2));
  assert.equal(w2.fits, true);
  const w1 = windowFit(scanAt(-8.8, 3.0 + 1.05), SCN.door);
  assert.equal(w1.fits, false);
  assert.ok(w1.depth < 1.2, JSON.stringify(w1));
  assert.match(w1.reason, /debris .* behind window/);
});

test('seeded plan: the stairwell route is chosen first, then the outside route once the stairs are known to be collapsed', () => {
  const P = createPlanner();
  seedPlan(P);
  const first = P.plan(NODE.HALL, NODE.V3, CTX);
  assert.ok(first.edges.includes('e_stairs'), first.edges.join());
  learnStairs(P, {collapsed: true, hits: 12});
  const second = P.plan(NODE.HALL, NODE.V3, CTX);
  assert.ok(!second.edges.includes('e_stairs'));
  assert.ok(second.path.includes(NODE.STREET), second.path.join());
  assert.ok(second.rejected.some((r) => r.edge === 'e_stairs' && r.reason === 'stairs collapsed'));
});

test('window 3 with fire is rejected with its reason; the route goes through window 2', () => {
  const P = createPlanner();
  seedPlan(P);
  learnStairs(P, {collapsed: true, hits: 12});
  learnWindow(P, 1, {fits: false, reason: 'debris 0.70 m behind window', width: 1.5, height: 1.5, depth: 0.7});
  learnWindow(P, 3, {fits: false, reason: 'fire at window · smoke 0.45', width: 1.5, height: 1.5, depth: 6});
  const r = P.plan(NODE.STREET, NODE.V3, CTX);
  assert.ok(r.path.includes(NODE.WIN2) && !r.path.includes(NODE.WIN3) && !r.path.includes(NODE.WIN1), r.path.join());
  assert.ok(r.rejected.some((x) => x.reason.includes('fire')));
});

test('hole A leads into the fire: once the heat is known the route uses hole B, and B is not blocked', () => {
  const P = createPlanner();
  seedPlan(P);
  learnStairs(P, {collapsed: true, hits: 12});
  learnWindow(P, 3, {fits: false, reason: 'fire at window · smoke 0.45', width: 1.5, height: 1.5, depth: 6});
  learnHole(P, 'A', {fits: true, len: 1.6}, 0.35);
  learnHole(P, 'B', {fits: true, len: 1.4}, 0.1);
  learnFire(P, {heat: 0.6, dist: 2.0});
  const r = P.plan(NODE.F2L, NODE.V3, CTX);
  assert.ok(r.edges.includes('e_hb_up') && !r.edges.includes('e_ha_up'), r.edges.join());
  assert.ok(P.snapshot().rejected.some((x) => /fire/.test(x.reason)));
});

test('a hole too short for the flight footprint is rejected with its reason', () => {
  const P = createPlanner();
  seedPlan(P);
  learnHole(P, 'B', {fits: false, len: 0.9, reason: fitReason(0.9, 'hole B', 1.19)}, 0.1);
  assert.ok(P.snapshot().rejected.some((x) => x.edge === 'e_hb_up' && x.reason === 'hole B 0.90 m < footprint 1.19 m'));
});

test('oxygen: carried at the start, released only next to V3, mass leaves with it', () => {
  const O = createOxygen();
  assert.equal(O.state, 'carried');
  assert.equal(canRelease(O, {x: 3, floor: 3, personConf: 0.9, victimId: 'V3'}), false); // far away
  assert.equal(canRelease(O, {x: VICTIMS[2].x - 0.4, floor: 3, personConf: 0.9, victimId: 'V3'}), false); // too close: its tyres would be on the victim's legs
  assert.equal(canRelease(O, {x: VICTIMS[2].x - 1.3, floor: 3, personConf: 0.9, victimId: 'V3'}), true);
  assert.equal(canRelease(O, {x: VICTIMS[2].x - 1.3, floor: 3, personConf: 0.5, victimId: 'V3'}), false); // not sure it is a person
  assert.equal(canRelease(O, {x: VICTIMS[1].x - 0.6, floor: 2, personConf: 0.9, victimId: 'V2'}), false); // wrong victim
  assert.equal(release(O, {x: 3, floor: 3, personConf: 0.9, victimId: 'V1'}), false); // refused: still carried
  assert.equal(O.state, 'carried');
  assert.equal(release(O, {x: VICTIMS[2].x - 1.3, floor: 3, personConf: 0.9, victimId: 'V3'}), true);
  assert.equal(O.state, 'delivered');
});

test('payload raises the hover thrust of each leg by at least 3 %; it is gone after the release', () => {
  const O = createOxygen();
  const loaded = hoverScale(O);
  assert.ok(loaded >= 1.03 && loaded < 1.3, `${loaded}`);
  release(O, {x: VICTIMS[2].x - 1.3, floor: 3, personConf: 0.9, victimId: 'V3'});
  assert.equal(hoverScale(O), 1);
});
