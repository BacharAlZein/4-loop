import test from 'node:test';
import assert from 'node:assert/strict';
import {createPlanner, edgeCost, edgeEnergyWh} from '../planner.js';

const CTX = {batteryWh: 100, payloadKg: 0};
// A -(a1, 10 m drive)- B -(b1, 10 m drive)- C   and a longer way round  A -(c1, 30 m drive)- C
function graph() {
  const P = createPlanner();
  for (const [id, x] of [['A', 0], ['B', 10], ['C', 20]]) P.addNode(id, {floor: 0, x, z: 0, kind: 'room'});
  P.addEdge('a1', 'A', 'B', {len: 10, mode: 'drive'});
  P.addEdge('b1', 'B', 'C', {len: 10, mode: 'drive'});
  P.addEdge('c1', 'A', 'C', {len: 30, mode: 'drive'});
  return P;
}

test('plan picks the cheaper route', () => {
  const r = graph().plan('A', 'C', CTX);
  assert.deepEqual(r.path, ['A', 'B', 'C']);
  assert.deepEqual(r.edges, ['a1', 'b1']);
  assert.deepEqual(r.rejected, []);
});

test('a blocked edge is rejected with its reason and the other route is taken', () => {
  const P = graph();
  P.block('b1', 'stairs collapsed');
  const r = P.plan('A', 'C', CTX);
  assert.deepEqual(r.path, ['A', 'C']);
  assert.deepEqual(r.rejected, [{edge: 'b1', reason: 'stairs collapsed'}]);
  P.unblock('b1');
  assert.deepEqual(P.plan('A', 'C', CTX).path, ['A', 'B', 'C']);
});

test('hazard raises the cost until the other route wins', () => {
  const P = graph();
  P.addEdge('b1', 'B', 'C', {len: 10, mode: 'drive', hazard: 0.5}); // +5 s: 20 + 5 = 25 s < 30 s
  assert.deepEqual(P.plan('A', 'C', CTX).path, ['A', 'B', 'C']);
  P.addEdge('b1', 'B', 'C', {len: 10, mode: 'drive', hazard: 2}); // +20 s: 40 s > 30 s
  assert.deepEqual(P.plan('A', 'C', CTX).path, ['A', 'C']);
});

test('payload makes a fly edge cost more than the same edge unloaded', () => {
  const e = {len: 10, mode: 'fly'};
  assert.ok(edgeCost(e, {batteryWh: 100, payloadKg: 1.5}) > edgeCost(e, {batteryWh: 100, payloadKg: 0}));
  assert.ok(edgeEnergyWh(e, {batteryWh: 100, payloadKg: 1.5}) > edgeEnergyWh(e, {batteryWh: 100, payloadKg: 0}));
  const d = {len: 10, mode: 'drive'};
  assert.equal(edgeCost(d, {batteryWh: 100, payloadKg: 1.5}), edgeCost(d, {batteryWh: 100, payloadKg: 0}));
});

test('no route at all returns null (never loops)', () => {
  const P = graph();
  P.block('b1', 'fire 3 m');
  P.block('c1', 'door gap 0.9 m < footprint 1.03 m');
  assert.equal(P.plan('A', 'C', CTX), null);
  assert.equal(P.plan('A', 'Z', CTX), null); // unknown node
});

test('a route that needs more energy than the battery holds is rejected with reason "battery"', () => {
  const P = createPlanner();
  P.addNode('S', {floor: 0, x: 0, z: 0, kind: 'outside'});
  P.addNode('T', {floor: 2, x: 0, z: 0, kind: 'window'});
  P.addEdge('f1', 'S', 'T', {len: 200, mode: 'fly'}); // 200 s of hover ≈ 24 Wh
  const ok = P.plan('S', 'T', {batteryWh: 100, payloadKg: 0});
  assert.deepEqual(ok.path, ['S', 'T']);
  assert.ok(ok.energyWh > 15 && ok.energyWh < 40, `${ok.energyWh}`);
  assert.equal(P.plan('S', 'T', {batteryWh: 5, payloadKg: 0}), null);
  assert.ok(P.lastRejected().some((r) => r.reason === 'battery' && r.edge === 'f1'));
});

test('snapshot lists nodes, edges, the route and every blocked edge', () => {
  const P = graph();
  P.block('b1', 'fire 3 m');
  P.plan('A', 'C', CTX);
  const s = P.snapshot();
  assert.equal(s.nodes.length, 3);
  assert.equal(s.edges.length, 3);
  assert.deepEqual(s.route, ['A', 'C']);
  assert.deepEqual(s.rejected, [{edge: 'b1', reason: 'fire 3 m'}]);
});
