import {test} from 'node:test';
import assert from 'node:assert/strict';
import {contactForces, hull2, margin} from '../stability.js';

test('square hull: centre margin 0.5, outside negative', () => {
  const h = hull2([[0, 0], [1, 0], [1, 1], [0, 1], [0.5, 0.5]]);
  assert.equal(h.length, 4);
  assert.ok(Math.abs(margin(h, [0.5, 0.5]) - 0.5) < 1e-12);
  assert.ok(Math.abs(margin(h, [1.2, 0.5]) + 0.2) < 1e-12);
});

test('two-point support has negative margin', () => {
  assert.ok(margin(hull2([[0, 0], [1, 0]]), [0.5, 0.3]) < 0);
});

test('tripod forces balance weight and moments', () => {
  const c = [[0.3, 0.13], [0.3, -0.13], [-0.3, -0.13]];
  const cg = [0.02, -0.01];
  const F = contactForces(c, cg, 3.9);
  assert.ok(Math.abs(F.reduce((a, b) => a + b) - 3.9) < 1e-9);
  assert.ok(Math.abs(F.reduce((s, f, i) => s + f * (c[i][0] - cg[0]), 0)) < 1e-9);
  assert.ok(Math.abs(F.reduce((s, f, i) => s + f * (c[i][1] - cg[1]), 0)) < 1e-9);
  assert.ok(F.every((f) => f >= 0));
});

test('symmetric four contacts share equally', () => {
  const F = contactForces([[1, 1], [1, -1], [-1, 1], [-1, -1]], [0, 0], 4);
  for (const f of F) assert.ok(Math.abs(f - 1) < 1e-9);
});
