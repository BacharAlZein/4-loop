import test from 'node:test';
import assert from 'node:assert/strict';
import {clampSpeed, subSteps, SPEED_STOPS, nextStop} from '../speed.js';

test('clampSpeed holds 0.5..16', () => {
  assert.equal(clampSpeed(0.1), 0.5);
  assert.equal(clampSpeed(99), 16);
  assert.equal(clampSpeed(3.3), 3.3);
  assert.equal(clampSpeed(NaN), 1);
});

test('subSteps covers speed*dt in small physics steps (16x at 60 fps)', () => {
  const {n, h} = subSteps(16, 0.016);
  assert.ok(h <= 1 / 30 + 1e-12, `h ${h}`);
  assert.ok(n <= 8, `n ${n}`);
  assert.ok(Math.abs(n * h - 16 * 0.016) < 1e-9);
});

test('subSteps at 0.5x is one step', () => {
  const r = subSteps(0.5, 0.016);
  assert.equal(r.n, 1);
  assert.ok(Math.abs(r.h - 0.008) < 1e-9);
});

test('subSteps never exceeds a 1/30 s step even on a slow frame (sim slows instead)', () => {
  const {n, h} = subSteps(16, 0.05);
  assert.ok(h <= 1 / 30 + 1e-12);
  assert.ok(n * h <= 16 * 0.05 + 1e-9);
});

test('speed stops and stepping', () => {
  assert.deepEqual(SPEED_STOPS, [0.5, 1, 2, 4, 8, 16]);
  assert.equal(nextStop(1, 1), 2);
  assert.equal(nextStop(16, 1), 0.5); // wraps
  assert.equal(nextStop(1, -1), 0.5);
  assert.equal(nextStop(0.5, -1), 16);
  assert.equal(nextStop(3, 1), 4); // between stops goes to the next one up
});
