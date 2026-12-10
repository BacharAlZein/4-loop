import test from 'node:test';
import assert from 'node:assert/strict';
import {FIRE, smokeDensity, heatAt, camVisibility, lidarNoise, baroShift, batteryHeatW} from '../fire.js';

const Y3 = 3 * 3.0 + 1.0; // a metre above the floor-3 slab
const at = (dx) => [FIRE.sourceX + dx, Y3, FIRE.sourceZ];

test('smoke thickens with time', () => {
  assert.ok(smokeDensity(...at(2), 100) > smokeDensity(...at(2), 5));
  assert.ok(smokeDensity(...at(2), 0) >= 0 && smokeDensity(...at(2), 1e4) <= 1);
});

test('smoke is thinner farther from the source', () => {
  assert.ok(smokeDensity(...at(1), 60) > smokeDensity(...at(6), 60));
});

test('smoke leaks only a little below the fire floor', () => {
  assert.ok(smokeDensity(FIRE.sourceX, 3.0 + 1, FIRE.sourceZ, 100) < smokeDensity(...at(0), 100) * 0.35);
});

test('lidar noise is bounded by 0.08 m for any density', () => {
  for (const d of [0, 0.25, 0.5, 1]) for (const r of [0, 0.5, 1]) assert.ok(lidarNoise(d, r) >= 0 && lidarNoise(d, r) <= 0.08 + 1e-12);
  assert.equal(lidarNoise(0, 1), 0);
});

test('camera visibility is 1 in clear air and falls with smoke', () => {
  assert.equal(camVisibility(0), 1);
  assert.ok(camVisibility(1) < 0.2 && camVisibility(1) > 0);
  assert.ok(camVisibility(0.5) < camVisibility(0.2));
});

test('heat is 0 outside the fire floor and peaks at the source', () => {
  assert.equal(heatAt(FIRE.sourceX, 1, FIRE.sourceZ, 50), 0); // ground floor
  assert.equal(heatAt(FIRE.sourceX, 6.5, FIRE.sourceZ, 50), 0); // floor 2
  assert.ok(heatAt(...at(0), 50) > 0.9);
  assert.ok(heatAt(...at(0), 50) > heatAt(...at(3), 50));
  assert.ok(heatAt(...at(9), 50) < 0.05);
});

test('barometer shift and battery heat draw are monotonic in heat', () => {
  assert.ok(baroShift(0.8) > baroShift(0.2) && baroShift(0) === 0);
  assert.ok(batteryHeatW(0.8) > batteryHeatW(0.2) && batteryHeatW(0) === 0);
});

test('fire bounds lie on floor 3 and contain the source', () => {
  assert.equal(FIRE.floor, 3);
  assert.ok(FIRE.x0 < FIRE.sourceX && FIRE.sourceX < FIRE.x1 && FIRE.z0 < FIRE.sourceZ && FIRE.sourceZ < FIRE.z1);
});
