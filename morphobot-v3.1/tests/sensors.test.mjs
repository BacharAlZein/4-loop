import {test} from 'node:test';
import assert from 'node:assert/strict';
import {BATT, baro, battery, createBattery, createOdometry, floorOf, gnss, imu, odometry, positionSource} from '../sensors.js';

test('GNSS: 3D fix in the street, none inside', () => {
  const out = gnss(-9.5, -7.5, 3);
  assert.equal(out.fix, '3D');
  assert.ok(out.sats >= 12 && out.hdop < 1.2, JSON.stringify(out));
  const ins = gnss(-7.0, -7.5, 3);
  assert.equal(ins.fix, 'NONE');
  assert.ok(ins.sats <= 3);
});

test('barometer: one storey up is about 0.35 hPa and floor 1', () => {
  const a = baro(0, 1);
  const b = baro(3.0, 1);
  assert.ok(Math.abs(a.hPa - b.hPa - 0.35) < 0.03, `${a.hPa - b.hPa}`);
  assert.ok(Math.abs(b.alt - 3.0) < 0.25, `alt ${b.alt}`);
  assert.equal(floorOf(3.02), 1);
  assert.equal(floorOf(0.1), 0);
});

test('IMU rates from two attitudes 0.1 s apart', () => {
  const r = imu({roll: 2, pitch: 5, yaw: 0}, {roll: 1, pitch: 4, yaw: 0}, 0.1);
  assert.ok(Math.abs(r.p - 10) < 1e-9 && Math.abs(r.q - 10) < 1e-9 && r.r === 0);
});

test('odometry counts rolling wheels, not locked or flying ones', () => {
  const O = createOdometry();
  odometry(O, [0, 0, 0, 0], 0.1, true, false);
  const a = odometry(O, [1, 1, 1, 1], 0.1, true, false); // 1 rad in 0.1 s
  assert.ok(Math.abs(a.rpm[0] - (10 * 60) / (2 * Math.PI)) < 1e-6);
  assert.ok(Math.abs(a.dist - 0.2) < 1e-9, `dist ${a.dist}`);
  const b = odometry(O, [2, 2, 2, 2], 0.1, true, true);
  assert.ok(Math.abs(b.dist - 0.2) < 1e-9, 'locked: no distance');
});

test('battery: hover current ≈ hover power / pack voltage; voltage sags in flight', () => {
  const B = createBattery();
  const idle = battery(B, {thr: [0, 0, 0, 0], servoKgcm: Array(8).fill(1), driveW: 0, dt: 0.1});
  const B2 = createBattery();
  const fly = battery(B2, {thr: [0.55, 0.55, 0.55, 0.55], servoKgcm: Array(8).fill(1), driveW: 0, dt: 0.1});
  const want = 3900 / BATT.gPerW / 22.2;
  assert.ok(Math.abs(fly.I - want) / want < 0.15, `I ${fly.I} vs ${want}`);
  assert.ok(fly.V < idle.V, `V fly ${fly.V} idle ${idle.V}`);
  assert.ok(fly.usedMAh > idle.usedMAh);
});

test('position source follows the situation', () => {
  assert.equal(positionSource({mode: 'rescue', x: -9.5, alt: 0, node: 'drive'}, -7.5), 'GNSS');
  assert.equal(positionSource({mode: 'rescue', x: -3, alt: 0, node: 'gait'}, -7.5), 'LIDAR + LEG KINEMATICS');
  assert.equal(positionSource({mode: 'rescue', x: -1, alt: 2, node: 'air'}, -7.5), 'LIDAR + IMU + BARO');
  assert.equal(positionSource({mode: 'rescue', x: -5, alt: 0, node: 'drive'}, -7.5), 'ODOMETRY + LIDAR');
});

// ---------------------------------------------------------------- v3.0: heat
import {baroShift, batteryHeatW} from '../fire.js';

test('hot air shifts the barometer reading', () => {
  const cold = baro(9, 0, 0);
  const hot = baro(9, 0, 0.9);
  assert.ok(Math.abs(hot.hPa - cold.hPa - baroShift(0.9) / 100) < 1e-6, `${hot.hPa} vs ${cold.hPa}`);
  assert.ok(Math.abs(hot.alt - cold.alt) > 0.2);
});

test('heat draws extra battery power', () => {
  const args = {thr: [0, 0, 0, 0], servoKgcm: [0, 0, 0, 0], driveW: 0, dt: 1};
  const a = battery(createBattery(), args);
  const b = battery(createBattery(), {...args, heatW: batteryHeatW(0.8)});
  assert.ok(b.W > a.W && b.W - a.W < 20, `${a.W} → ${b.W}`);
});
