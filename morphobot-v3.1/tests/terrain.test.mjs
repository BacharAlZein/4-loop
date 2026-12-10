import {test} from 'node:test';
import assert from 'node:assert/strict';
import {BOXES, FLOOR, obb, SCN} from '../building.js';
import {cast, groundAt, setSolids} from '../terrain.js';

const near = (a, b, e) => Math.abs(a - b) <= e;

test('cast hits a rotated box top', () => {
  // 0.4 x 0.2 x 0.4 box rotated 30 deg about z, centre at y 1: a vertical ray through the centre meets the top face
  setSolids([obb([0, 1, 0], [0.2, 0.1, 0.2], [0, 0, Math.PI / 6], 'rubble')]);
  const h = cast(0, 3, 0, 0, -1, 0, 10);
  assert.equal(h.ny, 1);
  assert.ok(near(3 - h.t, 1 + 0.1 / Math.cos(Math.PI / 6), 1e-3), `top at ${3 - h.t}`);
});

test('cast ignores skipKind', () => {
  setSolids([obb([0, 0.5, 0], [0.2, 0.5, 0.2], [0, 0, 0], 'victim')]);
  const h = cast(0, 2, 0, 0, -1, 0, 10, 'victim');
  assert.equal(h.kind, 'floor');
  assert.ok(near(h.t, 2, 1e-9));
});

test('beam gap 0.48', () => {
  setSolids(BOXES);
  const x = (SCN.beam.x0 + SCN.beam.x1) / 2;
  const h = cast(x, 0.05, 0, 0, 1, 0, 3);
  assert.equal(h.ny, -1);
  assert.ok(near(0.05 + h.t, 0.48, 0.005), `underside ${0.05 + h.t}`);
});

test('beam underside stays above crouch height across the robot width', () => {
  setSolids(BOXES);
  const x = (SCN.beam.x0 + SCN.beam.x1) / 2;
  for (const z of [-0.5, -0.25, 0.25, 0.5]) {
    const h = cast(x, 0.05, z, 0, 1, 0, 3);
    assert.ok(0.05 + h.t >= 0.465, `z ${z}: ${0.05 + h.t}`);
  }
});

test('block field heights and span', () => {
  setSolids(BOXES);
  const P = SCN.blockPieces;
  for (const [i, p] of P.entries()) {
    // piece top and the middle of the crack after it: the centre-line profile matches both wheel tracks
    const xs = [p.x];
    if (i + 1 < P.length) xs.push((p.x + p.d / 2 + P[i + 1].x - P[i + 1].d / 2) / 2);
    for (const x of xs) {
      if (x > SCN.blocks.x1) continue;
      const c = groundAt(x, 6.5, -0.014) - 6; // the block field is on floor 2
      for (const z of [-0.13, 0.13]) assert.ok(near(groundAt(x, 6.5, z) - 6, c, 0.015), `x ${x} z ${z}: ${groundAt(x, 6.5, z) - 6} vs ${c}`);
      assert.ok(c < 0.005 || (c >= 0.08 - 0.008 && c <= 0.12 + 0.008), `x ${x}: ${c}`);
    }
  }
});

test('both floor-2 holes are open up to the floor-3 ceiling', () => {
  setSolids(BOXES);
  for (const {x0, x1, z0, z1} of [SCN.holeA, SCN.holeB])
    for (let i = 0; i < 5; i++)
      for (let k = 0; k < 5; k++) {
        const x = x0 + 0.1 + ((x1 - x0 - 0.2) * i) / 4;
        const z = z0 + 0.1 + ((z1 - z0 - 0.2) * k) / 4;
        const h = cast(x, 6.5, z, 0, 1, 0, 10);
        assert.ok(!h || 6.5 + h.t > 11.7, `x ${x} z ${z} hit at ${h && 6.5 + h.t}`);
      }
});

test('debris heap closes the ground floor behind V1', () => {
  setSolids(BOXES);
  for (let y = 0.05; y <= 2.75; y += 0.1)
    for (let z = -0.6; z <= 0.6; z += 0.2) {
      const h = cast(-2.8, y, z, 1, 0, 0, 10, 'victim');
      assert.ok(h && -2.8 + h.t >= -2.3 && -2.8 + h.t <= 0.3, `y ${y.toFixed(2)} z ${z.toFixed(1)}: ${h && -2.8 + h.t}`);
    }
});

test('floor 2: landing zone, fallen wall and the sagging slab above it', () => {
  setSolids(BOXES);
  const Y = 6.0;
  for (let x = -7.3; x < -3.5; x += 0.2) for (const z of [-0.6, 0, 0.6]) assert.ok(near(groundAt(x, Y + 0.5, z), Y, 0.005), `x ${x} z ${z}`);
  const wx = SCN.wall.x + SCN.wall.t / 2;
  assert.ok(near(groundAt(wx, Y + 1, 0), Y + SCN.wall.h, 0.005), 'wall top');
  const up = cast(wx, Y + SCN.wall.h + 0.05, 0, 0, 1, 0, 3);
  assert.equal(up.ny, -1);
  assert.ok(near(Y + SCN.wall.h + 0.05 + up.t, Y + SCN.wall.h + SCN.sagOver, 0.01), `sag underside ${Y + SCN.wall.h + 0.05 + up.t}`);
  const hi = cast(2.0, Y + 1, 0, 0, 1, 0, 5);
  assert.ok(Y + 1 + hi.t >= 8.7, `ceiling at x 2.0: ${Y + 1 + hi.t}`);
});

test('ground floor under the slab reads the floor, not the slab', () => {
  setSolids(BOXES);
  assert.equal(groundAt(-4.0, 1.0, 0), 0);
});

test('insideDepth: how far a point is inside the nearest solid', async () => {
  const {insideDepth} = await import('../terrain.js');
  setSolids([obb([0, 1, 0], [0.5, 0.2, 0.5], [0, 0, 0], 'rubble')]);
  assert.ok(Math.abs(insideDepth(0, 1.15, 0).depth - 0.05) < 1e-9);
  assert.equal(insideDepth(0, 1.3, 0).depth, 0);
  assert.ok(Math.abs(insideDepth(0, -0.02, 2).depth - 0.02) < 1e-9, 'below the floor plane counts');
});
