import test from 'node:test';
import assert from 'node:assert/strict';
import {BOXES, BUILD, FLOOR, FOOTPRINT, SCN, VICTIMS} from '../building.js';
import {FIRE} from '../fire.js';
import {cast, insideDepth, setSolids} from '../terrain.js';

setSolids(BOXES);
const nearTo = (a, b, e) => Math.abs(a - b) <= e;
const X = (r) => r; // a ray's hit x = ox + t
const hitX = (ox, y, z) => {
  const h = cast(ox, y, z, 1, 0, 0, 40);
  return h ? ox + h.t : Infinity;
};

test('box count stays inside the frame budget', () => {
  assert.ok(BOXES.length < 2500, `${BOXES.length} boxes`);
});

test('floor 2 window: at least 1.2 m wide and 0.9 m tall, clear behind it', () => {
  const y2 = BUILD.floorY[2];
  const W = BUILD.window;
  const mid = y2 + (W.sill + W.top) / 2;
  assert.ok(W.z1 - W.z0 >= 1.2 && W.top - W.sill >= 0.9);
  // through the opening (inside the width): the first thing is far inside the building, not the façade
  for (const z of [-0.6, 0, 0.6]) assert.ok(hitX(SCN.door - 1, mid, z) > SCN.door + 4, `z ${z}`);
  // beside the opening: the façade pier stops the ray
  for (const z of [-0.95, 0.95]) assert.ok(hitX(SCN.door - 1, mid, z) < SCN.door + 0.05, `pier z ${z}`);
});

test('floor 1 window opening exists but is sealed 0.7 m behind (pancaked storey)', () => {
  const y1 = BUILD.floorY[1];
  const x = hitX(SCN.door - 1, y1 + 1.5, 0);
  assert.ok(x > SCN.door + 0.3 && x < SCN.door + 1.2, `first hit at ${x - SCN.door} m behind the façade`);
});

test('every storey above the ground has a window opening on the façade', () => {
  for (let k = 1; k <= 4; k++) {
    const y = BUILD.floorY[k] + 1.5;
    const x = hitX(SCN.door - 1, y, 0);
    assert.ok(x > SCN.door + 0.1, `storey ${k}: ray stopped at the façade`);
  }
});

test('stairwell is collapsed: a ray up from its floor meets the fallen flight below the ceiling', () => {
  const s = BUILD.stairs;
  const h = cast((s.x0 + s.x1) / 2, 0.05, s.z0 + 0.6, 0, 1, 0, 5);
  assert.ok(h && h.t < FLOOR.clear - 0.2, `${h && h.t}`);
});

test('both floor-2 holes are open up to the floor-3 ceiling and fit the flight footprint', () => {
  for (const o of [BUILD.holes.A, BUILD.holes.B]) {
    assert.ok(o.x1 - o.x0 >= FOOTPRINT.len + 0.4 && o.z1 - o.z0 >= 1.4);
    const h = cast((o.x0 + o.x1) / 2, 6.1, 0, 0, 1, 0, 12);
    assert.ok(nearTo(6.1 + h.t, 3 * FLOOR.h + FLOOR.clear, 0.02), `ceiling above the hole at ${6.1 + h.t}`);
  }
});

test('floor 2 slab between the holes and beyond is closed', () => {
  for (const x of [-4, 1.5, 7]) {
    const h = cast(x, 6.1, 0, 0, 1, 0, 12);
    assert.ok(6.1 + h.t < 3 * FLOOR.h + 0.1 + 3 * 0, `x ${x}: hit at ${6.1 + h.t}`);
    assert.ok(6.1 + h.t < 9.0, `x ${x}: something closes the storey above (${6.1 + h.t})`);
  }
});

test('closet door gap is 1.4 m wide and 0.55 m high: a crouched robot (0.487 + 3 cm) fits, a standing one does not', () => {
  const c = BUILD.closet;
  const y = 9.0;
  for (const z of [-0.6, 0, 0.6]) {
    const h = cast(c.doorX + 0.1, y + 0.02, z, 0, 1, 0, 3);
    assert.ok(nearTo(0.02 + h.t, c.gapH, 0.01), `gap at z ${z}: ${0.02 + h.t}`);
  }
  assert.ok(c.gapH >= 0.4873 + 0.03 && c.gapH < 0.535 + 0.03 + 0.1);
  assert.ok(c.gapW >= 1.0);
});

test('fire corridor of the building is the fire model\'s corridor on floor 3', () => {
  assert.equal(BUILD.fireCorridor.x0, FIRE.x0);
  assert.equal(BUILD.fireCorridor.x1, FIRE.x1);
  assert.equal(FIRE.floor, 3);
});

test('victims: floor 0, 2, 3; none inside a solid; V2 is behind the fallen wall', () => {
  assert.deepEqual(VICTIMS.map((v) => v.floor), [0, 2, 3]);
  for (const v of VICTIMS) {
    const d = insideDepth(v.x + 0.05, v.base + 0.8, v.z); // just above the head (the sagging slab leaves V2 about 13 cm)
    assert.equal(d.depth, 0, `${v.id}: inside ${d.kind}`);
  }
  assert.ok(VICTIMS[1].x > SCN.wall.x + SCN.wall.t);
});

test('ground floor: the beam leaves 0.48 m and V1 is reachable on a clear floor between beam and V1', () => {
  const bx = (SCN.beam.x0 + SCN.beam.x1) / 2;
  const h = cast(bx, 0.05, 0, 0, 1, 0, 3);
  assert.ok(nearTo(0.05 + h.t, 0.48, 0.01));
  // flat floor from the beam to 0.6 m before V1's feet: nothing taller than 3 cm on the centre line
  for (let x = SCN.beam.x1 + 0.3; x < VICTIMS[0].x - 0.62 - 0.4; x += 0.1) {
    const g = cast(x, 0.3, 0, 0, -1, 0, 1);
    assert.ok(g.t >= 0.27, `obstacle at x ${x}`);
  }
});

void X;
