import {test} from 'node:test';
import assert from 'node:assert/strict';
import {TEX, TEX_SIZE_M} from '../textures.js';

test('six sets, three JPEG maps each, within the size budget', () => {
  const sets = ['plaster', 'concrete', 'blocks', 'debris', 'tiles', 'asphalt'];
  assert.deepEqual(Object.keys(TEX).sort(), [...sets].sort());
  let total = 0;
  for (const s of sets) {
    assert.ok(TEX_SIZE_M[s] > 0.3 && TEX_SIZE_M[s] < 6, `tile size ${s}`);
    for (const m of ['map', 'normal', 'arm']) {
      const uri = TEX[s][m];
      assert.ok(uri.startsWith('data:image/jpeg;base64,'), `${s}.${m}`);
      const bytes = Buffer.from(uri.slice(23, 40), 'base64');
      assert.equal(bytes[0], 0xff);
      assert.equal(bytes[1], 0xd8);
      total += uri.length;
    }
  }
  assert.ok(total <= 6.5e6, `total ${(total / 1e6).toFixed(2)} MB`);
});
