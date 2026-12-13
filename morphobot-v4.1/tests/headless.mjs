// headless mission run without rendering: LiDARs + map + planner + mission; the AI gates are simulated
// (TerrainNet always confirms, PersonNet fires when a victim is within 5 m in front with line of sight).
import {placeVictims, raycast, SITE, victimBox} from '../site.js';
import {createRobot, stepRobot, soc} from '../robotsim.js';
import {addFront, addTop, classify, createMap, CLS} from '../map.js';
import {scanFront, scanTop} from '../sensors.js';
import {createMission, tickMission} from '../mission.js';
import {rng} from '../lib.js';
import {heatAt, smokeDensity} from '../fire.js';
const seed = Number(process.argv[2] || 1), tmax = Number(process.argv[3] || 900);
const VIC = placeVictims(seed), VB = VIC.map(victimBox);
const R = createRobot(SITE.start), M = createMap(SITE), S = createMission(R, M, SITE), r = rng(5);
const DT = 1 / 60; let scan = 0, aiT = 0, last = '';
const hfov = 1.67;
for (let n = 0; n < tmax * 60 && !(S.done && R.node === 'drive' && !R.to); n++) {
  const floorY = R.node === 'air' ? R.floorY : R.y;
  const f = [Math.cos(R.yaw), -Math.sin(R.yaw)];
  const cam = [R.x + f[0] * 0.2, R.y + (R.node === 'crouch' ? 0.38 : 0.47), R.z + f[1] * 0.2];
  let ai = {gateT: 0.9, latchedT: true, gateP: 0, est: null, fresh: false};
  aiT += DT;
  if (aiT > 0.2) {
    aiT = 0; ai.fresh = true;
    for (const v of VIC) {
      const dx = v.x - cam[0], dz = v.z - cam[2], dy = v.base + 0.45 - cam[1], d = Math.hypot(dx, dy, dz);
      const ang = Math.atan2(-dz, dx) - R.yaw, a = Math.atan2(Math.sin(ang), Math.cos(ang));
      const vis = 1 - 0.6 * smokeDensity(cam[0], cam[1], cam[2], S.T); // haze shortens the useful range
      if (d < 6 * vis && Math.abs(a) < 0.8 && Math.abs(Math.atan2(dy, Math.hypot(dx, dz))) < 0.65) {
        const dir = [dx / d, dy / d, dz / d];
        const h = raycast(cam, dir, d + 0.5, VB);
        if (h && h.b && h.b.kind === 'victim') ai = {...ai, gateP: 0.9, est: {x: cam[0] + dir[0] * h.t, y: cam[1] + dir[1] * h.t, z: cam[2] + dir[2] * h.t, range: h.t}};
      }
    }
  }
  const heat = heatAt(R.x, (R.node === 'air' ? R.floorY + R.alt : R.y) + 0.45, R.z, S.T);
  R.extraW = 15 * heat;
  tickMission(S, DT, {ai, camY: cam[1] - floorY, camX: cam[0], camZ: cam[2], hfov, heat, smoke: (x, y, z) => smokeDensity(x, y, z, S.T)});
  stepRobot(R, DT, VB);
  scan += DT;
  if (scan >= 0.1) {
    scan = 0;
    const fy = R.node === 'air' ? R.floorY : R.y;
    const top = [R.x - f[0] * 0.11, R.y + (R.node === 'crouch' ? 0.42 : 0.52), R.z - f[1] * 0.11];
    const fr = [R.x + f[0] * 0.2, R.y + (R.node === 'crouch' ? 0.37 : 0.45), R.z + f[1] * 0.2];
    const smk = (x, y, z) => smokeDensity(x, y, z, S.T);
    addTop(M, top[0], top[2], scanTop(top, R.yaw, fy, VB, r, smk), top[1] - fy);
    addFront(M, fr[0], fr[2], scanFront(fr, R.yaw, fy, VB, r, smk), fr[1] - fy);
    classify(M);
  }
  if (process.env.TRACE && n % 120 === 0 && S.T > 60) console.log("   tr", S.T.toFixed(0), R.x.toFixed(2), R.z.toFixed(2), R.yaw.toFixed(2), R.node, R.v.toFixed(2), S.k, S.path?.length, R.bump?.kind);
  const st = `${S.state}|${S.phase}`;
  if (st !== last) { console.log(`${S.T.toFixed(1).padStart(6)} s  ${st.padEnd(40)} @ ${R.x.toFixed(1)},${R.z.toFixed(1)} alt ${R.alt.toFixed(2)} ${R.node}`); last = st; }
}
for (const e of S.events) console.log('  ev', e.t.toFixed(1), e.msg.slice(0, 150));
console.log('victims truth', VIC.map((v) => `${v.id} ${v.x},${v.z} ${v.label}`).join(' | '));
console.log('fire', S.heatMarks, 'marks, peak', S.heatPeak.toFixed(2), S.heatSecs.toFixed(0), 's warm');
console.log('found', S.victims.map((v) => `${v.id} ${v.x.toFixed(1)},${v.z.toFixed(1)}`).join(' | '), 'T', S.T.toFixed(0), 'soc', soc(R).toFixed(2), 'odo', R.odo.toFixed(0), 'flights', S.flights);
const cnt = {}; for (const c of M.cls) cnt[c] = (cnt[c] || 0) + 1; console.log('cls', cnt);
if (process.env.DBG) {
  const {buildCost, search} = await import('../planner.js');
  const {idx} = await import('../map.js');
  const C = buildCost(M); const c = idx(M, R.x, R.z);
  console.log('robot cell cls', M.cls[c], 'dG', C.dG[c], 'dL', C.dL[c]);
  const res = search(M, C, c, 0, {}); let fin = 0; for (let i = 0; i < res.g.length; i++) if (Number.isFinite(res.g[i])) fin++;
  console.log('reachable nodes', fin, 'start g', res.g[idx(M, SITE.start.x, SITE.start.z) * 2]);
}
if (process.env.DBG) {
  const {buildCost} = await import('../planner.js');
  const {idx} = await import('../map.js');
  const C = buildCost(M);
  for (let dz = -1.0; dz <= 1.01; dz += 0.1) {
    let row = '';
    for (let dx = -1.5; dx <= 1.51; dx += 0.1) { const i = idx(M, R.x + dx, R.z + dz); row += M.block[i] ? 'B' : M.cls[i] === 1 ? (C.dG[i] >= 0.42 ? ' ' : '·') : '?fcFW'[M.cls[i]]; }
    console.log(row);
  }
}
if (process.env.DBG) {
  const {idx} = await import('../map.js');
  const {SOLIDS} = await import('../site.js');
  for (const [dx, dz] of [[0, 0], [0.1, 0], [-0.4, 0]]) { const i = idx(M, R.x + dx, R.z + dz); console.log('cell', dx, dz, 'hi', M.hi[i], 'lo', M.lo[i], 'tallY', M.tallY[i], 'known', M.known[i]); }
  console.log('robot', R.x, R.z, R.y, R.node, 'boxes near', SOLIDS.filter((b) => R.x > b.min[0] - 0.3 && R.x < b.max[0] + 0.3 && R.z > b.min[2] - 0.3 && R.z < b.max[2] + 0.3).map((b) => b.kind + ' ' + b.min.map((v) => v.toFixed(2)) + ' ' + b.max.map((v) => v.toFixed(2))));
}
if (process.env.DOOR) {
  const {buildCost} = await import('../planner.js');
  const {idx} = await import('../map.js');
  const C = buildCost(M);
  for (let z = -3.0; z <= 1.6; z += 0.1) {
    let row = z.toFixed(1).padStart(5) + ' ';
    for (let x = -2.5; x <= 2.5; x += 0.1) { const i = idx(M, x, z); row += M.block[i] ? 'B' : M.cls[i] === 1 ? (C.dG[i] >= 0.5 ? (M.known[i] === 2 ? ' ' : ',') : '·') : '?fcFW'[M.cls[i]]; }
    console.log(row);
  }
}
if (process.env.DOOR) {
  const {idx} = await import('../map.js');
  for (const z of [-1.1, -0.9, -0.7]) for (const x of [-0.3, 0.2]) { const i = idx(M, x, z); console.log('cell', x, z, 'lo', M.lo[i].toFixed(3), 'hi', M.hi[i].toFixed(2), 'tallY', M.tallY[i].toFixed(2), 'known', M.known[i], 'cls', M.cls[i], 'blk', M.block[i]); }
}
if (process.env.REACH) {
  const {buildCost, search, landOK, airOK} = await import('../planner.js');
  const {idx} = await import('../map.js');
  const C = buildCost(M); const c = idx(M, R.x, R.z);
  const res = search(M, C, c, R.node === 'air' ? 1 : 0, {});
  let g0 = 0, g1 = 0, lo = 0, lr = 0;
  for (let i = 0; i < M.cls.length; i++) { if (Number.isFinite(res.g[2 * i])) g0++; if (Number.isFinite(res.g[2 * i + 1])) g1++; if (landOK(M, C, i)) { lo++; if (Number.isFinite(res.g[2*i])) lr++; } }
  console.log('reach ground', g0, 'air', g1, 'landOK cells', lo, 'reachable landOK', lr, 'robot dG', C.dG[c].toFixed(2), 'dA', C.dA[c].toFixed(2), 'dL', C.dL[c].toFixed(2), 'start g', res.g[idx(M, SITE.start.x, SITE.start.z) * 2]);
}
if (process.env.COV) {
  const {buildCost, search} = await import('../planner.js');
  const {idx, covIdx} = await import('../map.js');
  const C = buildCost(M); const c = idx(M, R.x, R.z);
  const res = search(M, C, c, R.node === 'air' ? 1 : 0, {});
  console.log('gainLeft', S.gainLeft);
  for (let z = SITE.z0 + 0.25; z < SITE.z1; z += 0.5) {
    let row = z.toFixed(1).padStart(5) + ' ';
    for (let x = SITE.x0 + 0.25; x < SITE.x1; x += 0.5) {
      const k = covIdx(M, x, z), i = idx(M, x, z);
      row += M.cam[k] ? (M.cls[i] === 4 ? 'W' : '-') : M.cls[i] === 4 ? 'w' : Number.isFinite(res.g[2 * i]) ? 'g' : Number.isFinite(res.g[2 * i + 1]) ? 'a' : M.known[i] ? 'k' : '?';
    }
    console.log(row);
  }
}
if (process.env.PT) {
  const {buildCost, search} = await import('../planner.js');
  const {idx} = await import('../map.js');
  const C = buildCost(M); const res = search(M, C, idx(M, R.x, R.z), R.node === 'air' ? 1 : 0, {});
  for (const [x, z] of JSON.parse(process.env.PT)) { const i = idx(M, x, z); console.log('pt', x, z, 'cls', M.cls[i], 'g0', res.g[2 * i]?.toFixed(1), 'g1', res.g[2 * i + 1]?.toFixed(1), 'dA', C.dA[i].toFixed(2), 'dG', C.dG[i].toFixed(2), 'noFly', M.noFly[i]); }
}
