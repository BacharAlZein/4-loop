// v5.0 headless mission run without rendering: LiDARs + map stack + planner + mission; the AI gates are simulated
// (TerrainNet always confirms, PersonNet fires when a victim is within 6 m in front with line of sight).
//   node tests/headless.mjs <seed> [tmax]        QUIET=1 → summary only     JSON=1 → one JSON line
import {placeVictims, raycast, SITE, STOREY, storeyOf, victimBox} from '../site.js';
import {createRobot, stepRobot, soc} from '../robotsim.js';
import {addFront, addTop, classifyAll, createMulti} from '../map.js';
import {scanFront, scanTop} from '../sensors.js';
import {coverage, createMission, tickMission} from '../mission.js';
import {rng} from '../lib.js';
import {heatAt, smokeDensity} from '../fire.js';

export function run(seed, tmax = 1500, opts = {}) {
  const VIC = placeVictims(seed);
  const VB = VIC.map(victimBox);
  const R = createRobot(SITE.start);
  const MM = createMulti(SITE);
  const S = createMission(R, MM, SITE);
  const r = rng(5 + seed);
  const DT = 1 / 60;
  let scan = 0;
  let aiT = 0;
  let last = '';
  const hfov = 1.67;
  const trace = [];
  const t0 = Date.now();
  for (let n = 0; n < tmax * 60 && !(S.done && R.node === 'drive' && !R.to); n++) {
    const f = [Math.cos(R.yaw), -Math.sin(R.yaw)];
    const cam = [R.x + f[0] * 0.2, R.y + (R.node === 'crouch' ? 0.38 : 0.47), R.z + f[1] * 0.2];
    let ai = {gateT: 0.9, latchedT: true, gateP: 0, est: null, fresh: false};
    aiT += DT;
    if (aiT > 0.2) {
      aiT = 0;
      ai.fresh = true;
      for (const v of VIC) {
        const dx = v.x - cam[0];
        const dz = v.z - cam[2];
        const dy = v.base + 0.45 - cam[1];
        const d = Math.hypot(dx, dy, dz);
        const ang = Math.atan2(-dz, dx) - R.yaw;
        const a = Math.atan2(Math.sin(ang), Math.cos(ang));
        const vis = 1 - 0.6 * smokeDensity(cam[0], cam[1], cam[2], S.T);
        if (d < 6 * vis && Math.abs(a) < 0.8 && Math.abs(Math.atan2(dy, Math.hypot(dx, dz))) < 0.65) {
          const dir = [dx / d, dy / d, dz / d];
          const h = raycast(cam, dir, d + 0.5, VB);
          if (h && h.b && h.b.kind === 'victim') ai = {...ai, gateP: 0.9, est: {x: cam[0] + dir[0] * h.t, y: cam[1] + dir[1] * h.t, z: cam[2] + dir[2] * h.t, range: h.t}};
        }
      }
    }
    const heat = heatAt(R.x, R.y + 0.45, R.z, S.T);
    R.extraW = 15 * heat;
    const camS = storeyOf(cam[1] - 0.47);
    tickMission(S, DT, {ai, camY: cam[1] - camS * STOREY.h, camX: cam[0], camZ: cam[2], camS, hfov, heat, smoke: (x, y, z) => smokeDensity(x, y, z, S.T)});
    if (opts.onTick) opts.onTick(S, R);
    stepRobot(R, DT, VB);
    scan += DT;
    if (scan >= 0.1) {
      scan = 0;
      const top = [R.x - f[0] * 0.11, R.y + (R.node === 'crouch' ? 0.42 : 0.52), R.z - f[1] * 0.11];
      const fr = [R.x + f[0] * 0.2, R.y + (R.node === 'crouch' ? 0.37 : 0.45), R.z + f[1] * 0.2];
      const smk = (x, y, z) => smokeDensity(x, y, z, S.T);
      addTop(MM, top[0], top[2], scanTop(top, R.yaw, VB, r, smk), top[1]);
      addFront(MM, fr, scanFront(fr, R.yaw, VB, r, smk));
      classifyAll(MM);
    }
    const st = `${S.state}|${S.phase}`;
    if (st !== last) {
      trace.push(`${S.T.toFixed(1).padStart(6)} s  ${st.padEnd(46)} @ ${R.x.toFixed(1)},${R.z.toFixed(1)} y ${R.y.toFixed(2)} ${R.node}`);
      last = st;
    }
  }
  const found = S.victims.map((v) => {
    const m = VIC.find((t) => t.storey === v.s && Math.hypot(t.x - v.x, t.z - v.z) < 1.0);
    return {...v, truth: m ? m.id : null};
  });
  return {
    seed,
    T: +S.T.toFixed(0),
    done: S.done,
    crash: !!R.crash,
    home: Math.hypot(R.x - SITE.start.x, R.z - SITE.start.z) < 0.6 && R.y < 0.05,
    found: found.filter((v) => v.truth).map((v) => v.truth),
    fp: found.filter((v) => !v.truth).length,
    rejected: S.rejected.length,
    soc: +soc(R).toFixed(2),
    flights: S.flights,
    cov: MM.floors.map((_, s) => +coverage(S, s).toFixed(2)),
    floors: S.floorNote,
    hidden: VIC.map((v) => `${v.id} ${v.label}`),
    wall: ((Date.now() - t0) / 1000).toFixed(0) + ' s',
    trace,
    events: S.events,
    S,
    R,
    MM,
  };
}

if (import.meta.url === `file:///${process.argv[1].replace(/\\/g, '/')}` || process.argv[1]?.endsWith('headless.mjs')) {
  const seed = Number(process.argv[2] || 1);
  const out = run(seed, Number(process.argv[3] || 1500));
  if (process.env.JSON) {
    const {trace, events, S, R, MM, ...rest} = out;
    console.log(JSON.stringify(rest));
  } else {
    if (!process.env.QUIET) {
      for (const l of out.trace) console.log(l);
      for (const e of out.events) console.log('  ev', e.t.toFixed(1), e.msg.slice(0, 170));
    }
    const {trace, events, S, R, MM, ...rest} = out;
    console.log(rest);
  }
}
