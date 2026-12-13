// v5.0 → Ground Station link (Instruction.md §3). The simulated robot talks to the ops server (ops/server.mjs, its
// own port, default 8766) the way the Pi 5 would over Wi-Fi [A]:
//   up   : telemetry 4 Hz, the robot's own maps every 2 s (changed storeys only, run-length encoded), a camera frame
//          every second, the mission log, victim reports with a camera still (store-and-forward while the link is down)
//   down : operator commands (with the operator's name) and teleop keys, acknowledged when received
// The RADIO is modelled (v3.1 numbers): base station on a 2 m mast at the start point, free-space loss + COST 231
// multi-wall (6.9 dB per heavy wall, 18.3 dB·n^((n+2)/(n+1)−0.46) for n floors) + 4 dB slow fading. Below −85 dBm the
// link is down: nothing goes up, commands do not arrive (no ack), the robot carries on by itself.
// Failsafes [A]: link down > 3 s while driven by hand → back to autonomous; paused and link down > 30 s → resume.
import {rayObb, gauss, rng} from './lib.js';
import {SITE, SOLIDS, STOREY} from './site.js';
import {COV, covIdx} from './map.js';
import {log} from './mission.js';

export const RADIO = {txDbm: 19, antDbi: 7, rxMin: -85, wallDb: 6.9, floorDb: 18.3, shadowDb: 4, shadowTau: 3, mast: 2.0};
const WALLS = SOLIDS.filter((b) => b.kind === 'wall' || b.kind === 'floor');

export function radioAt(x, y, z, shadow = 0) {
  const b = [SITE.start.x, RADIO.mast, SITE.start.z];
  const d = Math.hypot(x - b[0], y - b[1], z - b[2]);
  const dir = [(x - b[0]) / d, (y - b[1]) / d, (z - b[2]) / d];
  let walls = 0;
  let floors = 0;
  for (const w of WALLS) {
    if (!rayObb(b, dir, w, d)) continue;
    if (w.kind === 'floor') floors++;
    else walls++;
  }
  const fspl = 20 * Math.log10(Math.max(d, 1)) + 40.05; // 2.4 GHz
  const fl = floors ? RADIO.floorDb * floors ** ((floors + 2) / (floors + 1) - 0.46) : 0;
  const dbm = RADIO.txDbm + RADIO.antDbi - fspl - walls * RADIO.wallDb - fl + shadow;
  return {dbm, ok: dbm >= RADIO.rxMin, walls, floors, d};
}

// run-length encode bytes as (count, value) pairs → base64
function rle(bytes) {
  const out = [];
  for (let i = 0; i < bytes.length; ) {
    const v = bytes[i];
    let n = 1;
    while (i + n < bytes.length && bytes[i + n] === v && n < 255) n++;
    out.push(n, v);
    i += n;
  }
  let s = '';
  const u = Uint8Array.from(out);
  for (let i = 0; i < u.length; i += 8192) s += String.fromCharCode.apply(null, u.subarray(i, i + 8192));
  return btoa(s);
}
// one byte per 0.1 m cell: class (3 bits) | searched by camera (bit 3) | heat felt 0-3 (bits 4-5) | no-go (bit 6)
export function packMap(M) {
  const out = new Uint8Array(M.nx * M.nz);
  for (let i = 0; i < out.length; i++) {
    const x = M.x0 + ((i % M.nx) + 0.5) * 0.1;
    const z = M.z0 + (Math.floor(i / M.nx) + 0.5) * 0.1;
    const c = covIdx(M, x, z);
    const h = M.heat[i];
    const heat = h >= 0.6 ? 3 : h >= 0.35 ? 2 : h >= 0.15 ? 1 : 0;
    const nogo = M.block[i] && M.noFly[i] && M.noLand[i];
    out[i] = M.cls[i] | (c >= 0 && M.cam[c] ? 8 : 0) | (heat << 4) | (nogo ? 64 : 0);
  }
  return out;
}
void COV;

export function createOpsLink(opts = {}) {
  const Q = new URLSearchParams(location.search);
  const cfg = Q.get('ops');
  const L = {
    enabled: cfg !== 'off' && cfg !== '0',
    base: cfg && cfg.includes(':') ? `http://${cfg}` : `http://${location.hostname || 'localhost'}:${cfg && /^\d+$/.test(cfg) ? cfg : 8766}`,
    server: false, // the ops server answered
    radio: {dbm: 0, ok: true, walls: 0, floors: 0},
    downFor: 0,
    queue: [], // victim reports waiting for the link
    tele: {keys: {}, at: 0, operator: null},
    taps: [],
    mission: null,
    sent: {tel: 0, map: 0, frame: 0, ev: 0, radio: 0},
    mapVer: {},
    shadow: 0,
    r: rng(991),
    errors: 0,
  };
  const post = async (route, body) => {
    if (!L.enabled) return null;
    try {
      const r = await fetch(`${L.base}/api/robot/${route}`, {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body), keepalive: route !== 'frame'});
      L.server = r.ok;
      L.errors = 0;
      return r.ok ? r.json() : null;
    } catch {
      L.errors++;
      L.server = false;
      return null;
    }
  };
  let es = null;
  L.start = async (seed) => {
    if (!L.enabled) return;
    L.mapVer = {};
    L.sent = {tel: 0, map: 0, frame: 0, ev: 0, radio: 0};
    L.queue = [];
    const r = await post('hello', {seed, version: 'v5.0', storeys: STOREY.n, site: {name: SITE.name, x0: SITE.x0, x1: SITE.x1, z0: SITE.z0, z1: SITE.z1, foot: SITE.foot, start: SITE.start}});
    L.mission = r?.mission ?? null;
    if (!es) {
      es = new EventSource(`${L.base}/api/robot/commands`);
      es.addEventListener('cmd', (e) => {
        const c = JSON.parse(e.data);
        if (!L.radio.ok) return; // the modelled radio did not carry it: no ack
        opts.onCommand?.(c);
        post('ack', {id: c.id, status: 'received'});
      });
      es.addEventListener('teleop', (e) => {
        const t = JSON.parse(e.data);
        if (!L.radio.ok) return;
        const keys = {};
        for (const [k, v] of Object.entries(t.keys || {})) if (v === 'tap') L.taps.push(k);
          else keys[k] = v;
        L.tele = {keys: t.stop ? {} : keys, at: performance.now(), operator: t.operator};
      });
    }
  };
  // the operator's held keys, or nothing if they stopped arriving (dead man: 0.5 s)
  L.teleKeys = () => (performance.now() - L.tele.at < 500 ? L.tele.keys : {});

  // called every rendered frame with the live objects
  L.tick = (c) => {
    if (!L.enabled) return;
    const {S, R, MM, T} = c;
    // radio, 2 Hz of sim time
    if (T - L.sent.radio >= 0.5 || T < L.sent.radio) {
      const dt = Math.max(0, T - L.sent.radio);
      L.sent.radio = T;
      const a = Math.exp(-dt / RADIO.shadowTau);
      L.shadow = a * L.shadow + Math.sqrt(1 - a * a) * RADIO.shadowDb * gauss(L.r);
      const was = L.radio.ok;
      L.radio = radioAt(R.x, R.y + 0.5, R.z, L.shadow);
      L.downFor = L.radio.ok ? 0 : L.downFor + dt;
      if (was !== L.radio.ok) log(S, L.radio.ok ? `radio link back (${L.radio.dbm.toFixed(0)} dBm)${L.queue.length ? `: sending ${L.queue.length} stored report(s)` : ''}` : `radio link lost (${L.radio.dbm.toFixed(0)} dBm < ${RADIO.rxMin}, ${L.radio.walls} wall(s), ${L.radio.floors} floor(s)): carrying on alone, reports stored`, L.radio.ok ? 'info' : 'warn');
      if (!L.radio.ok && S.teleop && L.downFor > 3) S.ops.push({type: 'teleop', on: false, operator: 'link failsafe'});
      if (!L.radio.ok && S.paused && L.downFor > 30) S.ops.push({type: 'resume', operator: 'link failsafe'});
    }
    if (!L.radio.ok) return;
    // store-and-forward
    while (L.queue.length) post('victim', L.queue.shift());
    // telemetry
    if (T - L.sent.tel >= 0.25 || T < L.sent.tel) {
      L.sent.tel = T;
      post('telemetry', telemetry(c));
    }
    // log lines
    const evs = S.events.filter((e) => (e.n ?? 0) > L.sent.ev);
    if (evs.length) {
      L.sent.ev = evs[evs.length - 1].n;
      post('events', {events: evs.map((e) => ({t: e.t, msg: e.msg, kind: e.kind}))});
    }
    // maps
    if (T - L.sent.map >= 2 || T < L.sent.map) {
      L.sent.map = T;
      MM.floors.forEach((M, s) => {
        if (L.mapVer[s] === M.version) return;
        L.mapVer[s] = M.version;
        post('map', {s, t: T, nx: M.nx, nz: M.nz, x0: M.x0, z0: M.z0, res: 0.1, version: M.version, rle: rle(packMap(M))});
      });
    }
    // camera
    if (c.cam && (T - L.sent.frame >= 1 || T < L.sent.frame)) {
      L.sent.frame = T;
      post('frame', {t: T, s: c.storey, jpeg: c.cam.toDataURL('image/jpeg', 0.6)});
    }
  };
  L.victim = (v) => {
    if (!L.enabled) return;
    if (L.radio.ok) post('victim', v);
    else L.queue.push(v);
  };
  function telemetry(c) {
    const {S, R, T} = c;
    const path = S.path ? S.path.slice(S.k).filter((_, k, a) => k % 2 === 0 || k === a.length - 1).slice(0, 80).map((p) => [p.s, +p.x.toFixed(2), +p.z.toFixed(2), p.air ? 1 : 0]) : [];
    return {
      t: T,
      seed: c.seed,
      s: c.storey,
      x: R.x,
      z: R.z,
      y: R.y,
      yaw: R.yaw,
      alt: R.alt,
      air: R.node === 'air',
      node: R.node,
      mode: c.mode,
      phase: S.phase,
      why: S.why,
      state: S.state,
      soc: c.soc,
      wh: R.wh,
      powerW: c.powerW,
      remainS: c.remainS,
      link: {dbm: L.radio.dbm, ok: L.radio.ok, walls: L.radio.walls, floors: L.radio.floors},
      sensors: c.sensors,
      smoke: c.smoke,
      heat: S.heat || 0,
      paused: S.paused,
      estop: S.estop,
      teleop: S.teleop,
      searchFloor: S.searchFloor,
      cov: c.cov,
      floorNote: S.floorNote,
      floorDone: S.floorDone,
      path,
      goal: S.goal ? {s: S.goal.s, x: S.goal.x, z: S.goal.z, kind: S.goal.kind} : null,
      victims: S.victims.length,
      hot: (S.hot || []).slice(-20).map((h) => ({s: h.s, x: +h.x.toFixed(2), z: +h.z.toFixed(2), heat: +h.heat.toFixed(2), t: +h.t.toFixed(1)})),
      alerts: c.alerts,
    };
  }
  return L;
}
