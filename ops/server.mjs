// MorphoBot Ground Station · ops server (Instruction.md §3, "Operations Team Ground Station").
// Zero dependencies (Node ≥ 18). One process, its own port (default 8766), separate from the simulation (8765):
//
//   robot (the v5.0 sim page)  ──POST telemetry / map / frame / victim / events──▶  ops server  ──SSE──▶  operators
//   robot                      ◀──────────────── SSE commands (with operator name) ──  ops server  ◀──POST── operators
//
// The server enforces the single-controller rule (one operator holds control; e-stop open to everyone; the lead
// grants or takes control), logs every command with the operator's name and a timestamp, and stores the mission
// (event log, commands, telemetry at 1 Hz, victim reports with their camera stills, the robot's maps) under
// ops/data/<mission>/ for post-mission review.
//
//   node ops/server.mjs [--port 8766] [--host 0.0.0.0]
// Operators on other laptops on the same network open http://<this PC's IP>:8766/.
// The transport (HTTP + Server-Sent Events over Wi-Fi) is an assumption [A] for the real robot (Pi 5 ↔ laptops).
import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import crypto from 'node:crypto';
import {fileURLToPath} from 'node:url';

const HERE = path.dirname(fileURLToPath(import.meta.url));
const arg = (k, d) => {
  const i = process.argv.indexOf(`--${k}`);
  return i > 0 ? process.argv[i + 1] : d;
};
const PORT = Number(arg('port', process.env.OPS_PORT || 8766));
const HOST = arg('host', '0.0.0.0');
const STATIC = path.join(HERE, 'control-room');
const DATA = path.join(HERE, 'data');
fs.mkdirSync(DATA, {recursive: true});

// ------------------------------------------------------------ state
const st = {
  mission: null, // {id, started, seed, site, storeys}
  telemetry: null,
  lastTelemetryAt: 0,
  maps: {}, // storey → latest map message
  frame: null,
  track: [], // [t, storey, x, z] every 0.5 s of mission time
  victims: [], // {id, s, x, y, z, err, p, t, snapshot, status, by, at, note}
  hotspots: [], // {id, s, x, z, heat, t, status, by}
  events: [], // robot events + operator notes + system
  commands: [], // {id, t, at, operator, role, type, args, status}
  operators: new Map(), // id → {id, name, role, token, online, since, streams:Set}
  control: null, // operator id holding control
  requests: [], // operator ids asking for control
  robot: null, // SSE response of the robot
  robotSeen: 0,
};

const now = () => Date.now();
const iso = (t = now()) => new Date(t).toISOString();
const dir = () => (st.mission ? path.join(DATA, st.mission.id) : null);
function append(file, obj) {
  const d = dir();
  if (!d) return;
  fs.appendFile(path.join(d, file), JSON.stringify(obj) + '\n', () => {});
}
function save(file, obj) {
  const d = dir();
  if (!d) return;
  fs.mkdirSync(path.dirname(path.join(d, file)), {recursive: true});
  fs.writeFile(path.join(d, file), JSON.stringify(obj), () => {});
}

// ------------------------------------------------------------ SSE helpers
function sse(res) {
  res.writeHead(200, {'Content-Type': 'text/event-stream', 'Cache-Control': 'no-cache, no-transform', Connection: 'keep-alive', 'Access-Control-Allow-Origin': '*', 'X-Accel-Buffering': 'no'});
  res.write('retry: 1500\n\n');
}
const send = (res, type, data) => res.write(`event: ${type}\ndata: ${JSON.stringify(data)}\n\n`);
function broadcast(type, data, except = null) {
  for (const op of st.operators.values()) for (const r of op.streams) if (r !== except) send(r, type, data);
}
function toRobot(type, data) {
  if (!st.robot) return false;
  send(st.robot, type, data);
  return true;
}

// ------------------------------------------------------------ operators, roles, control
const pub = (op) => ({id: op.id, name: op.name, role: op.role, online: op.online, since: op.since});
const roster = () => ({operators: [...st.operators.values()].map(pub), control: st.control, requests: st.requests});
const lead = () => [...st.operators.values()].find((o) => o.role === 'lead' && o.online);
function sysEvent(msg, kind = 'sys', extra = {}) {
  const e = {t: st.telemetry?.t ?? 0, at: iso(), msg, kind, src: 'ops', ...extra};
  st.events.push(e);
  if (st.events.length > 2000) st.events.shift();
  append('events.jsonl', e);
  broadcast('event', e);
}
function setControl(id, why) {
  st.control = id;
  st.requests = st.requests.filter((r) => r !== id);
  const op = id ? st.operators.get(id) : null;
  sysEvent(op ? `${op.name} (${op.role}) now has CONTROL · ${why}` : `control released · ${why}: nobody can command the robot except the e-stop`, 'control');
  broadcast('roster', roster());
  // a change of controller ends any manual driving in progress
  toRobot('teleop', {keys: {}, operator: op?.name ?? null, stop: true});
}
function auth(body) {
  const op = st.operators.get(body.id);
  if (!op || op.token !== body.token) return null;
  return op;
}

// ------------------------------------------------------------ commands
const ANYONE = new Set(['estop']); // the emergency stop is always available to every operator
const TYPES = new Set(['pause', 'resume', 'rtb', 'goto', 'investigate', 'rescan', 'nogo', 'estop', 'teleop', 'note']);
function command(op, cmd) {
  if (!TYPES.has(cmd.type)) return {ok: false, error: `unknown command ${cmd.type}`};
  if (!ANYONE.has(cmd.type) && st.control !== op.id) return {ok: false, error: 'you do not hold control (ask the lead)'};
  const c = {id: crypto.randomUUID().slice(0, 8), t: st.telemetry?.t ?? 0, at: iso(), operator: op.name, role: op.role, type: cmd.type, args: {...cmd, type: undefined}, status: 'sent'};
  delete c.args.type;
  const delivered = toRobot('cmd', {id: c.id, operator: op.name, ...cmd});
  if (!delivered) c.status = 'robot offline';
  st.commands.push(c);
  if (st.commands.length > 1000) st.commands.shift();
  append('commands.jsonl', c);
  broadcast('command', c);
  // no acknowledgement within 3 s → the modelled radio link did not carry it
  if (delivered)
    setTimeout(() => {
      if (c.status === 'sent') {
        c.status = 'no ack (link down?)';
        broadcast('command', c);
        append('commands.jsonl', c);
      }
    }, 3000);
  return {ok: true, command: c};
}

// ------------------------------------------------------------ robot messages
function robotHello(b) {
  const t = new Date();
  const id = `${t.getFullYear()}-${String(t.getMonth() + 1).padStart(2, '0')}-${String(t.getDate()).padStart(2, '0')}_${String(t.getHours()).padStart(2, '0')}${String(t.getMinutes()).padStart(2, '0')}${String(t.getSeconds()).padStart(2, '0')}_seed${b.seed ?? 'x'}`;
  st.mission = {id, started: iso(), seed: b.seed, site: b.site, storeys: b.storeys, version: b.version};
  st.telemetry = null;
  st.maps = {};
  st.frame = null;
  st.track = [];
  st.victims = [];
  st.hotspots = [];
  st.events = [];
  st.commands = [];
  fs.mkdirSync(path.join(DATA, id, 'maps'), {recursive: true});
  save('mission.json', st.mission);
  sysEvent(`robot connected · new mission ${id} (seed ${b.seed})`, 'sys');
  broadcast('mission', st.mission);
  return {ok: true, mission: id};
}
let lastTelemetrySave = 0;
function robotTelemetry(b) {
  st.telemetry = b;
  st.lastTelemetryAt = now();
  const last = st.track[st.track.length - 1];
  if (!last || b.t - last[0] >= 0.5 || b.t < last[0]) {
    st.track.push([b.t, b.s, +b.x.toFixed(2), +b.z.toFixed(2)]);
    if (st.track.length > 6000) st.track.shift();
  }
  broadcast('telemetry', b);
  if (now() - lastTelemetrySave > 1000) {
    lastTelemetrySave = now();
    const {path: _p, ...slim} = b;
    append('telemetry.jsonl', {at: iso(), ...slim});
  }
  // hot spots the robot flagged (hot air from the barometer): keep them as reports the operators can confirm
  for (const h of b.hot || []) {
    if (st.hotspots.some((q) => q.s === h.s && Math.hypot(q.x - h.x, q.z - h.z) < 1.5)) continue;
    const q = {id: `H${st.hotspots.length + 1}`, ...h, status: 'pending', at: iso()};
    st.hotspots.push(q);
    broadcast('hotspot', q);
    save('hotspots.json', st.hotspots);
  }
}
const lastArchive = {};
function robotMap(b) {
  st.maps[b.s] = b;
  broadcast('map', b);
  save(`maps/storey-${b.s}.json`, b);
  if (!lastArchive[b.s] || now() - lastArchive[b.s] > 60000) {
    lastArchive[b.s] = now();
    save(`maps/archive/${String(Math.round(b.t)).padStart(5, '0')}s-storey-${b.s}.json`, b);
  }
}
function robotVictim(b) {
  const old = st.victims.find((v) => v.id === b.id);
  if (old) return {ok: true};
  const v = {...b, status: 'pending', received: iso()};
  st.victims.push(v);
  save('victims.json', st.victims);
  broadcast('victim', v);
  sysEvent(`VICTIM REPORT ${v.id}: floor ${v.s} · x ${v.x.toFixed(2)}, z ${v.z.toFixed(2)} ±${v.err.toFixed(2)} m · PersonNet ${(v.p * 100).toFixed(0)} % · awaiting operator confirmation`, 'victim');
  return {ok: true};
}
function robotEvents(b) {
  for (const e of b.events || []) {
    const ev = {...e, at: iso(), src: 'robot'};
    st.events.push(ev);
    append('events.jsonl', ev);
    broadcast('event', ev);
  }
  if (st.events.length > 2000) st.events.splice(0, st.events.length - 2000);
}
function robotAck(b) {
  const c = st.commands.find((q) => q.id === b.id);
  if (!c) return;
  c.status = b.status || 'done';
  broadcast('command', c);
  append('commands.jsonl', c);
}

// ------------------------------------------------------------ HTTP
const MIME = {'.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8', '.mjs': 'text/javascript; charset=utf-8', '.css': 'text/css; charset=utf-8', '.json': 'application/json', '.png': 'image/png', '.svg': 'image/svg+xml', '.jpg': 'image/jpeg', '.ico': 'image/x-icon'};
function body(req) {
  return new Promise((ok, bad) => {
    let n = 0;
    const parts = [];
    req.on('data', (c) => {
      n += c.length;
      if (n > 8e6) req.destroy();
      parts.push(c);
    });
    req.on('end', () => {
      try {
        ok(parts.length ? JSON.parse(Buffer.concat(parts).toString('utf8')) : {});
      } catch (e) {
        bad(e);
      }
    });
    req.on('error', bad);
  });
}
const json = (res, code, obj) => {
  res.writeHead(code, {'Content-Type': 'application/json', 'Access-Control-Allow-Origin': '*'});
  res.end(JSON.stringify(obj));
};

const server = http.createServer(async (req, res) => {
  const url = new URL(req.url, `http://${req.headers.host}`);
  const p = url.pathname;
  if (req.method === 'OPTIONS') {
    res.writeHead(204, {'Access-Control-Allow-Origin': '*', 'Access-Control-Allow-Methods': 'GET, POST, OPTIONS', 'Access-Control-Allow-Headers': 'Content-Type', 'Access-Control-Allow-Private-Network': 'true'});
    return res.end();
  }
  try {
    // ---------------- robot
    if (p === '/api/robot/commands' && req.method === 'GET') {
      sse(res);
      if (st.robot) st.robot.end();
      st.robot = res;
      st.robotSeen = now();
      broadcast('robot', {online: true});
      req.on('close', () => {
        if (st.robot === res) {
          st.robot = null;
          broadcast('robot', {online: false});
          sysEvent('robot command channel closed', 'warn');
        }
      });
      return;
    }
    if (p.startsWith('/api/robot/') && req.method === 'POST') {
      const b = await body(req);
      st.robotSeen = now();
      const route = p.slice('/api/robot/'.length);
      if (route === 'hello') return json(res, 200, robotHello(b));
      if (!st.mission) robotHello({seed: b.seed ?? 'x'});
      if (route === 'telemetry') robotTelemetry(b);
      else if (route === 'map') robotMap(b);
      else if (route === 'frame') {
        st.frame = b;
        broadcast('frame', b);
      } else if (route === 'victim') return json(res, 200, robotVictim(b));
      else if (route === 'events') robotEvents(b);
      else if (route === 'ack') robotAck(b);
      else return json(res, 404, {error: 'no such robot route'});
      return json(res, 200, {ok: true});
    }
    // ---------------- operators
    if (p === '/api/ops/stream' && req.method === 'GET') {
      const op = st.operators.get(url.searchParams.get('id'));
      if (!op || op.token !== url.searchParams.get('token')) return json(res, 401, {error: 'join first'});
      sse(res);
      op.streams.add(res);
      const wasOnline = op.online;
      op.online = true;
      send(res, 'snapshot', {
        you: pub(op),
        mission: st.mission,
        telemetry: st.telemetry,
        maps: st.maps,
        frame: st.frame,
        track: st.track,
        victims: st.victims,
        hotspots: st.hotspots,
        events: st.events.slice(-400),
        commands: st.commands.slice(-200),
        roster: roster(),
        robot: {online: !!st.robot},
      });
      if (!wasOnline) {
        sysEvent(`${op.name} (${op.role}) joined`, 'presence');
        broadcast('roster', roster());
      }
      const ping = setInterval(() => res.write(': ping\n\n'), 15000);
      req.on('close', () => {
        clearInterval(ping);
        op.streams.delete(res);
        if (op.streams.size) return;
        op.online = false;
        sysEvent(`${op.name} (${op.role}) left`, 'presence');
        if (st.control === op.id) {
          const l = lead();
          setControl(l ? l.id : null, `${op.name} disconnected`);
        } else broadcast('roster', roster());
      });
      return;
    }
    if (p.startsWith('/api/ops/') && req.method === 'POST') {
      const b = await body(req);
      const route = p.slice('/api/ops/'.length);
      if (route === 'join') {
        const name = String(b.name || '').trim().slice(0, 24);
        if (!name) return json(res, 400, {error: 'a name is needed'});
        let role = ['lead', 'analyst', 'observer'].includes(b.role) ? b.role : 'observer';
        let note = '';
        const l = lead();
        if (role === 'lead' && l && l.name !== name) {
          role = 'analyst';
          note = `${l.name} is already the lead: you joined as analyst`;
        }
        // re-join with the same name: same seat (a refreshed browser keeps its role and control)
        let op = [...st.operators.values()].find((o) => o.name.toLowerCase() === name.toLowerCase());
        if (op && op.online && b.token !== op.token) return json(res, 409, {error: `${name} is already connected`});
        if (!op) {
          op = {id: crypto.randomUUID().slice(0, 8), name, role, token: crypto.randomUUID(), online: false, since: iso(), streams: new Set()};
          st.operators.set(op.id, op);
        } else if (!op.online) op.role = role;
        // the first lead to join takes control if nobody holds it
        if (op.role === 'lead' && !st.control) setTimeout(() => !st.control && op.online && setControl(op.id, 'the lead joined'), 300);
        return json(res, 200, {id: op.id, token: op.token, role: op.role, note});
      }
      const op = auth(b);
      if (!op) return json(res, 401, {error: 'not joined'});
      if (route === 'control') {
        const target = b.target ? st.operators.get(b.target) : null;
        switch (b.action) {
          case 'request':
            if (st.control === op.id) return json(res, 200, {ok: true});
            if (!st.requests.includes(op.id)) st.requests.push(op.id);
            sysEvent(`${op.name} asks for control`, 'control');
            broadcast('roster', roster());
            // nobody holds it and no lead online: first come, first served
            if (!st.control && !lead()) setControl(op.id, 'no lead online');
            return json(res, 200, {ok: true});
          case 'grant':
            if (op.role !== 'lead') return json(res, 403, {error: 'only the lead grants control'});
            if (!target || !target.online) return json(res, 400, {error: 'that operator is not online'});
            setControl(target.id, `granted by ${op.name}`);
            return json(res, 200, {ok: true});
          case 'take':
            if (op.role !== 'lead') return json(res, 403, {error: 'only the lead takes control'});
            setControl(op.id, `taken by the lead`);
            return json(res, 200, {ok: true});
          case 'release':
            if (st.control !== op.id) return json(res, 400, {error: 'you do not hold control'});
            {
              const l = lead();
              setControl(l && l.id !== op.id ? l.id : null, `released by ${op.name}`);
            }
            return json(res, 200, {ok: true});
          case 'deny':
            if (op.role !== 'lead') return json(res, 403, {error: 'only the lead'});
            st.requests = st.requests.filter((r) => r !== b.target);
            broadcast('roster', roster());
            return json(res, 200, {ok: true});
        }
        return json(res, 400, {error: 'unknown action'});
      }
      if (route === 'command') {
        const r = command(op, b.cmd || {});
        return json(res, r.ok ? 200 : 403, r);
      }
      if (route === 'teleop') {
        if (st.control !== op.id) return json(res, 403, {error: 'no control'});
        toRobot('teleop', {keys: b.keys || {}, operator: op.name, at: now()});
        return json(res, 200, {ok: true});
      }
      if (route === 'victim' || route === 'hotspot') {
        if (op.role === 'observer') return json(res, 403, {error: 'observers are view-only'});
        const list = route === 'victim' ? st.victims : st.hotspots;
        const v = list.find((q) => q.id === b.vid);
        if (!v) return json(res, 404, {error: 'no such report'});
        if (!['confirmed', 'rejected', 'pending'].includes(b.status)) return json(res, 400, {error: 'bad status'});
        v.status = b.status;
        v.by = op.name;
        v.at = iso();
        v.note = String(b.note || '').slice(0, 200);
        save(route === 'victim' ? 'victims.json' : 'hotspots.json', list);
        broadcast(route, v);
        sysEvent(`${op.name}: ${route === 'victim' ? 'victim' : 'hot spot'} ${v.id} ${b.status.toUpperCase()}${v.note ? ` · ${v.note}` : ''}`, route);
        return json(res, 200, {ok: true});
      }
      if (route === 'note') {
        sysEvent(`${op.name}: ${String(b.text || '').slice(0, 300)}`, 'note');
        return json(res, 200, {ok: true});
      }
      return json(res, 404, {error: 'no such route'});
    }
    // ---------------- stored missions (post-mission review)
    if (p === '/api/missions') {
      const list = fs.existsSync(DATA) ? fs.readdirSync(DATA).filter((d) => fs.existsSync(path.join(DATA, d, 'mission.json'))).sort().reverse() : [];
      return json(res, 200, {current: st.mission?.id ?? null, missions: list});
    }
    if (p.startsWith('/api/missions/')) {
      const id = decodeURIComponent(p.split('/')[3] || '');
      const d = path.join(DATA, path.basename(id));
      if (!fs.existsSync(d)) return json(res, 404, {error: 'no such mission'});
      const rd = (f, dflt) => (fs.existsSync(path.join(d, f)) ? JSON.parse(fs.readFileSync(path.join(d, f), 'utf8')) : dflt);
      const lines = (f) => (fs.existsSync(path.join(d, f)) ? fs.readFileSync(path.join(d, f), 'utf8').split('\n').filter(Boolean).map((l) => JSON.parse(l)) : []);
      const maps = {};
      if (fs.existsSync(path.join(d, 'maps'))) for (const f of fs.readdirSync(path.join(d, 'maps'))) if (/^storey-\d\.json$/.test(f)) maps[f.match(/\d/)[0]] = JSON.parse(fs.readFileSync(path.join(d, 'maps', f), 'utf8'));
      const tel = lines('telemetry.jsonl');
      return json(res, 200, {mission: rd('mission.json', {}), victims: rd('victims.json', []), hotspots: rd('hotspots.json', []), events: lines('events.jsonl'), commands: lines('commands.jsonl'), track: tel.map((q) => [q.t, q.s, q.x, q.z]), last: tel[tel.length - 1] ?? null, maps});
    }
    if (p === '/api/health') return json(res, 200, {ok: true, mission: st.mission?.id ?? null, robot: !!st.robot, operators: [...st.operators.values()].filter((o) => o.online).length});
    // ---------------- static control room
    let f = path.normalize(path.join(STATIC, p === '/' ? 'index.html' : p));
    if (!f.startsWith(STATIC)) return json(res, 403, {error: 'no'});
    if (fs.existsSync(f) && fs.statSync(f).isDirectory()) f = path.join(f, 'index.html');
    if (!fs.existsSync(f)) return json(res, 404, {error: 'not found'});
    res.writeHead(200, {'Content-Type': MIME[path.extname(f)] || 'application/octet-stream', 'Cache-Control': 'no-cache'});
    fs.createReadStream(f).pipe(res);
  } catch (e) {
    console.error(e);
    if (!res.headersSent) json(res, 500, {error: String(e.message || e)});
  }
});

// robot heartbeat watch: the operators see when telemetry stops (link down or sim closed)
setInterval(() => {
  const age = st.lastTelemetryAt ? (now() - st.lastTelemetryAt) / 1000 : null;
  broadcast('link', {age, robot: !!st.robot});
}, 1000);

server.listen(PORT, HOST, () => {
  const nets = Object.values((await_os()).networkInterfaces()).flat().filter((n) => n && n.family === 'IPv4' && !n.internal).map((n) => n.address);
  console.log(`MorphoBot control room on http://localhost:${PORT}/ ${nets.length ? `(other laptops: ${nets.map((a) => `http://${a}:${PORT}/`).join(', ')})` : ''}`);
  console.log(`data → ${DATA}`);
});
import os from 'node:os';
function await_os() {
  return os;
}
