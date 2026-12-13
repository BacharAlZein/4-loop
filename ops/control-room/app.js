// MorphoBot control room (browser side). Talks only to the ops server it was loaded from:
//   GET  /api/ops/stream   (Server-Sent Events: snapshot, telemetry, map, frame, victim, event, command, roster, …)
//   POST /api/ops/join | control | command | teleop | victim | hotspot | note
const $ = (id) => document.getElementById(id);
const api = async (route, body) => {
  const r = await fetch(`/api/ops/${route}`, {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify({...body, id: me?.id, token: me?.token})});
  const j = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(j.error || `HTTP ${r.status}`);
  return j;
};

// ------------------------------------------------------------ state
let me = null; // {id, token, name, role}
const S = {
  mission: null,
  tel: null,
  maps: {},
  grids: {}, // storey → Uint8Array (decoded)
  track: [],
  victims: [],
  hotspots: [],
  events: [],
  commands: [],
  roster: {operators: [], control: null, requests: []},
  robotOnline: false,
  linkAge: null,
};
let view = 0; // storey shown
let tool = null;
let logTab = 'all';
const layers = {cov: true, heat: true, trail: true, route: true, follow: true};

function toast(msg, bad = false) {
  const t = $('toast');
  t.textContent = msg;
  t.className = bad ? 'bad' : '';
  t.hidden = false;
  clearTimeout(toast.h);
  toast.h = setTimeout(() => (t.hidden = true), 3200);
}
const fmtT = (t) => (t == null ? '–' : `${Math.floor(t / 60)}:${String(Math.floor(t % 60)).padStart(2, '0')}`);
const iHold = () => me && S.roster.control === me.id;
const floorName = (s) => (s === 0 ? 'Ground floor' : `Floor ${s}`);

// ------------------------------------------------------------ join
function join() {
  const saved = JSON.parse(sessionStorage.getItem('mb-op') || 'null');
  const dlg = $('join');
  if (saved) {
    $('j-name').value = saved.name;
    const r = document.querySelector(`input[name=role][value=${saved.role}]`);
    if (r) r.checked = true;
  }
  dlg.showModal();
  $('join-form').onsubmit = async (e) => {
    e.preventDefault();
    const name = $('j-name').value.trim();
    const role = document.querySelector('input[name=role]:checked').value;
    try {
      const r = await fetch('/api/ops/join', {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify({name, role, token: saved?.name === name ? saved.token : undefined})});
      const j = await r.json();
      if (!r.ok) throw new Error(j.error);
      me = {id: j.id, token: j.token, name, role: j.role};
      sessionStorage.setItem('mb-op', JSON.stringify(me));
      if (j.note) toast(j.note);
      dlg.close();
      connect();
    } catch (err) {
      $('j-err').textContent = err.message;
    }
  };
}

// ------------------------------------------------------------ live stream
let es = null;
function connect() {
  es?.close();
  es = new EventSource(`/api/ops/stream?id=${me.id}&token=${encodeURIComponent(me.token)}`);
  const on = (t, f) => es.addEventListener(t, (e) => f(JSON.parse(e.data)));
  on('snapshot', (d) => {
    S.mission = d.mission;
    S.tel = d.telemetry;
    S.maps = {};
    S.grids = {};
    for (const m of Object.values(d.maps || {})) setMap(m);
    S.track = d.track || [];
    S.victims = d.victims || [];
    S.hotspots = d.hotspots || [];
    S.events = d.events || [];
    S.commands = d.commands || [];
    S.roster = d.roster;
    S.robotOnline = d.robot?.online;
    me.role = d.you.role;
    if (d.frame) frame(d.frame);
    renderAll();
  });
  on('mission', (m) => {
    S.mission = m;
    S.maps = {};
    S.grids = {};
    S.track = [];
    S.victims = [];
    S.hotspots = [];
    S.events = [];
    S.commands = [];
    renderAll();
  });
  on('telemetry', (t) => {
    S.tel = t;
    const last = S.track[S.track.length - 1];
    if (!last || t.t - last[0] >= 0.5 || t.t < last[0]) S.track.push([t.t, t.s, t.x, t.z]);
    if (layers.follow && t.s !== view && !tool) view = t.s;
    teleopTick();
    dirty = true;
  });
  on('map', (m) => {
    setMap(m);
    dirty = true;
  });
  on('frame', frame);
  on('victim', (v) => {
    const i = S.victims.findIndex((q) => q.id === v.id);
    if (i >= 0) S.victims[i] = v;
    else {
      S.victims.push(v);
      toast(`New victim report ${v.id} on ${floorName(v.s).toLowerCase()}`);
    }
    renderVictims();
    dirty = true;
  });
  on('hotspot', (h) => {
    const i = S.hotspots.findIndex((q) => q.id === h.id);
    if (i >= 0) S.hotspots[i] = h;
    else S.hotspots.push(h);
    renderHot();
    dirty = true;
  });
  on('event', (e) => {
    S.events.push(e);
    if (S.events.length > 1500) S.events.shift();
    addLog(e);
  });
  on('command', (c) => {
    const i = S.commands.findIndex((q) => q.id === c.id);
    if (i >= 0) S.commands[i] = c;
    else S.commands.push(c);
    if (logTab === 'cmd') renderLog();
  });
  on('roster', (r) => {
    S.roster = r;
    renderCrew();
    renderControl();
  });
  on('robot', (r) => {
    S.robotOnline = r.online;
    renderVitals();
  });
  on('link', (l) => {
    S.linkAge = l.age;
    S.robotOnline = l.robot;
    renderVitals();
  });
  es.onerror = () => {
    $('m-sub').textContent = 'Lost the connection to the ops server · retrying…';
  };
}

// map messages: run-length encoded bytes (count, value), base64
function setMap(m) {
  const bin = atob(m.rle);
  const out = new Uint8Array(m.nx * m.nz);
  let o = 0;
  for (let k = 0; k + 1 < bin.length; k += 2) {
    const n = bin.charCodeAt(k);
    const v = bin.charCodeAt(k + 1);
    out.fill(v, o, o + n);
    o += n;
  }
  S.maps[m.s] = m;
  S.grids[m.s] = out;
}
function frame(f) {
  $('cam').src = f.jpeg;
  $('cam-none').hidden = true;
  $('cam-age').textContent = `t ${fmtT(f.t)} · floor ${f.s ?? '–'}`;
}

// ------------------------------------------------------------ rendering
let dirty = true;
function renderAll() {
  renderHeader();
  renderVitals();
  renderCrew();
  renderControl();
  renderFloors();
  renderVictims();
  renderHot();
  renderHealth();
  renderLog();
  dirty = true;
}
function renderHeader() {
  const m = S.mission;
  $('m-name').textContent = m ? `Mission ${m.id.replace(/_/g, ' ')}` : 'No mission yet';
  $('m-sub').textContent = m ? `${m.site?.name ?? ''}` : 'Start the v5.0 simulation to connect the robot';
}
function renderVitals() {
  const t = S.tel;
  $('v-clock').querySelector('b').textContent = t ? fmtT(t.t) : '–';
  const link = $('v-link');
  const lost = S.linkAge == null || S.linkAge > 2.5 || !t?.link?.ok;
  link.classList.toggle('bad', !!t && lost);
  link.querySelector('b').textContent = !t ? '–' : S.linkAge > 2.5 ? `lost ${S.linkAge.toFixed(0)} s` : `${t.link.dbm.toFixed(0)} dBm`;
  link.querySelector('.meter i').style.width = t ? `${Math.max(0, Math.min(100, ((t.link.dbm + 95) / 45) * 100))}%` : '0';
  const bat = $('v-bat');
  bat.classList.toggle('bad', !!t && t.soc < 0.35);
  bat.querySelector('b').textContent = t ? `${(t.soc * 100).toFixed(0)} %${t.remainS != null ? ` · ${fmtT(t.remainS)} left` : ''}` : '–';
  bat.querySelector('.meter i').style.width = t ? `${t.soc * 100}%` : '0';
  $('v-mode').querySelector('b').textContent = !t ? (S.robotOnline ? 'connected' : 'offline') : t.estop ? 'Stopped' : t.teleop ? 'Driven by hand' : t.paused ? 'Paused' : `${t.mode} · ${floorName(t.s).toLowerCase()}`;
  $('v-mode').classList.toggle('bad', !!t?.estop);
}
function renderCrew() {
  const host = $('crew');
  host.innerHTML = '';
  for (const o of S.roster.operators) {
    const el = document.createElement('span');
    el.className = `op${o.id === S.roster.control ? ' has' : ''}${o.online ? '' : ' off'}${o.id === me?.id ? ' me' : ''}${S.roster.requests.includes(o.id) ? ' asks' : ''}`;
    el.innerHTML = `<span></span><small></small>`;
    el.firstChild.textContent = o.name;
    el.lastChild.textContent = o.role;
    el.title = `${o.name} · ${o.role}${o.id === S.roster.control ? ' · has control' : ''}${o.online ? '' : ' · offline'}`;
    host.appendChild(el);
  }
}
let ctlKey = '';
function renderControl() {
  // rebuild only when something changed (a rebuild under the pointer would swallow the click)
  const key = JSON.stringify([S.roster, me?.role, me?.id, !!S.tel?.teleop]);
  if (key === ctlKey) return;
  ctlKey = key;
  const holder = S.roster.operators.find((o) => o.id === S.roster.control);
  $('holder').innerHTML = holder ? `Control: <b></b>${holder.id === me?.id ? ' (you)' : ''}` : 'Nobody has control';
  if (holder) $('holder').querySelector('b').textContent = holder.name;
  const box = $('ctl-buttons');
  box.innerHTML = '';
  const btn = (label, fn, title = '') => {
    const b = document.createElement('button');
    b.textContent = label;
    b.title = title;
    b.onclick = async () => {
      try {
        await fn();
      } catch (e) {
        toast(e.message, true);
      }
    };
    box.appendChild(b);
  };
  if (!me) return;
  if (iHold()) btn('Release control', () => api('control', {action: 'release'}), 'Control goes back to the lead');
  else if (me.role === 'lead') btn('Take control', () => api('control', {action: 'take'}));
  else if (me.role !== 'observer') btn(S.roster.requests.includes(me.id) ? 'Asked for control' : 'Ask for control', () => api('control', {action: 'request'}));
  if (me.role === 'lead')
    for (const o of S.roster.operators)
      if (o.online && o.id !== me.id && o.id !== S.roster.control && o.role !== 'observer') btn(`Give control to ${o.name}`, () => api('control', {action: 'grant', target: o.id}));
  // command buttons: only the controller (the e-stop is separate and always on)
  for (const b of document.querySelectorAll('#commands button')) b.disabled = !iHold();
  const t = S.tel;
  $('b-teleop').textContent = t?.teleop ? 'Hand back to autonomous' : 'Drive by hand';
  $('b-teleop').classList.toggle('on', !!t?.teleop);
  $('teleop-help').hidden = !(t?.teleop && iHold());
}

let floorsKey = '';
function renderFloors() {
  const host = $('floors');
  const n = S.mission?.storeys ?? 4;
  const t0 = S.tel;
  const key = JSON.stringify([view, n, t0?.s, t0?.air, t0?.cov?.map((c) => Math.round(c * 100)), t0?.floorNote, t0?.searchFloor, S.victims.map((v) => v.status + v.s), S.hotspots.map((h) => h.status + h.s)]);
  if (key === floorsKey) return;
  floorsKey = key;
  host.innerHTML = '';
  const t = S.tel;
  for (let s = 0; s < n; s++) {
    const el = document.createElement('button');
    el.className = `floor${s === view ? ' sel' : ''}`;
    const cov = t?.cov?.[s];
    const vic = S.victims.filter((v) => v.s === s);
    const conf = vic.filter((v) => v.status === 'confirmed').length;
    const pend = vic.filter((v) => v.status === 'pending').length;
    const fire = S.hotspots.some((h) => h.s === s && h.status !== 'rejected');
    const note = t?.floorNote?.[s] || (t?.searchFloor === s ? 'being searched now' : t && t.searchFloor > s ? '' : 'not searched yet');
    el.innerHTML = `<h4><span>${floorName(s)}</span><span>${cov != null ? `${Math.round(cov * 100)} %` : ''}</span></h4><div class="bar"><i style="width:${(cov ?? 0) * 100}%"></i></div><p></p><div class="tags">${fire ? '<span class="tag fire">heat</span>' : ''}${conf ? `<span class="tag vic">${conf} confirmed</span>` : ''}${pend ? `<span class="tag vicq">${pend} to check</span>` : ''}</div>${t && t.s === s ? `<span class="robot${t.air ? ' air' : ''}" title="The robot is here"></span>` : ''}`;
    el.querySelector('p').textContent = note;
    el.onclick = () => {
      view = s;
      if (t && t.s !== s) {
        layers.follow = false;
        document.querySelector('[data-l=follow]').checked = false;
      }
      renderFloors();
      dirty = true;
    };
    host.appendChild(el);
  }
}

function renderVictims() {
  const host = $('victims');
  $('vic-count').textContent = S.victims.length ? `${S.victims.filter((v) => v.status === 'confirmed').length} confirmed of ${S.victims.length}` : '';
  if (!S.victims.length) {
    host.innerHTML = '<p class="empty">No reports yet. The robot sends one after a second look confirms a person.</p>';
    return;
  }
  host.innerHTML = '';
  for (const v of S.victims.slice().reverse()) {
    const el = document.createElement('div');
    el.className = `report ${v.status}`;
    el.innerHTML = `<img alt="Camera still of report ${v.id}"><div><h4><span>${v.id} · ${floorName(v.s)}</span><em>${v.status === 'pending' ? 'to check' : v.status}</em></h4>
      <p>x ${v.x.toFixed(2)} m, z ${v.z.toFixed(2)} m ± ${v.err.toFixed(2)} m on our map</p>
      <p>Person detector ${(v.p * 100).toFixed(0)} % · found at ${fmtT(v.t)}${v.air ? ' from the air' : ''}</p>
      <p class="who"></p><div class="acts"></div></div>`;
    if (v.snapshot) el.querySelector('img').src = v.snapshot;
    el.querySelector('img').onclick = () => zoom(v.snapshot);
    el.querySelector('.who').textContent = v.by ? `${v.status} by ${v.by}${v.note ? ` · ${v.note}` : ''}` : '';
    const acts = el.querySelector('.acts');
    const can = me && me.role !== 'observer';
    const mk = (label, status) => {
      const b = document.createElement('button');
      b.textContent = label;
      b.disabled = !can;
      b.onclick = () => api('victim', {vid: v.id, status}).catch((e) => toast(e.message, true));
      acts.appendChild(b);
    };
    if (v.status === 'pending') {
      mk('Confirm', 'confirmed');
      mk('Reject', 'rejected');
    } else mk('Undo', 'pending');
    const show = document.createElement('button');
    show.textContent = 'Show on map';
    show.onclick = () => {
      view = v.s;
      layers.follow = false;
      document.querySelector('[data-l=follow]').checked = false;
      flash = {x: v.x, z: v.z, s: v.s, until: performance.now() + 2500};
      renderFloors();
      dirty = true;
    };
    acts.appendChild(show);
    host.appendChild(el);
  }
}
function zoom(src) {
  if (!src) return;
  const d = document.createElement('dialog');
  d.className = 'zoom';
  d.innerHTML = '<img alt="Camera still">';
  d.querySelector('img').src = src;
  d.onclick = () => d.close();
  d.onclose = () => d.remove();
  document.body.appendChild(d);
  d.showModal();
}
function renderHot() {
  const host = $('hot');
  if (!S.hotspots.length) {
    host.innerHTML = '<p class="empty">None yet.</p>';
    return;
  }
  host.innerHTML = '';
  for (const h of S.hotspots.slice().reverse()) {
    const el = document.createElement('div');
    el.className = 'hot';
    el.innerHTML = `<span><b>${h.id}</b> ${floorName(h.s)} · ${h.x.toFixed(1)}, ${h.z.toFixed(1)} · heat ${(h.heat * 100).toFixed(0)} % · ${h.status === 'pending' ? 'to check' : h.status}</span><span></span>`;
    if (me && me.role !== 'observer' && h.status === 'pending')
      for (const [label, st] of [
        ['Fire', 'confirmed'],
        ['Not fire', 'rejected'],
      ]) {
        const b = document.createElement('button');
        b.textContent = label;
        b.onclick = () => api('hotspot', {vid: h.id, status: st}).catch((e) => toast(e.message, true));
        el.lastChild.appendChild(b);
      }
    host.appendChild(el);
  }
}
function renderHealth() {
  const t = S.tel;
  const dl = $('health');
  if (!t) {
    dl.innerHTML = '<dt>Robot</dt><dd>no telemetry yet</dd>';
    $('alerts').innerHTML = '';
    return;
  }
  const se = t.sensors || {};
  const row = (k, v, ok) => `<dt>${k}</dt><dd class="${ok ? 'ok' : 'bad'}">${v}</dd>`;
  dl.innerHTML =
    row('Top LiDAR', `${Math.round((se.top?.ret ?? 0) * 100)} % of beams return${se.top?.ret < 0.6 ? ' (smoke)' : ''}`, se.top?.ok) +
    row('Front LiDAR', `${Math.round((se.front?.ret ?? 0) * 100)} % of beams return`, se.front?.ok) +
    row('Camera + networks', `${se.cam?.nets ?? '–'} · ${se.cam?.fps?.toFixed?.(1) ?? '–'} frames/s`, se.cam?.ok) +
    row('IMU / barometer', se.baro ? `hot air ${(t.heat * 100).toFixed(0)} %` : '–', se.baro?.ok) +
    row('Thermal camera', 'not fitted (proposed)', false) +
    `<dt>Power</dt><dd>${t.powerW?.toFixed(0) ?? '–'} W · ${t.wh?.toFixed(1) ?? '–'} Wh used</dd>` +
    `<dt>Smoke at robot</dt><dd>${Math.round((t.smoke ?? 0) * 100)} %</dd>` +
    `<dt>Position</dt><dd>${floorName(t.s)} · x ${t.x.toFixed(1)}, z ${t.z.toFixed(1)}${t.air ? ` · ${t.alt.toFixed(1)} m up` : ''}</dd>`;
  $('alerts').innerHTML = '';
  for (const a of t.alerts || []) {
    const el = document.createElement('div');
    el.className = `alert ${a.level}`;
    el.textContent = a.msg;
    $('alerts').appendChild(el);
  }
  if (S.linkAge > 2.5) {
    const el = document.createElement('div');
    el.className = 'alert high';
    el.textContent = `No telemetry for ${S.linkAge.toFixed(0)} s: the robot is out of radio range or the simulation stopped. It carries on by itself and sends its reports when the link comes back.`;
    $('alerts').prepend(el);
  }
}

// log
function logLine(e) {
  const d = document.createElement('div');
  d.className = e.kind || 'info';
  const tm = document.createElement('time');
  tm.textContent = fmtT(e.t);
  d.appendChild(tm);
  d.appendChild(document.createTextNode(e.msg));
  return d;
}
function cmdLine(c) {
  const d = document.createElement('div');
  d.className = 'op';
  d.innerHTML = '<time></time><span class="who"></span><span></span>';
  d.children[0].textContent = fmtT(c.t);
  d.children[1].textContent = c.operator;
  const args = Object.entries(c.args || {})
    .filter(([k]) => k !== 'keys')
    .map(([k, v]) => `${k} ${typeof v === 'number' ? v.toFixed(1) : v}`)
    .join(', ');
  d.children[2].textContent = `${c.type}${args ? ` (${args})` : ''} · ${c.status} · ${new Date(c.at).toLocaleTimeString()}`;
  return d;
}
function renderLog() {
  const L = $('log');
  L.innerHTML = '';
  const items = logTab === 'cmd' ? S.commands.map(cmdLine) : S.events.slice(-300).map(logLine);
  for (const el of items.reverse()) L.appendChild(el);
}
function addLog(e) {
  if (logTab !== 'all') return;
  $('log').prepend(logLine(e));
  while ($('log').children.length > 400) $('log').lastChild.remove();
}

// ------------------------------------------------------------ the floor map
const cv = $('map');
const ctx = cv.getContext('2d');
let off = null;
let flash = null;
const COL = [
  [84, 92, 96], // unknown
  [227, 230, 223], // free
  [233, 180, 60], // crouch
  [217, 119, 44], // fly over
  [30, 40, 44], // wall
  [60, 45, 80], // no floor
];
function geo() {
  const m = S.maps[view] || S.maps[0];
  if (!m) return null;
  const sc = Math.min(cv.width / m.nx, cv.height / m.nz);
  const ox = (cv.width - m.nx * sc) / 2;
  const oz = (cv.height - m.nz * sc) / 2;
  return {m, sc, ox, oz, X: (x) => ox + ((x - m.x0) / m.res) * sc, Z: (z) => oz + ((z - m.z0) / m.res) * sc, wx: (px) => m.x0 + ((px - ox) / sc) * m.res, wz: (pz) => m.z0 + ((pz - oz) / sc) * m.res};
}
function drawMap() {
  ctx.fillStyle = '#4a5256';
  ctx.fillRect(0, 0, cv.width, cv.height);
  $('map-title').textContent = floorName(view);
  const t = S.tel;
  $('ph').textContent = t ? t.phase : S.robotOnline ? 'Robot connected' : 'Waiting for the robot';
  $('why').textContent = t ? t.why : 'Run the simulation (morphobot-v5.0) with the control room enabled';
  const G = geo();
  if (!G) return;
  const {m, sc, X, Z} = G;
  const g = S.grids[view];
  if (g) {
    if (!off || off.width !== m.nx) {
      off = document.createElement('canvas');
      off.width = m.nx;
      off.height = m.nz;
    }
    const oc = off.getContext('2d');
    const img = oc.createImageData(m.nx, m.nz);
    const d = img.data;
    for (let i = 0; i < g.length; i++) {
      const b = g[i];
      const cls = b & 7;
      let c = COL[cls] || COL[0];
      if (layers.cov && b & 8 && (cls === 1 || cls === 2)) c = [169, 198, 234];
      let r = c[0];
      let gg = c[1];
      let bb = c[2];
      if (cls === 5 && ((i % m.nx) + Math.floor(i / m.nx)) % 4 < 2) (r = 107), (gg = 47), (bb = 143);
      const heat = (b >> 4) & 3;
      if (layers.heat && heat) {
        const k = heat / 3;
        r = r * (1 - k) + 214 * k;
        gg = gg * (1 - k) + 58 * k;
        bb = bb * (1 - k) + 22 * k;
      }
      if (b & 64) (r = 195), (gg = 58), (bb = 31);
      d[i * 4] = r;
      d[i * 4 + 1] = gg;
      d[i * 4 + 2] = bb;
      d[i * 4 + 3] = 255;
    }
    oc.putImageData(img, 0, 0);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(off, G.ox, G.oz, m.nx * sc, m.nz * sc);
  } else {
    ctx.fillStyle = '#cfd3cb';
    ctx.font = '600 18px Barlow, sans-serif';
    ctx.fillText(`${floorName(view)}: no map yet · the robot has not seen this floor`, 30, 40);
  }
  // building outline (given before the mission) and the base station
  const F = S.mission?.site?.foot;
  if (F) {
    ctx.setLineDash([6, 5]);
    ctx.strokeStyle = 'rgba(255,255,255,.55)';
    ctx.lineWidth = 1.5;
    ctx.strokeRect(X(F.x0), Z(F.z0), X(F.x1) - X(F.x0), Z(F.z1) - Z(F.z0));
    ctx.setLineDash([]);
  }
  const st = S.mission?.site?.start;
  if (st && view === 0) {
    ctx.fillStyle = '#2d6ab0';
    ctx.fillRect(X(st.x) - 7, Z(st.z) - 7, 14, 14);
    ctx.fillStyle = '#fff';
    ctx.font = '600 12px Barlow, sans-serif';
    ctx.fillText('base', X(st.x) + 10, Z(st.z) + 4);
  }
  // path so far on this floor
  if (layers.trail && S.track.length > 1) {
    ctx.strokeStyle = 'rgba(229,204,0,.9)';
    ctx.lineWidth = 2;
    ctx.beginPath();
    let pen = false;
    for (const [, s, x, z] of S.track) {
      if (s !== view) {
        pen = false;
        continue;
      }
      if (!pen) ctx.moveTo(X(x), Z(z));
      else ctx.lineTo(X(x), Z(z));
      pen = true;
    }
    ctx.stroke();
  }
  // planned route (this floor's part)
  if (layers.route && t?.path?.length) {
    ctx.lineWidth = 2.5;
    let prev = t.s === view ? [t.x, t.z] : null;
    for (const [s, x, z, air] of t.path) {
      if (s !== view) {
        prev = null;
        continue;
      }
      if (prev) {
        ctx.strokeStyle = air ? '#7fb2ff' : '#47d18c';
        ctx.setLineDash(air ? [6, 4] : []);
        ctx.beginPath();
        ctx.moveTo(X(prev[0]), Z(prev[1]));
        ctx.lineTo(X(x), Z(z));
        ctx.stroke();
      }
      prev = [x, z];
    }
    ctx.setLineDash([]);
    if (t.goal && t.goal.s === view) {
      ctx.strokeStyle = '#47d18c';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(X(t.goal.x), Z(t.goal.z), 9, 0, 7);
      ctx.stroke();
    }
  }
  // hot spots
  for (const h of S.hotspots) {
    if (h.s !== view || h.status === 'rejected') continue;
    ctx.fillStyle = h.status === 'confirmed' ? '#c33a1f' : 'rgba(195,58,31,.55)';
    ctx.beginPath();
    ctx.moveTo(X(h.x), Z(h.z) - 10);
    ctx.lineTo(X(h.x) + 9, Z(h.z) + 7);
    ctx.lineTo(X(h.x) - 9, Z(h.z) + 7);
    ctx.closePath();
    ctx.fill();
  }
  // victims
  for (const v of S.victims) {
    if (v.s !== view) continue;
    const col = v.status === 'confirmed' ? '#1f8a57' : v.status === 'rejected' ? '#8a9396' : '#e5cc00';
    ctx.fillStyle = col;
    ctx.strokeStyle = '#1e282c';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(X(v.x), Z(v.z), 9, 0, 7);
    ctx.fill();
    ctx.stroke();
    ctx.strokeStyle = col;
    ctx.setLineDash([3, 3]);
    ctx.beginPath();
    ctx.arc(X(v.x), Z(v.z), Math.max(12, (v.err / m.res) * sc), 0, 7);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = '#fff';
    ctx.font = '700 14px "Barlow Condensed", sans-serif';
    ctx.fillText(v.id, X(v.x) + 12, Z(v.z) + 5);
  }
  if (flash && flash.s === view && performance.now() < flash.until) {
    const k = ((flash.until - performance.now()) / 2500) * 30;
    ctx.strokeStyle = '#e5cc00';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.arc(X(flash.x), Z(flash.z), 14 + k, 0, 7);
    ctx.stroke();
    dirty = true;
  }
  // robot
  if (t) {
    if (t.s === view) {
      ctx.save();
      ctx.translate(X(t.x), Z(t.z));
      ctx.rotate(-t.yaw);
      ctx.fillStyle = t.air ? '#2d6ab0' : '#1e282c';
      ctx.strokeStyle = '#e5cc00';
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.moveTo(14, 0);
      ctx.lineTo(-9, -8);
      ctx.lineTo(-9, 8);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    } else {
      ctx.fillStyle = 'rgba(30,40,44,.85)';
      ctx.fillRect(12, cv.height - 38, 260, 26);
      ctx.fillStyle = '#fff';
      ctx.font = '600 15px Barlow, sans-serif';
      ctx.fillText(`The robot is on ${floorName(t.s).toLowerCase()}`, 22, cv.height - 20);
    }
  }
  // tool preview
  if (drag) {
    ctx.strokeStyle = '#c33a1f';
    ctx.fillStyle = 'rgba(195,58,31,.25)';
    ctx.lineWidth = 2;
    const x0 = Math.min(drag.a[0], drag.b[0]);
    const y0 = Math.min(drag.a[1], drag.b[1]);
    ctx.fillRect(x0, y0, Math.abs(drag.b[0] - drag.a[0]), Math.abs(drag.b[1] - drag.a[1]));
    ctx.strokeRect(x0, y0, Math.abs(drag.b[0] - drag.a[0]), Math.abs(drag.b[1] - drag.a[1]));
  }
  if (hover && tool === 'rescan') {
    ctx.strokeStyle = '#e5cc00';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(hover[0], hover[1], (2.5 / m.res) * sc, 0, 7);
    ctx.stroke();
  }
}

// map interaction
let drag = null;
let hover = null;
const evPt = (e) => {
  const r = cv.getBoundingClientRect();
  return [((e.clientX - r.left) / r.width) * cv.width, ((e.clientY - r.top) / r.height) * cv.height];
};
cv.addEventListener('pointermove', (e) => {
  const G = geo();
  if (!G) return;
  const p = evPt(e);
  hover = p;
  if (drag) drag.b = p;
  const tip = $('tooltip');
  const x = G.wx(p[0]);
  const z = G.wz(p[1]);
  tip.hidden = false;
  tip.textContent = `${floorName(view)} · x ${x.toFixed(1)}, z ${z.toFixed(1)}${tool ? ` · ${{goto: 'click to send the robot here', rescan: 'click to search this circle again', nogo: 'drag to mark a no-go area'}[tool]}` : ''}`;
  const r = cv.getBoundingClientRect();
  const wr = cv.parentElement.getBoundingClientRect();
  tip.style.left = `${e.clientX - wr.left + 14}px`;
  tip.style.top = `${e.clientY - wr.top + 14}px`;
  void r;
  dirty = true;
});
cv.addEventListener('pointerleave', () => {
  $('tooltip').hidden = true;
  hover = null;
  dirty = true;
});
cv.addEventListener('pointerdown', (e) => {
  if (tool !== 'nogo') return;
  drag = {a: evPt(e), b: evPt(e)};
  cv.setPointerCapture(e.pointerId);
});
cv.addEventListener('pointerup', async (e) => {
  const G = geo();
  if (!G || !tool) return;
  const p = evPt(e);
  try {
    if (tool === 'nogo' && drag) {
      const a = drag.a;
      drag = null;
      if (Math.hypot(p[0] - a[0], p[1] - a[1]) < 6) return toast('Drag across the map to draw the area', true);
      await sendCmd({type: 'nogo', s: view, x0: G.wx(a[0]), z0: G.wz(a[1]), x1: G.wx(p[0]), z1: G.wz(p[1])});
    } else if (tool === 'goto') await sendCmd({type: 'goto', s: view, x: G.wx(p[0]), z: G.wz(p[1])});
    else if (tool === 'rescan') await sendCmd({type: 'rescan', s: view, x: G.wx(p[0]), z: G.wz(p[1]), r: 2.5});
  } finally {
    setTool(null);
  }
});
function setTool(t) {
  tool = tool === t ? null : t;
  for (const b of document.querySelectorAll('[data-tool]')) b.classList.toggle('tool-on', b.dataset.tool === tool);
  cv.classList.toggle('tool', !!tool);
  dirty = true;
}

// ------------------------------------------------------------ commands
async function sendCmd(cmd) {
  try {
    const r = await api('command', {cmd});
    if (r.command.status === 'robot offline') toast('The robot is not connected: command logged, not delivered', true);
  } catch (e) {
    toast(e.message, true);
  }
}
for (const b of document.querySelectorAll('[data-cmd]'))
  b.onclick = () => {
    const c = b.dataset.cmd;
    if (c === 'teleop') return sendCmd({type: 'teleop', on: !S.tel?.teleop});
    if (c === 'rtb' && !confirm('Send the robot back to the start point now? It stops searching.')) return;
    sendCmd({type: c});
  };
for (const b of document.querySelectorAll('[data-tool]')) b.onclick = () => setTool(b.dataset.tool);
$('estop').onclick = () => sendCmd({type: 'estop'});
for (const cb of document.querySelectorAll('#layers input'))
  cb.onchange = () => {
    layers[cb.dataset.l] = cb.checked;
    dirty = true;
  };
for (const b of document.querySelectorAll('.logtabs > button'))
  b.onclick = () => {
    logTab = b.dataset.log;
    for (const q of document.querySelectorAll('.logtabs > button')) q.classList.toggle('on', q === b);
    renderLog();
  };
$('note').onsubmit = (e) => {
  e.preventDefault();
  const text = $('note-text').value.trim();
  if (!text) return;
  api('note', {text}).catch((er) => toast(er.message, true));
  $('note-text').value = '';
};

// teleop: keys held by the controlling operator, sent 10 times a second (the robot stops if they stop arriving)
const held = new Set();
const KEYS = new Set(['w', 'a', 's', 'd', 'q', 'e', 'r', 'f', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright']);
addEventListener('keydown', (e) => {
  if (e.target.tagName === 'INPUT') return;
  const k = e.key.toLowerCase();
  if (k === 'escape') setTool(null);
  if (!(S.tel?.teleop && iHold())) return;
  if (KEYS.has(k)) {
    held.add(k);
    e.preventDefault();
  }
  if ((k === 't' || k === 'c') && !e.repeat) api('teleop', {keys: {[k]: 'tap'}}).catch(() => {});
});
addEventListener('keyup', (e) => held.delete(e.key.toLowerCase()));
addEventListener('blur', () => held.clear());
let lastTele = 0;
function teleopTick() {
  if (!(S.tel?.teleop && iHold())) return;
  const t = performance.now();
  if (t - lastTele < 90) return;
  lastTele = t;
  const keys = {};
  for (const k of held) keys[k] = true;
  api('teleop', {keys}).catch(() => {});
}
setInterval(teleopTick, 100);

// ------------------------------------------------------------ loop
let uiT = 0;
function loop(now) {
  requestAnimationFrame(loop);
  if (dirty) {
    dirty = false;
    drawMap();
  }
  if (now - uiT > 400) {
    uiT = now;
    renderVitals();
    renderFloors();
    renderHealth();
    renderControl();
    renderHeader();
  }
}
requestAnimationFrame(loop);
join();
