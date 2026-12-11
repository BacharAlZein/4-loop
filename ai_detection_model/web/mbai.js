/* Morphobot live-AI bridge for morphobot-sim-v3.0.html / v2.0 (served by scripts/sim_ai_server.py).
 *
 * The sim calls three hooks that the server patches in:
 *   MBAI.want()                     -> is it time to analyse a new camera frame?
 *   MBAI.cap(renderer, scene, cam, ...) renders the onboard camera, reads the pixels and posts them to /infer
 *   MBAI.sense(ai, profile, state, t, Ck) runs every sim step with the sim's modelled outputs `ai`
 *                                   ({imp, person, ...}); returns them unchanged (SHADOW) or with the real
 *                                   model outputs substituted (MODEL DECIDES).
 *
 * The real outputs pass through the FYP2 temporal gate (morphobot/decision/temporal.py): EMA alpha 0.35,
 * latched after 4 consecutive frames above the gate, released below gate - 0.10.
 */
(function () {
  "use strict";
  const CFG = {
    W: 448, H: 252,              // analysed frame (16:9, same aspect as the sim's camera PiP)
    hz: 10,                      // frames per second sent to the models
    impGate: 0.85, personGate: 0.80,
    alpha: 0.35, confirm: 4, hyst: 0.10,
    histSec: 60, staleMs: 1500,
  };
  const PW = 392;
  window.MBAI_PW = PW;

  const C = { ink: "#1d2126", mute: "#6f7680", line: "#dde1e6", bg: "#eef0f3", or: "#e3562a",
              blue: "#2a72d6", ok: "#1f8a4c", warn: "#b7791f", standin: "#9aa1aa" };

  // ------------------------------------------------------------------ state
  const S = {
    mode: "shadow", connected: false, inflight: false, lastSend: 0, lastFail: -1e9, lastOk: 0,
    res: null, frameCanvas: null, pending: null,
    sim: { t: 0, stage: "", node: "", ai: null, paused: false },
    gImp: newGate(CFG.impGate), gPer: newGate(CFG.personGate),
    hist: [], log: [], stats: { n: 0, impAgree: 0, impN: 0, perAgree: 0, decAgree: 0, decN: 0, ms: 0 },
    decModel: "--", decStandin: "--", lastDisagree: { imp: false, per: false, dec: false },
    showCam: true, showBox: true, collapsed: false, hz: 0, hzT: [],
    versions: { t: "", p: "" },
    cap: { on: false, hz: 6, dr: true, orbit: true, episode: "ep", idx: 0, pending: 0, sent: 0, failed: 0, last: 0 },
  };

  function newGate(gate) { return { gate, ema: null, n: 0, latched: false }; }
  function gateStep(g, p) {
    if (p == null) { g.ema = null; g.n = 0; g.latched = false; return; }
    g.ema = g.ema == null ? p : CFG.alpha * p + (1 - CFG.alpha) * g.ema;
    if (!g.latched) {
      if (g.ema >= g.gate) { if (++g.n >= CFG.confirm) g.latched = true; } else g.n = 0;
    } else if (g.ema < g.gate - CFG.hyst) { g.latched = false; g.n = 0; }
  }
  // value handed to the sim's decision tree: it compares against the gate, so encode the latch in the value
  function gateFeed(g) {
    if (g.ema == null) return null;
    return g.latched ? Math.max(g.ema, g.gate) : Math.min(g.ema, g.gate - 0.001);
  }
  const fresh = () => S.res && performance.now() - S.lastOk < CFG.staleMs;

  // ------------------------------------------------------------------ hooks called by the sim
  const MBAI = {
    want() {
      const now = performance.now();
      if (S.cap.on) return S.cap.pending < 4 && now - S.cap.last >= 1000 / S.cap.hz && !!S.prof;
      if (S.inflight || now - S.lastSend < 1000 / CFG.hz) return false;
      if (!S.connected && now - S.lastFail < 2000) return false;
      return true;
    },

    cap(r, scene, cam, qt, V3, body, rig, lidT, lidF, world, ray) {
      try {
        // base pose = the sim's onboard PiP camera (camera anchor, looking 0.12 down along the body x axis)
        const pc = qt("camera"), base = new V3(1, 0, 0).applyQuaternion(body.quaternion);
        base.y -= 0.12;
        base.normalize();
        const up = new V3(0, 1, 0), origin = pc.clone().add(new V3(0.01, 0, 0));
        // the models must not see helper graphics: LiDAR fans, the robot itself, the survivors' marker rings/pins
        const hide = [lidT.fan, lidT.sweep, lidF.fan, lidF.sweep, rig.root];
        for (const l of [lidT, lidF]) if (l.points) hide.push(l.points);   // LiDAR hit dots (v3 sim)
        if (world && world.victims) for (const v of world.victims) for (const k of ["ring", "ring2", "pin"]) if (v[k]) hide.push(v[k]);
        const saved = hide.map(o => o.visible);
        hide.forEach(o => { o.visible = false; });
        const views = S.cap.on ? planViews(ray, origin, base, up, V3) : [{ k: 0, yaw: 0, pitch: 0, dx: 0, dy: 0, dz: 0, orbit: false }];
        const dr = S.cap.on && S.cap.dr ? randomizeScene(r, scene) : null;
        const pr = r.getPixelRatio();
        r.setScissorTest(true);
        r.setScissor(0, 0, CFG.W / pr, CFG.H / pr);
        r.setViewport(0, 0, CFG.W / pr, CFG.H / pr);
        try {
          for (const vw of views) {
            const { pos, fwd } = viewPose(vw, origin, base, up);
            cam.position.copy(pos);
            cam.lookAt(pos.clone().add(fwd));
            cam.updateMatrixWorld();
            r.render(scene, cam);
            const gl = r.getContext(), buf = new Uint8Array(CFG.W * CFG.H * 4);
            gl.readPixels(0, 0, CFG.W, CFG.H, gl.RGBA, gl.UNSIGNED_BYTE, buf);
            if (S.cap.on) sendCapture(buf, labelsFor(cam, world, ray, V3, vw, dr, pos));
            else send(buf);
          }
        } finally {
          r.setScissorTest(false);
          if (dr) dr.restore();
          hide.forEach((o, i) => { o.visible = saved[i]; });
        }
      } catch (e) {
        note(`capture failed: ${e.message}`, "warn");
        S.lastFail = performance.now();
      }
      return true;
    },

    sense(ai, prof, u, t, Ck, vis, nearest) {
      S.sim = { t, stage: u.auto || u.node || "", node: u.node || "", ai, paused: ai.imp === null };
      S.prof = prof; S.u = u;
      S.nearVictim = nearest ? { id: nearest.v.id, dd: nearest.dd } : null;
      if (!S.res) return ai;
      const imp = ai.imp === null ? null : gateFeed(S.gImp);
      const per = S.res.person ? gateFeed(S.gPer) : ai.person;
      const real = Object.assign({}, ai, { imp: imp === null && ai.imp !== null ? ai.imp : imp,
                                           person: per == null ? ai.person : per });
      try {
        const dm = Ck(prof, real);
        S.decModel = dm.action;
        S.decStandin = Ck(prof, ai).action;
        S.dbg = { x: u.x, v: u.v, auto: u.auto, obsH: prof.obs ? prof.obs.h : null, obsD: prof.obs ? prof.obs.d0 : null,
                  gap: prof.gap, dGap: prof.dGap, dObs: prof.dObs, near: dm.near, act: dm.action };
      } catch (e) { /* profile not ready */ }
      if (S.mode === "model" && fresh()) return real;
      return ai;
    },

    // called by the patched mission logic while it holds the drive motors at an unconfirmed obstacle
    holding(action) {
      const t = S.sim.t;
      if (!S.hold || t - S.hold.last > 1) {
        S.hold = { since: t, last: t, action };
        note(`t ${t.toFixed(1)} s · ${S.sim.stage}: drive motors halted (${action}), waiting for the camera`, "warn");
      }
      S.hold.last = t;
      S.hold.action = action;
    },
  };
  window.MBAI = MBAI;

  // ------------------------------------------------------------------ dataset capture (domain randomisation + labels)
  const U = (a, b) => a + Math.random() * (b - a);

  function viewPose(vw, origin, base, up) {
    const fwd = base.clone(), right = base.clone().cross(up).normalize();
    fwd.applyAxisAngle(up, vw.yaw * Math.PI / 180);
    fwd.applyAxisAngle(right, vw.pitch * Math.PI / 180);
    const pos = origin.clone().addScaledVector(right, vw.dx).addScaledVector(up, vw.dy).addScaledVector(base, vw.dz);
    return { pos, fwd };
  }

  // one "mount" view per capture (small jitter = calibration / vibration tolerance of the real camera mount);
  // near a survivor, up to two "orbit" views from nearby viewpoints for more detector positives.  A view whose
  // camera would end up inside a wall (ray from the real camera position hits something) is dropped.
  function planViews(ray, origin, base, up, V3) {
    const views = [{ k: 0, yaw: U(-6, 6), pitch: U(-4, 4), dx: U(-0.03, 0.03), dy: U(-0.03, 0.03), dz: 0, orbit: false }];
    if (S.cap.orbit && S.nearVictim && S.nearVictim.dd < 5) {
      for (let k = 1; k <= 2; k++) {
        const vw = { k, yaw: U(-25, 25), pitch: U(-10, 8), dx: U(-0.2, 0.2), dy: U(-0.1, 0.25), dz: U(-0.3, 0.3), orbit: true };
        const { pos } = viewPose(vw, origin, base, up);
        const d = pos.clone().sub(origin), L = d.length();
        if (L < 1e-3 || !ray(origin.x, origin.y, origin.z, d.x / L, d.y / L, d.z / L, L + 0.08)) views.push(vw);
      }
    }
    return views;
  }

  function randomizeScene(r, scene) {
    if (!S.lights) { S.lights = []; scene.traverse(o => { if (o.isLight) S.lights.push(o); }); }
    const exp0 = r.toneMappingExposure, li0 = S.lights.map(l => l.intensity);
    const fog = scene.fog && scene.fog.near !== undefined ? [scene.fog.near, scene.fog.far] : null;
    const e = U(0.55, 1.45), lk = S.lights.map(() => U(0.6, 1.4)), f = U(0.7, 1.4);
    r.toneMappingExposure = exp0 * e;
    S.lights.forEach((l, i) => { l.intensity = li0[i] * lk[i]; });
    if (fog) { scene.fog.near = fog[0] * f; scene.fog.far = fog[1] * f; }
    return {
      exp: +e.toFixed(3), light: +(lk.reduce((a, b) => a + b, 0) / Math.max(1, lk.length)).toFixed(3), fog: +f.toFixed(3),
      restore() {
        r.toneMappingExposure = exp0;
        S.lights.forEach((l, i) => { l.intensity = li0[i]; });
        if (fog) { scene.fog.near = fog[0]; scene.fog.far = fog[1]; }
      },
    };
  }

  // Labels.  Terrain: from the sim's front-LiDAR profile ahead of the robot (LiDAR-supervised self-labelling):
  //   impassable (1) = obstacle > 12 cm (above the crawl limit) within 1.8 m, or a gap below crouch height;
  //   driveable  (0) = nothing above 5 cm and no too-low gap within 2.6 m;  otherwise ambiguous (-1, not used).
  // Only for the robot's own view (mount jitter), on the ground, while the nets are active.
  // Survivors: projected 3-D box, plus the visible fraction of their 26 sample points (frustum + the sim's ray
  // caster for occlusion) -- the same visibility model the sim's own stand-in uses.
  function labelsFor(cam, world, ray, V3, vw, dr, pos) {
    const u = S.u || {}, prof = S.prof, ai = S.sim.ai;
    const meta = { episode: S.cap.episode, idx: S.cap.idx, t: +S.sim.t.toFixed(2), stage: S.sim.stage, node: S.sim.node,
      floorY: u.floorY, alt: u.alt, x: u.x, smoke: u.smoke || 0, heat: u.heat || 0, view: vw,
      dr: dr && { exp: dr.exp, light: dr.light, fog: dr.fog },
      standin: ai && { imp: ai.imp, person: ai.person, vis: ai.vis } };
    meta.terrain = null;
    if (prof && !vw.orbit && !(u.alt > 0.002) && ai && ai.imp !== null) {
      const h = prof.obs ? prof.obs.h : 0, d = prof.obs ? prof.obs.d0 : Infinity, gap = prof.gap, dg = prof.dGap;
      const tall = !!prof.obs && h > 0.12 && d < 1.8, low = gap != null && gap < 0.473 && dg < 1.8;
      const clear = (!prof.obs || h <= 0.05 || d > 2.6) && (gap == null || gap >= 0.473 || dg > 2.6);
      meta.terrain = { label: tall || low ? 1 : clear ? 0 : -1, obsH: prof.obs ? h : null,
                       obsD: prof.obs && isFinite(d) ? d : null, gap: gap, dGap: isFinite(dg) ? dg : null };
    }
    meta.victims = [];
    if (world && world.victims) {
      for (const v of world.victims) {
        let seen = 0, inFov = 0;
        for (const [x, y, z] of v.points) {
          const q = new V3(x, y, z).project(cam);
          if (q.z > 1 || Math.abs(q.x) > 1 || Math.abs(q.y) > 1) continue;
          inFov++;
          const dx = x - pos.x, dy = y - pos.y, dz = z - pos.z, L = Math.hypot(dx, dy, dz);
          if (!ray(pos.x, pos.y, pos.z, dx / L, dy / L, dz / L, L - 0.03, "victim")) seen++;
        }
        if (!inFov) continue;
        let x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9, behind = false;
        for (let c = 0; c < 8; c++) {
          const b = v.box, q = new V3(c & 1 ? b.max.x : b.min.x, c & 2 ? b.max.y : b.min.y, c & 4 ? b.max.z : b.min.z).project(cam);
          if (q.z > 1) behind = true;
          const px = (q.x * 0.5 + 0.5) * CFG.W, py = (-q.y * 0.5 + 0.5) * CFG.H;
          x0 = Math.min(x0, px); x1 = Math.max(x1, px); y0 = Math.min(y0, py); y1 = Math.max(y1, py);
        }
        if (behind) continue;
        const c = (v.box.min.clone ? v.box.min.clone().add(v.box.max).multiplyScalar(0.5) : null);
        meta.victims.push({ id: v.id, vis: +(seen / v.points.length).toFixed(3), inFov: +(inFov / v.points.length).toFixed(3),
          box: [Math.max(0, x0), Math.max(0, y0), Math.min(CFG.W, x1), Math.min(CFG.H, y1)].map(a => +a.toFixed(1)),
          dist: c ? +c.distanceTo(pos).toFixed(2) : null });
      }
    }
    return meta;
  }

  let capEnc = null, capCtx = null;
  function sendCapture(buf, meta) {
    const { W, H } = CFG;
    if (!capEnc) { capEnc = document.createElement("canvas"); capEnc.width = W; capEnc.height = H; capCtx = capEnc.getContext("2d"); }
    const img = capCtx.createImageData(W, H), row = W * 4;
    for (let y = 0; y < H; y++) img.data.set(buf.subarray((H - 1 - y) * row, (H - y) * row), y * row);
    S.cap.pending++; S.cap.last = performance.now();
    fetch("/capture", { method: "POST", body: img.data, headers: { "Content-Type": "application/octet-stream",
      "X-Width": String(W), "X-Height": String(H), "X-Meta": encodeURIComponent(JSON.stringify(meta)) } })
      .then(r => { if (!r.ok) throw new Error(r.status); S.cap.sent++; })
      .catch(() => { S.cap.failed++; })
      .finally(() => { S.cap.pending--; });
    if (meta.view.k === 0) S.cap.idx++;
  }

  // ------------------------------------------------------------------ live test: degrade what the models see
  // Applied to the frame sent to the networks only (the sim's own view is untouched), so the user can watch the
  // real models -- and, in MODEL DECIDES, the robot -- react.  Smoke = blend towards grey; dark = 25 % exposure;
  // noise = sensor noise sigma 0.1; lens = a dirt blob over a third of the lens.
  function perturb(d, W, H) {
    const m = S.perturb;
    if (!m || m === "none") return;
    if (m === "smoke") for (let i = 0; i < d.length; i += 4) { d[i] = d[i] * 0.4 + 114; d[i + 1] = d[i + 1] * 0.4 + 113; d[i + 2] = d[i + 2] * 0.4 + 109; }
    else if (m === "dark") for (let i = 0; i < d.length; i += 4) { d[i] *= 0.25; d[i + 1] *= 0.25; d[i + 2] *= 0.25; }
    else if (m === "noise") for (let i = 0; i < d.length; i += 4) {
      const n = (Math.random() + Math.random() + Math.random() - 1.5) * 2 * 25.5;
      d[i] += n; d[i + 1] += n * 0.9 + (Math.random() - 0.5) * 10; d[i + 2] += n * 1.1;
    } else if (m === "lens") {
      const cx = W * 0.38, cy = H * 0.55, rx = W * 0.3, ry = H * 0.42;
      for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
        const q = ((x - cx) / rx) ** 2 + ((y - cy) / ry) ** 2;
        if (q < 1) { const i = (y * W + x) * 4, a = q > 0.8 ? (1 - q) * 5 : 1; d[i] = d[i] * (1 - a) + 28 * a; d[i + 1] = d[i + 1] * (1 - a) + 24 * a; d[i + 2] = d[i + 2] * (1 - a) + 20 * a; }
      }
    }
  }

  // ------------------------------------------------------------------ frame -> server
  let enc = null, encCtx = null;
  function send(buf) {
    const { W, H } = CFG;
    if (!enc) { enc = document.createElement("canvas"); enc.width = W; enc.height = H; encCtx = enc.getContext("2d"); }
    const img = encCtx.createImageData(W, H), row = W * 4;
    for (let y = 0; y < H; y++) img.data.set(buf.subarray((H - 1 - y) * row, (H - y) * row), y * row);
    perturb(img.data, W, H);
    encCtx.putImageData(img, 0, 0);
    S.inflight = true;
    S.lastSend = performance.now();
    const snap = { t: S.sim.t, stage: S.sim.stage, ai: S.sim.ai, paused: S.sim.paused };
    const frame = document.createElement("canvas");
    frame.width = W; frame.height = H; frame.getContext("2d").putImageData(img, 0, 0);
    // raw RGBA over localhost: faster than JPEG-encoding every frame in the browser
    const hdr = { "Content-Type": "application/octet-stream", "X-Width": String(W), "X-Height": String(H),
                  "X-Sim-Time": snap.t.toFixed(2), "X-Stage": snap.stage, "X-Node": S.sim.node, "X-Mode": S.mode,
                  "X-Paused": snap.paused ? "1" : "0",
                  "X-Standin-Imp": snap.ai && snap.ai.imp != null ? snap.ai.imp.toFixed(4) : "",
                  "X-Standin-Person": snap.ai ? snap.ai.person.toFixed(4) : "" };
    const t0 = performance.now();
    fetch("/infer", { method: "POST", body: img.data, headers: hdr })
      .then(r => r.json())
      .then(out => {
        if (out.error) throw new Error(out.error);
        onResult(out, frame, snap, performance.now() - t0);
      })
      .catch(e => {
        if (S.connected) note(`model server unreachable (${e.message})`, "warn");
        S.connected = false; S.lastFail = performance.now();
      })
      .finally(() => { S.inflight = false; });
  }

  function onResult(out, frame, snap, rtt) {
    if (!S.connected) note("model server connected", "ok");
    S.connected = true; S.lastOk = performance.now();
    S.res = out; S.frameCanvas = frame;
    const now = performance.now();
    S.hzT.push(now); while (S.hzT.length && now - S.hzT[0] > 2000) S.hzT.shift();
    S.hz = S.hzT.length / 2;

    // temporal gates (TerrainNet pauses with the sim's nets: in flight / transforming)
    gateStep(S.gImp, snap.paused ? null : out.p_imp);
    if (out.person) gateStep(S.gPer, out.person.p);

    const st = S.stats, ai = snap.ai;
    st.n++; st.ms += rtt;
    if (ai && !snap.paused && ai.imp != null) {
      st.impN++;
      const a = S.gImp.latched === ai.imp >= CFG.impGate;
      st.impAgree += a;
      flag("imp", !a, snap, a ? "" : `TerrainNet ${S.gImp.latched ? "passes" : "below"} 85 % gate, stand-in ${pct(ai.imp)}`);
    }
    if (ai && out.person) {
      const a = S.gPer.latched === ai.person >= CFG.personGate;
      st.perAgree += a;
      flag("per", !a, snap, a ? "" : `Person detector ${S.gPer.latched ? "fires" : "silent"}, stand-in ${pct(ai.person)}`);
    }
    if (S.decModel !== "--") {
      st.decN++;
      const a = S.decModel === S.decStandin;
      st.decAgree += a;
      flag("dec", !a, snap, a ? "" : `decision ${S.decModel} with model vs ${S.decStandin} with stand-in`);
    }
    S.hist.push({ t: snap.t, imp: snap.paused ? null : out.p_imp, impG: snap.paused ? null : S.gImp.ema,
                  impS: ai ? ai.imp : null, per: out.person ? out.person.p : null,
                  perG: out.person ? S.gPer.ema : null, perS: ai ? ai.person : null });
    while (S.hist.length && snap.t - S.hist[0].t > CFG.histSec) S.hist.shift();
    if (S.hist.length > 1 && S.hist[S.hist.length - 1].t < S.hist[S.hist.length - 2].t) S.hist = S.hist.slice(-1); // sim reset
    render();
  }

  function flag(key, dis, snap, text) {
    if (dis && !S.lastDisagree[key]) note(`t ${snap.t.toFixed(1)} s · ${snap.stage}: ${text}`, "dis");
    if (!dis && S.lastDisagree[key]) note(`t ${snap.t.toFixed(1)} s · ${key === "dec" ? "decisions" : key === "imp" ? "TerrainNet" : "person detector"} agree again`, "ok");
    S.lastDisagree[key] = dis;
  }
  function note(text, kind) {
    S.log.unshift({ text, kind });
    S.log.length = Math.min(S.log.length, 40);
    renderLog();
  }
  const pct = v => (v == null ? "--" : `${(v * 100).toFixed(0)} %`);

  // ------------------------------------------------------------------ panel
  const css = `
  #mbai{position:fixed;top:0;right:0;bottom:0;width:${PW}px;background:#fff;border-left:1px solid ${C.line};
    font:12px/1.45 Inter,system-ui,-apple-system,"Segoe UI",sans-serif;color:${C.ink};z-index:50;display:flex;flex-direction:column;
    font-variant-numeric:tabular-nums;transition:transform .2s}
  #mbai.col{transform:translateX(${PW - 28}px)}
  #mbai .sc{overflow-y:auto;padding:14px 16px 18px;display:flex;flex-direction:column;gap:14px}
  #mbai .mono{font-family:"JetBrains Mono",ui-monospace,Consolas,monospace}
  #mbai .hd{display:flex;align-items:center;gap:8px}
  #mbai .ttl{font-weight:700;letter-spacing:1.4px;font-size:11px}
  #mbai .sub{color:${C.mute};font-size:11px}
  #mbai .lbl{font-size:9.5px;letter-spacing:1.2px;font-weight:700;color:${C.mute};text-transform:uppercase}
  #mbai .dot{width:8px;height:8px;border-radius:50%;background:${C.standin};flex:none}
  #mbai .dot.on{background:${C.ok}} #mbai .dot.off{background:${C.or}}
  #mbai .seg{display:grid;grid-template-columns:1fr 1fr;border:1px solid ${C.ink};border-radius:4px;overflow:hidden}
  #mbai .seg button{all:unset;cursor:pointer;padding:7px 8px;text-align:center;font-weight:700;font-size:10.5px;letter-spacing:.8px}
  #mbai .seg button.on{background:${C.ink};color:#fff}
  #mbai .seg button:focus-visible,#mbai .tg:focus-visible,#mbai .colb:focus-visible{outline:2px solid ${C.blue};outline-offset:1px}
  #mbai .fr{position:relative;border-radius:3px;overflow:hidden;background:${C.bg};aspect-ratio:16/9}
  #mbai .fr canvas{position:absolute;inset:0;width:100%;height:100%}
  #mbai .tgs{display:flex;gap:6px;flex-wrap:wrap}
  #mbai .tg{all:unset;cursor:pointer;border:1px solid ${C.line};border-radius:3px;padding:2px 7px;font-size:10px;font-weight:600;color:${C.mute}}
  #mbai .tg.on{border-color:${C.ink};color:${C.ink}}
  #mbai table{border-collapse:collapse;width:100%}
  #mbai th{font-size:9px;letter-spacing:1px;color:${C.mute};text-align:right;font-weight:700;padding:0 0 4px}
  #mbai th:first-child,#mbai td:first-child{text-align:left}
  #mbai td{padding:5px 0;border-top:1px solid ${C.line};text-align:right;font-family:"JetBrains Mono",ui-monospace,Consolas,monospace;font-size:12px}
  #mbai td b{font-size:15px}
  #mbai .chip{display:inline-block;font-size:9px;font-weight:700;letter-spacing:.8px;padding:1px 5px;border-radius:2px;border:1px solid currentColor}
  #mbai .pass{color:${C.or}} #mbai .hold{color:${C.mute}} #mbai .okc{color:${C.ok}} #mbai .wc{color:${C.warn}}
  #mbai .dec{display:grid;grid-template-columns:auto 1fr;gap:3px 10px;align-items:baseline}
  #mbai .dec b{font-family:"JetBrains Mono",ui-monospace,Consolas,monospace;font-size:12px}
  #mbai .chart{width:100%;height:96px;display:block}
  #mbai .leg{display:flex;gap:10px;flex-wrap:wrap;color:${C.mute};font-size:10px}
  #mbai .leg i{display:inline-block;width:14px;height:0;border-top:2px solid;vertical-align:middle;margin-right:4px}
  #mbai .stats{display:grid;grid-template-columns:1fr 1fr;gap:1px;background:${C.line};border:1px solid ${C.line}}
  #mbai .stats div{background:#fff;padding:6px 8px;display:flex;flex-direction:column}
  #mbai .stats b{font-family:"JetBrains Mono",ui-monospace,Consolas,monospace;font-size:14px}
  #mbai .log{list-style:none;margin:0;padding:0;display:flex;flex-direction:column;gap:3px;font-size:11px}
  #mbai .log li{padding-left:9px;border-left:2px solid ${C.line}}
  #mbai .log li.dis{border-color:${C.or}} #mbai .log li.ok{border-color:${C.ok}} #mbai .log li.warn{border-color:${C.warn}}
  #mbai .banner{background:#fff4e5;border:1px solid ${C.warn};color:#7a4b06;padding:6px 8px;border-radius:3px;font-size:11px}
  #mbai .colb{all:unset;cursor:pointer;position:absolute;left:0;top:0;bottom:0;width:0}
  #mbai.col .colb{width:28px;background:#fff}
  #mbai .x{all:unset;cursor:pointer;margin-left:auto;color:${C.mute};font-size:16px;padding:0 4px}
  `;

  let el = {};
  function build() {
    const st = document.createElement("style"); st.textContent = css; document.head.appendChild(st);
    const p = document.createElement("div"); p.id = "mbai";
    p.innerHTML = `
      <button class="colb" title="Show live AI panel" aria-label="Show live AI panel"></button>
      <div class="sc">
        <div class="hd"><span class="dot" id="mb-dot"></span><span class="ttl">LIVE AI · REAL MODELS</span>
          <button class="x" id="mb-hide" title="Hide panel" aria-label="Hide panel">›</button></div>
        <div class="sub" id="mb-conn">Connecting to the model server…</div>
        <div class="seg" role="group" aria-label="Who decides">
          <button id="mb-shadow" class="on">MODEL WATCHES</button><button id="mb-model">MODEL DECIDES</button></div>
        <div class="sub" id="mb-modehelp"></div>
        <div id="mb-banner" class="banner" hidden></div>
        <div style="display:flex;flex-direction:column;gap:6px">
          <span class="lbl">Test the models live: degrade the camera feed</span>
          <div class="tgs" id="mb-pert">
            <button class="tg on" data-p="none">CLEAN</button><button class="tg" data-p="smoke">SMOKE</button>
            <button class="tg" data-p="dark">DARK</button><button class="tg" data-p="noise">NOISE</button>
            <button class="tg" data-p="lens">DIRTY LENS</button></div>
        </div>
        <div style="display:flex;flex-direction:column;gap:6px">
          <div class="hd"><span class="lbl">What the models see</span><span class="sub" id="mb-frame-t" style="margin-left:auto"></span></div>
          <div class="fr"><canvas id="mb-frame" width="${CFG.W}" height="${CFG.H}"></canvas><canvas id="mb-over" width="${CFG.W}" height="${CFG.H}"></canvas></div>
          <div class="tgs"><button class="tg on" id="mb-tcam">EVIDENCE MAP</button><button class="tg on" id="mb-tbox">PERSON BOX</button></div>
          <div class="sub">Evidence map: <span style="color:${C.or};font-weight:700">orange</span> regions push MobileNetV2 towards
            “impassable”, <span style="color:${C.blue};font-weight:700">blue</span> towards “driveable”.</div>
        </div>
        <table>
          <thead><tr><th></th><th>FRAME</th><th>GATED</th><th>STAND-IN</th><th>GATE</th></tr></thead>
          <tbody>
            <tr><td><span id="mb-tname">TerrainNet</span><div class="sub">P(impassable)</div></td><td id="mb-i1">--</td><td><b id="mb-i2">--</b></td><td id="mb-i3">--</td><td id="mb-i4">85 %</td></tr>
            <tr><td><span id="mb-pname">Person detector</span><div class="sub">P(person)</div></td><td id="mb-p1">--</td><td><b id="mb-p2">--</b></td><td id="mb-p3">--</td><td id="mb-p4">80 %</td></tr>
          </tbody>
        </table>
        <div class="dec">
          <span class="lbl">Stage</span><b id="mb-stage">--</b>
          <span class="lbl">With models</span><b id="mb-dm">--</b>
          <span class="lbl">With stand-in</span><b id="mb-ds">--</b>
          <span class="lbl">Drive motors</span><b id="mb-hold">--</b>
        </div>
        <div style="display:flex;flex-direction:column;gap:4px">
          <span class="lbl">P(impassable), last ${CFG.histSec} s of sim time</span>
          <canvas class="chart" id="mb-c1" width="720" height="192"></canvas>
          <span class="lbl" style="margin-top:6px">P(person)</span>
          <canvas class="chart" id="mb-c2" width="720" height="192"></canvas>
          <div class="leg"><span><i style="border-color:${C.blue};border-top-width:1px;opacity:.6"></i>model, per frame</span>
            <span><i style="border-color:${C.ink}"></i>model, gated</span>
            <span><i style="border-color:${C.standin};border-top-style:dashed"></i>sim stand-in</span></div>
        </div>
        <div class="stats">
          <div><span class="sub">Frames analysed</span><b id="mb-n">0</b></div>
          <div><span class="sub">Rate · round trip</span><b id="mb-hz">--</b></div>
          <div><span class="sub">TerrainNet gate agrees</span><b id="mb-ai">--</b></div>
          <div><span class="sub">Person gate agrees</span><b id="mb-ap">--</b></div>
          <div><span class="sub">Same decision</span><b id="mb-ad">--</b></div>
          <div><span class="sub">Model time (terrain · person)</span><b id="mb-ms">--</b></div>
        </div>
        <div style="display:flex;flex-direction:column;gap:6px">
          <span class="lbl">Events</span><ul class="log" id="mb-log"></ul></div>
        <div class="sub">The models were trained on photos (Places365, COCO). These frames are renders, so a
          disagreement with the stand-in measures the gap between the sim's graphics and real images as much as the model.
          Each analysed frame is logged by the server to <span class="mono">outputs/sim_ai/</span>.</div>
      </div>`;
    document.body.appendChild(p);
    const $ = id => p.querySelector("#" + id);
    el = { p, $, frame: $("mb-frame").getContext("2d"), over: $("mb-over").getContext("2d") };
    $("mb-shadow").onclick = () => setMode("shadow");
    $("mb-model").onclick = () => setMode("model");
    $("mb-tcam").onclick = e => { S.showCam = !S.showCam; e.target.classList.toggle("on", S.showCam); drawOverlay(); };
    $("mb-tbox").onclick = e => { S.showBox = !S.showBox; e.target.classList.toggle("on", S.showBox); drawOverlay(); };
    $("mb-hide").onclick = () => collapse(true);
    p.querySelectorAll("#mb-pert .tg").forEach(b => { b.onclick = () => {
      S.perturb = b.dataset.p;
      p.querySelectorAll("#mb-pert .tg").forEach(o => o.classList.toggle("on", o === b));
      note(`camera feed to the models: ${b.textContent.toLowerCase()}`, b.dataset.p === "none" ? "ok" : "warn");
    }; });
    p.querySelector(".colb").onclick = () => collapse(false);
    // keep the sim's keyboard shortcuts from firing while the panel has focus
    p.addEventListener("keydown", e => e.stopPropagation());
    setMode("shadow");
    fetch("/health").then(r => r.json()).then(h => {
      S.versions = { t: h.terrain_version || "", p: h.person_version || "" };
      $("mb-tname").textContent = `TerrainNet ${S.versions.t}`;
      $("mb-pname").textContent = h.person ? `PersonNet ${S.versions.p.replace("person_", "")}` : "Person detector";
      $("mb-conn").textContent = `Server ready · TerrainNet ${h.terrain_version || "v2"} (T = ${h.temperature.toFixed(3)})` +
        (h.person ? ` · person detector ${h.person_version || "coco"}` : " · person detector off");
    }).catch(() => { $("mb-conn").textContent = "Model server not found. Start it with: python scripts/sim_ai_server.py"; });
    setInterval(tick, 250);
  }

  function collapse(c) {
    S.collapsed = c; el.p.classList.toggle("col", c);
    window.MBAI_PW = c ? 28 : PW;
    dispatchEvent(new Event("resize"));
  }

  function setMode(m) {
    S.mode = m;
    el.$("mb-shadow").classList.toggle("on", m === "shadow");
    el.$("mb-model").classList.toggle("on", m === "model");
    el.$("mb-modehelp").textContent = m === "shadow"
      ? "The sim's stand-in values drive the robot. The real models run alongside on the same camera view, so you can compare them."
      : "The real model outputs, after the temporal gate, replace the stand-ins in the decision tree. The LiDAR rules are unchanged.";
    note(m === "shadow" ? "mode: model watches (stand-in decides)" : "mode: model decides", "ok");
    tick();
  }

  function tick() {
    if (!el.p) return;
    const $ = el.$;
    const live = fresh();
    $("mb-dot").className = "dot " + (live ? "on" : S.connected ? "" : "off");
    const b = $("mb-banner");
    if (S.mode === "model" && !live) {
      b.hidden = false;
      b.textContent = "No fresh model output: the sim is using its stand-in values until the server answers again.";
    } else b.hidden = true;
    $("mb-stage").textContent = S.sim.stage || "--";
    if (S.cap.on) $("mb-conn").textContent = `Capturing dataset episode ${S.cap.episode}: ${S.cap.sent} frames saved` +
      (S.cap.failed ? `, ${S.cap.failed} failed` : "");
    const held = S.hold && S.sim.t - S.hold.last < 0.5;
    $("mb-hold").textContent = held ? `HALTED ${(S.sim.t - S.hold.since).toFixed(0)} s · ${S.hold.action}` : "free";
    $("mb-hold").style.color = held ? C.warn : C.ink;
    // relabel the sim's own AI panel caption while the real models are in control
    if (!S.caption) S.caption = [...document.querySelectorAll("#app div")].find(d => d.textContent.startsWith("MODELLED OUTPUTS"));
    if (S.caption) {
      const live = S.mode === "model" && fresh();
      S.caption.textContent = live ? `LIVE · REAL MODELS (TERRAINNET ${(S.versions.t || "").toUpperCase()} + PERSONNET ${(S.versions.p || "").replace("person_", "").toUpperCase()})` : "MODELLED OUTPUTS · STAND-IN FOR THE NETS";
      S.caption.style.color = live ? C.or : "#a3a9b1";
    }
    setDec($("mb-dm"), S.decModel, S.decModel !== S.decStandin);
    setDec($("mb-ds"), S.decStandin, false);
    const ai = S.sim.ai;
    $("mb-i3").textContent = ai ? (ai.imp == null ? "paused" : pct(ai.imp)) : "--";
    $("mb-p3").textContent = ai ? pct(ai.person) : "--";
  }
  function setDec(node, v, warn) {
    node.textContent = v;
    node.style.color = warn ? C.or : C.ink;
  }

  function render() {
    if (!el.p) return;
    const $ = el.$, r = S.res;
    el.frame.drawImage(S.frameCanvas, 0, 0);
    drawOverlay();
    $("mb-frame-t").textContent = `sim t ${S.sim.t.toFixed(1)} s`;
    const paused = S.sim.paused;
    $("mb-i1").textContent = paused ? "paused" : pct(r.p_imp);
    $("mb-i2").innerHTML = paused ? "--" : `${pct(S.gImp.ema)}`;
    $("mb-i4").innerHTML = paused ? `<span class="chip hold">PAUSED</span>` :
      S.gImp.latched ? `<span class="chip pass">PASS</span>` : `<span class="chip hold">${S.gImp.n ? S.gImp.n + "/4" : "BELOW"}</span>`;
    if (r.person) {
      $("mb-p1").textContent = pct(r.person.p);
      $("mb-p2").textContent = pct(S.gPer.ema);
      $("mb-p4").innerHTML = S.gPer.latched ? `<span class="chip pass">PASS</span>` : `<span class="chip hold">${S.gPer.n ? S.gPer.n + "/4" : "BELOW"}</span>`;
    } else { $("mb-p1").textContent = "off"; $("mb-p2").textContent = "--"; $("mb-p4").textContent = "--"; }
    const st = S.stats;
    $("mb-n").textContent = st.n;
    $("mb-hz").textContent = `${S.hz.toFixed(1)} Hz · ${(st.ms / Math.max(1, st.n)).toFixed(0)} ms`;
    $("mb-ai").textContent = st.impN ? `${(100 * st.impAgree / st.impN).toFixed(0)} %` : "--";
    $("mb-ap").textContent = r.person ? `${(100 * st.perAgree / st.n).toFixed(0)} %` : "--";
    $("mb-ad").textContent = st.decN ? `${(100 * st.decAgree / st.decN).toFixed(0)} %` : "--";
    $("mb-ms").textContent = `${r.ms.terrain.toFixed(0)} · ${r.ms.person.toFixed(0)} ms`;
    chart($("mb-c1"), "imp", "impG", "impS", CFG.impGate);
    chart($("mb-c2"), "per", "perG", "perS", CFG.personGate);
    tick();
  }

  let camCanvas = null;
  function drawOverlay() {
    const o = el.over, r = S.res;
    o.clearRect(0, 0, CFG.W, CFG.H);
    if (!r) return;
    if (S.showCam && r.cam && !S.sim.paused) {
      const [h, w] = r.cam_hw;
      if (!camCanvas) { camCanvas = document.createElement("canvas"); }
      camCanvas.width = w; camCanvas.height = h;
      const cx = camCanvas.getContext("2d"), im = cx.createImageData(w, h);
      r.cam.forEach((v, i) => {
        const a = Math.min(1, Math.abs(v)), rgb = v > 0 ? [227, 86, 42] : [42, 114, 214];
        im.data.set([rgb[0], rgb[1], rgb[2], Math.round(a * a * 170)], i * 4);
      });
      cx.putImageData(im, 0, 0);
      o.imageSmoothingEnabled = true; o.imageSmoothingQuality = "high";
      o.drawImage(camCanvas, 0, 0, CFG.W, CFG.H);
    }
    if (S.showBox && r.person && r.person.box && r.person.p >= 0.3) {
      const [x1, y1, x2, y2] = r.person.box, sx = CFG.W / r.size[0], sy = CFG.H / r.size[1];
      const pass = r.person.p >= CFG.personGate;
      o.strokeStyle = C.or; o.lineWidth = 3; o.setLineDash(pass ? [] : [8, 6]);
      o.strokeRect(x1 * sx, y1 * sy, (x2 - x1) * sx, (y2 - y1) * sy);
      o.setLineDash([]);
      o.font = "700 18px Inter, system-ui, sans-serif";
      const label = `person ${pct(r.person.p)}`, tw = o.measureText(label).width + 10;
      o.fillStyle = C.or; o.fillRect(x1 * sx, Math.max(0, y1 * sy - 24), tw, 24);
      o.fillStyle = "#fff"; o.fillText(label, x1 * sx + 5, Math.max(18, y1 * sy - 6));
    }
  }

  function chart(cv, kRaw, kGate, kStand, gate) {
    const c = cv.getContext("2d"), W = cv.width, H = cv.height, pl = 46, pr = 8, pt = 8, pb = 26;
    c.clearRect(0, 0, W, H);
    const hs = S.hist;
    const tMax = hs.length ? hs[hs.length - 1].t : 0, tMin = tMax - CFG.histSec;
    const X = t => pl + (t - tMin) / CFG.histSec * (W - pl - pr), Y = v => pt + (1 - v) * (H - pt - pb);
    c.font = "20px 'JetBrains Mono', ui-monospace, monospace"; c.fillStyle = C.mute; c.strokeStyle = C.line; c.lineWidth = 2;
    for (const v of [0, 0.5, 1]) {
      c.beginPath(); c.moveTo(pl, Y(v)); c.lineTo(W - pr, Y(v)); c.stroke();
      c.textAlign = "right"; c.textBaseline = "middle"; c.fillText(v.toFixed(1), pl - 8, Y(v));
    }
    c.textAlign = "left"; c.textBaseline = "alphabetic";
    c.fillText(`${Math.max(0, tMin).toFixed(0)} s`, pl, H - 4);
    c.textAlign = "right"; c.fillText(`${tMax.toFixed(0)} s`, W - pr, H - 4);
    c.strokeStyle = C.or; c.setLineDash([6, 6]); c.beginPath(); c.moveTo(pl, Y(gate)); c.lineTo(W - pr, Y(gate)); c.stroke();
    c.setLineDash([]);
    const line = (k, color, w, dash, alpha) => {
      c.strokeStyle = color; c.lineWidth = w; c.setLineDash(dash || []); c.globalAlpha = alpha || 1;
      c.beginPath(); let on = false;
      for (const h of hs) {
        const v = h[k];
        if (v == null) { on = false; continue; }
        if (!on) { c.moveTo(X(h.t), Y(v)); on = true; } else c.lineTo(X(h.t), Y(v));
      }
      c.stroke(); c.setLineDash([]); c.globalAlpha = 1;
    };
    line(kStand, C.standin, 3, [8, 6]);
    line(kRaw, C.blue, 2, null, 0.55);
    line(kGate, C.ink, 4);
  }

  function renderLog() {
    if (!el.p) return;
    el.$("mb-log").innerHTML = S.log.slice(0, 10).map(l => `<li class="${l.kind}">${l.text}</li>`).join("");
  }

  // test / debugging hook
  MBAI.state = () => ({ mode: S.mode, connected: S.connected, sim: { t: S.sim.t, stage: S.sim.stage, ai: S.sim.ai },
    res: S.res && { p_imp: S.res.p_imp, person: S.res.person, ms: S.res.ms }, gImp: S.gImp, gPer: S.gPer,
    dec: [S.decModel, S.decStandin], stats: S.stats, hold: S.hold || null, dbg: S.dbg || null, perturb: S.perturb || "none",
    report: S.u && S.u.report ? JSON.parse(JSON.stringify(S.u.report)) : null,
    victims: S.u && S.u.victims ? JSON.parse(JSON.stringify(S.u.victims)) : null,
    o2: S.u && S.u.o2 ? S.u.o2.state : null, log: S.log.slice(0, 40) });
  MBAI.setMode = m => setMode(m);
  MBAI.setPerturb = m => { const b = document.querySelector(`#mb-pert .tg[data-p="${m}"]`); if (b) b.click(); };
  MBAI.startCapture = (opts = {}) => { Object.assign(S.cap, opts, { on: true }); note(`capture started: ${S.cap.episode}`, "ok"); };
  MBAI.stopCapture = () => { S.cap.on = false; return { sent: S.cap.sent, failed: S.cap.failed, idx: S.cap.idx }; };
  MBAI.capStats = () => ({ on: S.cap.on, sent: S.cap.sent, failed: S.cap.failed, pending: S.cap.pending, idx: S.cap.idx });
  MBAI.frameDataURL = () => (S.frameCanvas ? S.frameCanvas.toDataURL("image/png") : null);

  if (document.readyState === "loading") document.addEventListener("DOMContentLoaded", build); else build();
})();
