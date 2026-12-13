// v4.0 the trained networks, running IN THE PAGE (ONNX Runtime Web, WebAssembly) on the robot's rendered camera:
//   TerrainNet v3 (MobileNetV2, ai_detection_model/outputs/terrain_v3)  → calibrated P(impassable), 85 % gate
//   PersonNet v3  (SSDLite-MobileNetV3, outputs/person_v3)               → P(person) + box, 80 % gate
// No Python server: the same .onnx files the Raspberry Pi 5 runs. Pre/post-processing is a line-by-line port of
// morphobot/perception/terrain_net.py and person_net.py (resize, ImageNet normalisation, temperature-calibrated
// softmax; SSD anchor decoding with the box-coder weights, score threshold, top-k, NMS). Both outputs then go
// through the robot's temporal gate (morphobot/decision/temporal.py: EMA 0.35, 4 frames, hysteresis 0.10).
// If the models cannot be loaded (opened from file://, no WebAssembly), the page says so and falls back to the
// MODELLED stand-ins from the scene geometry, clearly labelled.
const BASE = new URL('../ai_detection_model/outputs/', import.meta.url).href;
export const CAM = {W: 448, H: 252, vfov: 64};
CAM.hfov = 2 * Math.atan(Math.tan((CAM.vfov * Math.PI) / 360) * (CAM.W / CAM.H)); // rad (≈ 96°)

export class Gate {
  constructor(gate, alpha = 0.35, n = 4, hyst = 0.1) {
    Object.assign(this, {gate, alpha, n, hyst});
    this.reset();
  }
  reset() {
    this.ema = null;
    this.count = 0;
    this.latched = false;
    this.value = 0;
  }
  update(p) {
    this.ema = this.ema == null ? p : this.alpha * p + (1 - this.alpha) * this.ema;
    if (this.ema >= this.gate) {
      this.count++;
      if (this.count >= this.n) this.latched = true;
    } else {
      this.count = 0;
      if (this.ema < this.gate - this.hyst) this.latched = false;
    }
    this.value = this.latched ? Math.max(this.ema, this.gate) : Math.min(this.ema, this.gate - 1e-6);
    return this.value;
  }
}

// .npy (float32, C order) → {shape, data}
function parseNpy(buf) {
  const u8 = new Uint8Array(buf);
  const hl = u8[8] | (u8[9] << 8);
  const header = new TextDecoder().decode(u8.slice(10, 10 + hl));
  const shape = header.match(/'shape':\s*\(([^)]*)\)/)[1].split(',').filter((s) => s.trim()).map(Number);
  if (!/<f4/.test(header)) throw new Error('anchors.npy: expected float32');
  return {shape, data: new Float32Array(buf.slice(10 + hl))};
}

export function createAI() {
  const A = {
    status: 'loading',
    detail: 'loading ONNX Runtime Web…',
    source: 'MODELLED', // 'NETWORKS' once both sessions are up
    busy: false,
    frames: 0,
    ms: {terrain: 0, person: 0},
    last: null, // last result
    gateT: new Gate(0.85),
    gateP: new Gate(0.8),
    degrade: 'none',
    smoke: 0,
    useNets: true,
  };
  const cv = typeof OffscreenCanvas !== 'undefined' ? (w, h) => new OffscreenCanvas(w, h) : (w, h) => Object.assign(document.createElement('canvas'), {width: w, height: h});
  const src = cv(CAM.W, CAM.H);
  const sctx = src.getContext('2d', {willReadFrequently: true});
  const c224 = cv(224, 224);
  const x224 = c224.getContext('2d', {willReadFrequently: true});
  const c320 = cv(320, 320);
  const x320 = c320.getContext('2d', {willReadFrequently: true});
  let ort = null;
  let terrain = null;
  let person = null;
  let tMeta = null;
  let pMeta = null;
  let anchors = null;

  A.load = async (opts = {}) => {
    try {
      ort = await import('./vendor/ort.wasm.min.mjs');
      ort.env.wasm.wasmPaths = new URL('./vendor/', import.meta.url).href;
      ort.env.wasm.numThreads = globalThis.crossOriginIsolated ? Math.min(4, navigator.hardwareConcurrency || 2) : 1;
      // run the networks in ONNX Runtime's own worker so the simulation and the 3D view never wait for them
      ort.env.wasm.proxy = !opts.noProxy;
      const get = async (p) => {
        const r = await fetch(BASE + p);
        if (!r.ok) throw new Error(`${p}: HTTP ${r.status}`);
        return r;
      };
      A.detail = 'loading TerrainNet v3…';
      tMeta = await (await get('terrain_v3/onnx/terrain_model.json')).json();
      const tFile = opts.int8 ? 'terrain_v3/onnx/terrain_model_int8.onnx' : 'terrain_v3/onnx/terrain_model.onnx';
      terrain = await ort.InferenceSession.create(new Uint8Array(await (await get(tFile)).arrayBuffer()), {executionProviders: ['wasm']});
      A.detail = 'loading PersonNet v3…';
      pMeta = await (await get('person_v3/onnx/person_detector.json')).json();
      anchors = parseNpy(await (await get('person_v3/onnx/anchors.npy')).arrayBuffer());
      const pFile = opts.fp32 ? 'person_v3/onnx/person_detector.onnx' : 'person_v3/onnx/person_detector_int8.onnx';
      person = await ort.InferenceSession.create(new Uint8Array(await (await get(pFile)).arrayBuffer()), {executionProviders: ['wasm']});
      A.files = [tFile, pFile];
      A.status = 'ready';
      A.source = 'NETWORKS';
      A.detail = `TerrainNet ${tFile.split('/').pop()} · PersonNet ${pFile.split('/').pop()} · WASM ×${ort.env.wasm.numThreads}${ort.env.wasm.proxy ? ' in a worker' : ''}`;
    } catch (e) {
      A.status = 'failed';
      A.source = 'MODELLED';
      A.detail = `networks not loaded (${e.message || e}). Serve the repo over http (see README); using MODELLED stand-ins`;
      console.warn('[v4 ai]', e);
    }
    return A.status;
  };

  // camera degradations to test the networks live (same four as the v3 AI panel)
  function degrade(img) {
    const d = img.data;
    const m = A.degrade;
    const k = A.smoke || 0; // smoke from the fire (0..1) at the camera: haze toward grey on top of any manual degradation
    if (m === 'none' && k < 0.02) return;
    let s = 12345;
    const rnd = () => ((s = (s * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff);
    for (let i = 0; i < d.length; i += 4) {
      for (let c = 0; c < 3; c++) {
        let v = d[i + c];
        if (k > 0.02) v = v * (1 - 0.65 * k) + 140 * 0.65 * k;
        if (m === 'smoke') v = v * 0.4 + 150 * 0.6;
        else if (m === 'dark') v *= 0.25;
        else if (m === 'noise') v += (rnd() + rnd() + rnd() - 1.5) * 2 * 25.5 * 1.15;
        d[i + c] = Math.max(0, Math.min(255, v));
      }
    }
    if (m === 'lens') {
      sctx.putImageData(img, 0, 0);
      const g = sctx.createRadialGradient(CAM.W * 0.35, CAM.H * 0.45, 10, CAM.W * 0.35, CAM.H * 0.45, CAM.W * 0.3);
      g.addColorStop(0, 'rgba(90,80,70,0.95)');
      g.addColorStop(1, 'rgba(90,80,70,0)');
      sctx.fillStyle = g;
      sctx.fillRect(0, 0, CAM.W, CAM.H);
      return sctx.getImageData(0, 0, CAM.W, CAM.H);
    }
  }

  // rgba: Uint8Array W*H*4 top row first. Returns the frame actually analysed (ImageData) for the panel.
  A.prepare = (rgba) => {
    let img = new ImageData(new Uint8ClampedArray(rgba.buffer, rgba.byteOffset, rgba.length), CAM.W, CAM.H);
    img = degrade(img) || img;
    sctx.putImageData(img, 0, 0);
    return img;
  };

  function terrainInput() {
    x224.drawImage(src, 0, 0, 224, 224);
    const d = x224.getImageData(0, 0, 224, 224).data;
    const out = new Float32Array(3 * 224 * 224);
    const [m, s] = [tMeta.mean, tMeta.std];
    for (let p = 0, n = 224 * 224; p < n; p++) for (let c = 0; c < 3; c++) out[c * n + p] = (d[p * 4 + c] / 255 - m[c]) / s[c];
    return new ort.Tensor('float32', out, [1, 3, 224, 224]);
  }
  function personInput() {
    x320.drawImage(src, 0, 0, 320, 320);
    const d = x320.getImageData(0, 0, 320, 320).data;
    const n = 320 * 320;
    const out = new Float32Array(3 * n);
    for (let p = 0; p < n; p++) for (let c = 0; c < 3; c++) out[c * n + p] = d[p * 4 + c] / 255;
    return new ort.Tensor('float32', out, [1, 3, 320, 320]);
  }
  // SSD post-processing for the person class (torchvision SSD.postprocess_detections), boxes in 448×252 pixels
  function decodePerson(reg, logits) {
    const nA = anchors.shape[0];
    const nC = logits.length / nA;
    const lab = pMeta.person_label;
    const [wx, wy, ww, wh] = pMeta.box_coder_weights;
    const clip = Math.log(1000 / 16);
    const cand = [];
    for (let a = 0; a < nA; a++) {
      let mx = -Infinity;
      for (let c = 0; c < nC; c++) mx = Math.max(mx, logits[a * nC + c]);
      let sum = 0;
      for (let c = 0; c < nC; c++) sum += Math.exp(logits[a * nC + c] - mx);
      const sc = Math.exp(logits[a * nC + lab] - mx) / sum;
      if (sc > pMeta.score_thresh) cand.push([sc, a]);
    }
    cand.sort((p, q) => q[0] - p[0]);
    cand.length = Math.min(cand.length, pMeta.topk);
    const boxes = cand.map(([sc, a]) => {
      const an = anchors.data.subarray(a * 4, a * 4 + 4);
      const w = an[2] - an[0];
      const h = an[3] - an[1];
      const cx = an[0] + 0.5 * w;
      const cy = an[1] + 0.5 * h;
      const r = reg.subarray(a * 4, a * 4 + 4);
      const pcx = (r[0] / wx) * w + cx;
      const pcy = (r[1] / wy) * h + cy;
      const pw = Math.exp(Math.min(r[2] / ww, clip)) * w;
      const ph = Math.exp(Math.min(r[3] / wh, clip)) * h;
      const cl = (v) => Math.max(0, Math.min(320, v));
      return {sc, b: [cl(pcx - pw / 2), cl(pcy - ph / 2), cl(pcx + pw / 2), cl(pcy + ph / 2)]};
    });
    const keep = [];
    const area = (b) => (b[2] - b[0]) * (b[3] - b[1]);
    for (const d of boxes) {
      let ok = true;
      for (const k of keep) {
        const ix = Math.max(0, Math.min(d.b[2], k.b[2]) - Math.max(d.b[0], k.b[0]));
        const iy = Math.max(0, Math.min(d.b[3], k.b[3]) - Math.max(d.b[1], k.b[1]));
        const inter = ix * iy;
        if (inter / (area(d.b) + area(k.b) - inter + 1e-9) > pMeta.nms_iou) {
          ok = false;
          break;
        }
      }
      if (ok) keep.push(d);
    }
    const sx = CAM.W / 320;
    const sy = CAM.H / 320;
    return keep.map((d) => ({p: d.sc, box: [d.b[0] * sx, d.b[1] * sy, d.b[2] * sx, d.b[3] * sy]}));
  }

  // run both networks on the prepared frame
  A.run = async () => {
    const t0 = performance.now();
    const rt = await terrain.run({image: terrainInput()});
    const pImp = rt.p_calibrated.data[1];
    const t1 = performance.now();
    const rp = await person.run({image: personInput()});
    const dets = decodePerson(rp.bbox_regression.data, rp.cls_logits.data);
    const t2 = performance.now();
    A.ms.terrain = A.ms.terrain ? 0.8 * A.ms.terrain + 0.2 * (t1 - t0) : t1 - t0;
    A.ms.person = A.ms.person ? 0.8 * A.ms.person + 0.2 * (t2 - t1) : t2 - t1;
    A.frames++;
    const best = dets[0] ?? null;
    return {pImp, pPerson: best ? best.p : 0, box: best ? best.box : null, dets: dets.filter((d) => d.p > 0.3).slice(0, 4)};
  };
  return A;
}
