// v3.1 item 11: "Run 100 trials". Each trial is one whole rescue mission, headless, with realism ON and its own seed
// (seed0, seed0+1, …). Trials run in parallel Web Workers started from this page's own bundle, so a worker runs the
// very same code as the live view: trial seed 37 is exactly what you see when you load ?seed=37.
// Reported: success rate with its Wilson 95 % lower bound, mean mission time, mean energy, failures by cause.
import {buildRobot} from './robot.js';
import {createSim} from './sim.js';
import {createCore} from './core.js';

// ---- worker side (no document): build the robot + sim once, then run trials on request
export function workerMain() {
  const robot = buildRobot();
  const S = createSim();
  const core = createCore(robot, S);
  // a job is a list of trials; the worker runs them back to back and posts each result as it finishes (it never
  // waits on the page between trials, so a busy or background page does not leave the workers idle)
  self.onmessage = (e) => {
    const {jobs, on, limit} = e.data;
    for (const {id, seed} of jobs) {
      try {
        self.postMessage({id, r: core.runHeadless(seed, on, limit)});
      } catch (err) {
        self.postMessage({id, err: String((err && err.stack) || err)});
      }
    }
  };
  self.postMessage({ready: true});
}

// ---- statistics
// Wilson score interval for k successes in n trials (z = 1.96 → 95 %)
export function wilson(k, n, z = 1.96) {
  if (!n) return {lo: 0, hi: 1};
  const p = k / n;
  const z2 = z * z;
  const c = (p + z2 / (2 * n)) / (1 + z2 / n);
  const h = (z / (1 + z2 / n)) * Math.sqrt((p * (1 - p)) / n + z2 / (4 * n * n));
  return {lo: Math.max(0, c - h), hi: Math.min(1, c + h)};
}
const mean = (a) => (a.length ? a.reduce((s, x) => s + x, 0) / a.length : NaN);
export function summarize(results) {
  const n = results.length;
  const ok = results.filter((r) => r.ok);
  const fails = results.filter((r) => !r.ok);
  const causes = {};
  for (const r of fails) {
    const c = r.err ? 'SIM ERROR' : r.fail || (r.o2 !== 'delivered' ? 'OXYGEN NOT DELIVERED' : `ONLY ${r.victims || 'NO'} VICTIMS FOUND`);
    (causes[c] ||= []).push(r.seed);
  }
  const w = wilson(ok.length, n);
  return {
    n,
    k: ok.length,
    rate: n ? ok.length / n : 0,
    wilsonLo: w.lo,
    wilsonHi: w.hi,
    meanT: mean(ok.map((r) => r.mT)),
    meanWh: mean(ok.map((r) => r.wh)),
    meanTAll: mean(results.map((r) => r.mT)),
    meanWhAll: mean(results.map((r) => r.wh)),
    causes,
  };
}

// ---- page side: a pool of workers
let pool = null;
const bundleURL = () => {
  const src = [...document.querySelectorAll('script[type="module"]')].map((s) => s.textContent).find((t) => t.length > 1000);
  if (!src) throw new Error('no inline module script to start workers from');
  return URL.createObjectURL(new Blob([src], {type: 'text/javascript'}));
};
function startPool(nW) {
  const url = bundleURL();
  const ws = Array.from({length: nW}, () => {
    const w = new Worker(url, {type: 'module'});
    w.ready = new Promise((res, rej) => {
      w.onmessage = (e) => e.data.ready && res();
      w.onerror = (e) => rej(new Error(e.message || 'worker failed to start'));
    });
    return w;
  });
  return ws;
}
export const workerCount = () => Math.max(1, Math.min(15, (navigator.hardwareConcurrency || 4) - 1));

// runs n trials; onProgress(doneCount, n, lastResult) after each; resolves to {results, summary, ms, workers}
export async function runBatch({seed0 = 1, n = 100, on = true, limit, onProgress} = {}) {
  const nW = Math.min(n, workerCount());
  if (!pool || pool.length < nW) {
    if (pool) pool.forEach((w) => w.terminate());
    pool = startPool(nW);
  }
  await Promise.all(pool.map((w) => w.ready));
  const t0 = performance.now();
  const results = new Array(n);
  let done = 0;
  // round-robin: worker w runs trials w, w+nW, w+2nW, … (trials take about the same time)
  await Promise.all(
    pool.slice(0, nW).map(
      (w, wi) =>
        new Promise((resolve) => {
          const jobs = [];
          for (let id = wi; id < n; id += nW) jobs.push({id, seed: seed0 + id});
          let left = jobs.length;
          if (!left) return resolve();
          w.onmessage = (e) => {
            const {id, r, err} = e.data;
            if (id === undefined) return;
            results[id] = r ?? {seed: seed0 + id, ok: false, err, fail: 'SIM ERROR', mT: 0, wh: 0};
            done++;
            if (onProgress) onProgress(done, n, results[id]);
            if (--left === 0) resolve();
          };
          w.postMessage({jobs, on, limit});
        }),
    ),
  );
  return {results, summary: summarize(results), ms: performance.now() - t0, workers: nW};
}
