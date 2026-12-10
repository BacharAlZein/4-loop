"""Automated end-to-end test of the deliverable: the v3 rescue simulation with the real models in the loop.

Starts scripts/sim_ai_server.py, opens the patched sim in headless Chrome, runs the complete mission and records:
  * every mission-stage change (sim time, stage, per-frame and gated model outputs, the sim's stand-in values),
  * the sim's own mission report (survivors located, oxygen delivered), and any halt events,
  * agreement statistics between the models and the stand-ins, model latency,
  * screenshots at the first sighting of each survivor and at the end,
  * optionally a camera-degradation demo (--perturb smoke|dark|noise|lens for a few seconds at a set sim time).
Results are appended to outputs/sim_ai/v3_runs.json (read by the report builder) and screenshots go to
outputs/sim_ai/screens/.

Run:
    python scripts/test_live_sim.py --mode model          # the models decide (deliverable test)
    python scripts/test_live_sim.py --mode shadow         # the models watch, the sim's stand-ins decide
    python scripts/test_live_sim.py --mode model --perturb smoke --perturb-at 60 --perturb-for 8
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
import urllib.request
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "outputs" / "sim_ai"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["model", "shadow"], default="model")
    ap.add_argument("--port", type=int, default=8780)
    ap.add_argument("--max-minutes", type=float, default=9.0)
    ap.add_argument("--perturb", default=None, choices=[None, "smoke", "dark", "noise", "lens"])
    ap.add_argument("--perturb-at", type=float, default=60.0, help="sim time [s] to start the degradation")
    ap.add_argument("--perturb-for", type=float, default=8.0, help="wall seconds of degradation")
    ap.add_argument("--tag", default="")
    ap.add_argument("--terrain", default="latest")
    ap.add_argument("--person-weights", default="auto")
    args = ap.parse_args()
    from playwright.sync_api import sync_playwright

    (OUT / "screens").mkdir(parents=True, exist_ok=True)
    srv = subprocess.Popen([sys.executable, str(ROOT / "scripts" / "sim_ai_server.py"), "--no-browser", "--sim", "v3",
                            "--port", str(args.port), "--terrain", args.terrain, "--person-weights", args.person_weights],
                           cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    run = {"date": datetime.now().isoformat(timespec="seconds"), "mode": args.mode, "tag": args.tag,
           "perturb": args.perturb, "stages": [], "events": [], "screens": {}}
    try:
        t0 = time.time()
        while time.time() - t0 < 120:
            try:
                run["server"] = json.loads(urllib.request.urlopen(f"http://127.0.0.1:{args.port}/health", timeout=2).read())
                break
            except Exception:
                time.sleep(1)
        with sync_playwright() as p:
            b = p.chromium.launch(channel="chrome", headless=True, args=["--use-angle=d3d11", "--enable-gpu", "--ignore-gpu-blocklist"])
            pg = b.new_page(viewport={"width": 1920, "height": 1000})
            pg.goto(f"http://127.0.0.1:{args.port}/")
            pg.wait_for_function("window.MBAI && MBAI.state().connected", timeout=120000)
            pg.evaluate(f"MBAI.setMode('{args.mode}')")
            t0, last, seen, pert_on, pert_done = time.time(), None, set(), None, False
            stem = f"{datetime.now():%Y%m%d_%H%M%S}_{args.mode}{('_' + args.perturb) if args.perturb else ''}"
            while time.time() - t0 < args.max_minutes * 60:
                s = pg.evaluate("MBAI.state()")
                st, t = s["sim"]["stage"], s["sim"]["t"]
                if st != last:
                    r, ai = s["res"] or {}, s["sim"]["ai"] or {}
                    row = {"t": round(t, 1), "wall": round(time.time() - t0, 1), "stage": st,
                           "p_imp": r.get("p_imp"), "p_imp_gated": s["gImp"]["ema"], "p_person": (r.get("person") or {}).get("p"),
                           "p_person_gated": s["gPer"]["ema"], "standin_imp": ai.get("imp"), "standin_person": ai.get("person"),
                           "decision_model": s["dec"][0], "decision_standin": s["dec"][1]}
                    run["stages"].append(row)
                    print(f"{row['wall']:6.1f}s  sim {t:6.1f}  {st:<12} imp {row['p_imp'] or 0:.2f}/{row['p_imp_gated'] or 0:.2f}  "
                          f"person {row['p_person'] or 0:.2f}/{row['p_person_gated'] or 0:.2f}  dec {s['dec'][0]}", flush=True)
                    if st.startswith("found") and st not in seen:
                        seen.add(st)
                        f = OUT / "screens" / f"{stem}_{st}.png"
                        pg.screenshot(path=str(f))
                        run["screens"][st] = str(f.relative_to(ROOT))
                    last = st
                if args.perturb and not pert_done and pert_on is None and t >= args.perturb_at:
                    pg.evaluate(f"MBAI.setPerturb('{args.perturb}')")
                    pert_on = time.time()
                if pert_on and not pert_done and time.time() - pert_on >= args.perturb_for:
                    f = OUT / "screens" / f"{stem}_perturb.png"
                    pg.screenshot(path=str(f))
                    run["screens"]["perturb"] = str(f.relative_to(ROOT))
                    run["perturb_state"] = {k: s[k] for k in ("gImp", "gPer", "dec")} | {"res": s["res"] and {k: s["res"][k] for k in ("p_imp", "person")}}
                    pg.evaluate("MBAI.setPerturb('none')")
                    pert_done = True
                if st == "report":
                    time.sleep(3)
                    break
                time.sleep(0.4)
            s = pg.evaluate("MBAI.state()")
            f = OUT / "screens" / f"{stem}_end.png"
            pg.screenshot(path=str(f))
            run["screens"]["end"] = str(f.relative_to(ROOT))
            run.update(final_stage=s["sim"]["stage"], sim_time=round(s["sim"]["t"], 1), wall_s=round(time.time() - t0, 1),
                       report=s["report"], victims=s["victims"], o2=s["o2"], stats=s["stats"], hold=s["hold"],
                       events=[l["text"] for l in s["log"]][::-1])
            b.close()
    finally:
        srv.terminate()
    st = run.get("stats", {})
    if st:
        run["summary"] = {"frames": st["n"], "mean_round_trip_ms": st["ms"] / max(1, st["n"]),
                          "terrain_gate_agreement": st["impAgree"] / max(1, st["impN"]),
                          "person_gate_agreement": st["perAgree"] / max(1, st["n"]),
                          "decision_agreement": st["decAgree"] / max(1, st["decN"])}
    f = OUT / "v3_runs.json"
    runs = json.loads(f.read_text()) if f.exists() else []
    runs.append(run)
    f.write_text(json.dumps(runs, indent=1, default=str))
    print(json.dumps({k: run.get(k) for k in ("mode", "final_stage", "sim_time", "report", "o2", "summary")}, indent=1, default=str))


if __name__ == "__main__":
    main()
