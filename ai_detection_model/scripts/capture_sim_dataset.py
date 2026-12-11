"""Capture the synthetic (sim) dataset: run the v3 rescue mission several times in headless Chrome, with domain
randomisation, and store auto-labelled onboard-camera frames under data/sim_v3/raw/<episode>/.

Each episode is one full mission (street -> three survivors -> oxygen delivery -> report).  The page's capture mode
(web/mbai.js) renders the onboard camera at `--hz` frames per second of wall time, randomises exposure, light
intensities, fog distance and the camera mount (+-6 deg yaw, +-4 deg pitch, +-3 cm), adds up to two "orbit" views
when a survivor is within 5 m, and labels every frame:

  terrain  : 1 impassable / 0 driveable / -1 ambiguous, from the sim's front-LiDAR profile (self-supervised)
  survivors: projected box + visible fraction of the body (ray-cast occlusion)

Run (needs `pip install playwright` and Google Chrome or Edge):
    python scripts/capture_sim_dataset.py --episodes 8              # ~25 min at 2x sim speed
    python scripts/capture_sim_dataset.py --episodes 2 --prefix test --speed 1

Then build the train/val/test splits with  python src/prepare_sim_dataset.py
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def wait_server(port: int, timeout: float = 60) -> None:
    t0 = time.time()
    while time.time() - t0 < timeout:
        try:
            urllib.request.urlopen(f"http://127.0.0.1:{port}/health", timeout=2)
            return
        except Exception:
            time.sleep(0.5)
    raise RuntimeError("capture server did not start")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--episodes", type=int, default=8)
    ap.add_argument("--prefix", default="ep")
    ap.add_argument("--start", type=int, default=0, help="first episode number (to add episodes later)")
    ap.add_argument("--hz", type=float, default=8.0, help="captures per second of wall time")
    ap.add_argument("--speed", type=float, default=2.0, help="sim speed multiplier")
    ap.add_argument("--max-minutes", type=float, default=8.0, help="per-episode wall-time limit")
    ap.add_argument("--port", type=int, default=8771)
    ap.add_argument("--no-dr", action="store_true", help="disable domain randomisation")
    ap.add_argument("--channel", default="chrome", help="chrome or msedge")
    args = ap.parse_args()

    from playwright.sync_api import sync_playwright

    srv = subprocess.Popen([sys.executable, str(ROOT / "scripts" / "sim_ai_server.py"), "--capture-only", "--no-browser",
                            "--sim", "v3", "--port", str(args.port)], cwd=ROOT)
    summary = []
    try:
        wait_server(args.port)
        with sync_playwright() as p:
            browser = p.chromium.launch(channel=args.channel, headless=True,
                                        args=["--use-angle=d3d11", "--enable-gpu", "--ignore-gpu-blocklist"])
            for k in range(args.start, args.start + args.episodes):
                ep = f"{args.prefix}{k:02d}"
                page = browser.new_page(viewport={"width": 1920, "height": 1000})
                page.goto(f"http://127.0.0.1:{args.port}/")
                page.wait_for_function("window.MBAI && MBAI.state && MBAI.state().sim.stage", timeout=90000)
                # sim speed: the #spd slider is log2(speed)
                page.evaluate("""(v) => { const s = document.getElementById('spd'); if (s) { s.value = v;
                                 s.dispatchEvent(new Event('input', {bubbles: true})); } }""",
                              str(round(__import__('math').log2(args.speed), 2)))
                page.evaluate(f"MBAI.startCapture({{episode: '{ep}', hz: {args.hz}, dr: {str(not args.no_dr).lower()}, orbit: true}})")
                t0, last = time.time(), ""
                while time.time() - t0 < args.max_minutes * 60:
                    st = page.evaluate("MBAI.state().sim")
                    if st["stage"] != last:
                        cs = page.evaluate("MBAI.capStats()")
                        print(f"{ep} wall {time.time() - t0:6.1f}s sim {st['t']:6.1f}s {st['stage']:<12} saved {cs['sent']}",
                              flush=True)
                        last = st["stage"]
                    if st["stage"] == "report":
                        time.sleep(2)
                        break
                    time.sleep(1.0)
                stats = page.evaluate("MBAI.stopCapture()")
                time.sleep(1.5)  # let pending uploads finish
                summary.append({"episode": ep, "final_stage": last, "wall_s": round(time.time() - t0, 1), **stats})
                print(f"{ep} done: {stats}", flush=True)
                page.close()
            browser.close()
    finally:
        srv.terminate()
    out = ROOT / "data" / "sim_v3" / "capture_log.json"
    prev = json.loads(out.read_text()) if out.exists() else []
    out.write_text(json.dumps(prev + summary, indent=2))
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
