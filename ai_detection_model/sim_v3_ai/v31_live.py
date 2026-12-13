"""The AI search brain drives the morphobot v3.1 simulator live, in the browser, and records a video.

    python sim_v3_ai/v31_live.py --part ground                 # storey 0: door, beam (crouch), V1
    python sim_v3_ai/v31_live.py --part upper --fixes          # storeys 2-3: holes A/B, fire corridor, V2, V3
    options: --headless (no window), --person v3 (the v3-trained detector), --speed 3, --budget 900

What runs (nothing scripted: v3.1's autopilot is switched off in this mode):
    browser   the v3.1 simulator from its own source files (serve_v31.py; Bashar's folder untouched), with
              three small patches to page.js (AI hook, page handles, no auto camera) applied in memory, and web/v31_ai_bridge.js: the robot follows the
              brain's poses with v3.1's own joint animation (crouch, kneel-flip-spin-up-fly, landing), and the
              AI camera (640 x 360, 96 deg) is rendered from the v3.1 scene for the detector
    python    the unchanged Gazebo brain (gz_mission.GzSearchEnv + ai_search policy): PersonNet on the rendered
              v3.1 frame, TravNet on the two Airy clouds (ray cast in the same v3.1 building, airy_v3.py),
              ceiling map + openings, odometry drift + scan matching, multi-view confirmation, INSARAG report
Output: outputs/sim_v3_ai/live_<part>.{webm,json,png} and _report.txt (the log: redirect stdout).

--fixes = the three v3 fixes from README Check 4: near wall solid to the LiDAR only (the picture keeps the cut-away),
openings found from below stamped as drops on the floor above, at least 240 s on a floor before flying back.
"""

from __future__ import annotations

import argparse
import base64
import datetime as dt
import json
import math
import os
import shutil
import sys
import threading
import time
from http.server import ThreadingHTTPServer
from pathlib import Path

import numpy as np

import common_v3  # noqa: F401
from common_v3 import HERE, OUT, ROOT

PAGE_PATCHES = [
    # 1. AI mode: the brain's pose step runs instead of the scripted fixed-step tick
    ("    if (!paused) {\n      acc += Math.min(dt * speed, MAX_TICKS * TICK);",
     "    if (window.__MB?.puppet) window.__MB.puppetStep(dt);\n    else if (!paused) {\n      acc += Math.min(dt * speed, MAX_TICKS * TICK);"),
    # 2. handles for the bridge (scene, renderer, robot, placer)
    ("  window.SIM = {\n    S,\n",
     "  window.SIM = {\n    S,\n    __ai: {S, THREE, robot, root, place, renderer, scene},\n"),
    # 3. the auto camera director follows the scripted mission phase: off while the AI drives
    ("    if (autoCam && T - lastTouch > 25 && S.mode === 'rescue') {",
     "    if (autoCam && !window.__MB?.puppet && T - lastTouch > 25 && S.mode === 'rescue') {"),
]


def patched_page_js() -> bytes:
    from serve_v31 import V31

    s = (V31 / "page.js").read_text(encoding="utf-8")
    for old, new in PAGE_PATCHES:
        n = s.count(old)
        if n != 1:
            raise SystemExit(f"page.js patch does not match exactly once ({n}x): {old[:60]!r}... (v3.1 source changed?)")
        s = s.replace(old, new)
    return s.encode("utf-8")


def start_server(port: int):
    from serve_v31 import make_handler, shell

    page = shell(extra_body='<script type="module" src="/ai/v31_ai_bridge.js"></script>')
    h = make_handler(page, overrides={"/v31/page.js": (patched_page_js(), "text/javascript")},
                     static={"/ai/": HERE / "web"})
    srv = ThreadingHTTPServer(("127.0.0.1", port), h)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


class BrowserBridge:
    """gz_bridge protocol (ping / observe / move) answered by the v3.1 page + the Airy ray caster."""

    def __init__(self, page, storeys, seed=0):
        self.page, self.storeys = page, storeys
        self.rng = np.random.default_rng(seed)
        self.env = None
        self.n_frames = 0
        self.shots, self.shot_dir = 0, None
        self._last = None

    # brain pose [x, Y, z, yaw] (z: floor f at f*3.2 + 0.30) -> v3.1 pose (three.js: x, z = -Y, storey floor, height)
    def to_page(self, pose, mode=None):
        from common import BASE_Z, SLAB

        x, y, z, yaw = pose
        h = (z - BASE_Z) * (3.0 / SLAB)                       # height above the brain's floor 0, in v3 metres
        y3 = self.storeys[0] * 3.0 + h
        fl = [s * 3.0 for s in range(5) if s * 3.0 <= y3 + 0.05]
        floor_y = max(fl) if fl else 0.0
        alt = max(0.0, y3 - floor_y)
        if mode is None:
            mode = "fly" if alt > 0.05 else "drive"
            if mode == "drive" and self.env is not None:
                i, j = self.env.cell_of(x, y)
                f = int(round((z - BASE_Z) / SLAB))
                if self.env.in_grid(i, j) and 0 <= f <= 1 and self.env.known[f][i, j] == 1:   # CROUCH
                    mode = "crouch"
        return {"x": float(x), "z": float(-y), "yaw": float(yaw), "floorY": floor_y, "alt": float(alt if alt > 0.02 else 0.0),
                "mode": mode}

    def ping(self):
        return {"ok": True, "chase": True, "world": "morphobot v3.1 (browser)"}

    def observe(self, pose):
        from airy_v3 import scan
        from common import BASE_Z, SLAB

        x, y, z, yaw = pose
        storey = self.storeys[int(round((z - BASE_Z) / SLAB))]
        r = self.page.evaluate("p => AI.observe(p)", self.to_page(pose))
        rgb = np.frombuffer(base64.b64decode(r["rgb"]), np.uint8).reshape(r["h"], r["w"], 3)
        L = self._last
        if L and abs(L[0] - x) < 1e-3 and abs(L[1] - y) < 1e-3 and L[2] == storey:
            d = yaw - L[3]
            c, s = math.cos(d), math.sin(d)
            rot = lambda p: np.c_[c * p[:, 0] + s * p[:, 1], -s * p[:, 0] + c * p[:, 1], p[:, 2]].astype(np.float32)  # noqa: E731
            top, bot = rot(L[4]), rot(L[5])
        else:
            top, bot = scan(x, y, storey, yaw, self.rng)
            self._last = (x, y, storey, yaw, top, bot)
        self.n_frames += 1
        if self.shots and self.n_frames % self.shots == 0:
            import cv2
            k = self.n_frames // self.shots
            cv2.imwrite(str(self.shot_dir / f"cam_{k:03d}.png"), rgb[:, :, ::-1])
            self.page.screenshot(path=str(self.shot_dir / f"page_{k:03d}.png"))
        return {"rgb": rgb, "top": top, "bottom": bot, "pose": [x, y, z, yaw]}

    def move(self, poses, dt=0.05, every=2):
        ps = [self.to_page(p) for p in poses]
        if ps:
            self.page.evaluate("([ps, dt]) => AI.move(ps, dt)", [ps, dt])
        return []


class PageUI:
    """The brain's dashboard hook (GzSearchEnv calls ui.update): fills the AI SEARCH panel in the page."""

    def __init__(self, page, part, policy):
        self.page, self.part, self.policy = page, part, policy
        self.view = None

    def update(self, env, chase=None, mode=None, log=None):
        st = PARTS_STOREYS[self.part][env.floor]
        conf = [t for t in env.tracks if t.confirmed]
        dets = [d for d in (env.last_dets or []) if d["score"] >= 0.3]
        best = max((d["score"] for d in dets), default=0.0)
        lines = [
            f"T+{env.t:5.0f} s · STOREY {st} · {mode or ''} · {env.dist:.0f} m driven",
            f"DECISION: {getattr(self.policy, 'last', '') or 'starting'}",
            f"MAP: openings found {len(env.openings)} · position error est. ±{0.15:.2f} m (scan matching)",
            f"SURVIVORS CONFIRMED: {len(conf)}" + "".join(f" · storey {PARTS_STOREYS[self.part][t.floor]} ({t.pos[0]:.1f}, {t.pos[1]:.1f})" for t in conf),
            f"PERSONNET best score this frame: {best:.2f} (gate {env.gate:.2f}, confirm: 3 sightings, 2 views, mean >= 0.80)",
        ]
        try:
            self.page.evaluate("o => AI.status(o)", {"lines": lines, "boxes": dets})
        except Exception:
            pass


PARTS_STOREYS = {"upper": (2, 3), "ground": (0, 1)}


def compact(webm: Path) -> bool:
    """Re-encode Playwright's recording (VP8, ~0.6 MB/s) to VP9 at ~0.3 MB/s with Playwright's own ffmpeg. That build
    reads only MJPEG / WebM files (no pipes, no raw video), so OpenCV decodes the frames into a temporary MJPEG file."""
    import subprocess

    import cv2

    ff = Path(os.environ.get("LOCALAPPDATA", "")) / "ms-playwright"
    ff = next(iter(sorted(ff.glob("ffmpeg-*/ffmpeg-win64.exe")) + sorted(ff.glob("ffmpeg-*/ffmpeg-linux"))), None)
    if ff is None:
        return False
    cap = cv2.VideoCapture(str(webm))
    fps = cap.get(cv2.CAP_PROP_FPS) or 25
    tmp, out = webm.with_suffix(".mjpeg"), webm.with_suffix(".vp9.webm")
    n = 0
    with open(tmp, "wb") as fh:
        while True:
            ok, fr = cap.read()
            if not ok:
                break
            fh.write(cv2.imencode(".jpg", fr, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes())
            n += 1
    cap.release()
    try:
        r = subprocess.run([str(ff), "-hide_banner", "-loglevel", "error", "-y", "-f", "image2pipe", "-c:v", "mjpeg",
                            "-framerate", str(fps if 1 <= fps <= 120 else 25), "-i", str(tmp), "-c:v", "libvpx-vp9",
                            "-b:v", "900k", "-deadline", "realtime", "-cpu-used", "8", "-row-mt", "1", str(out)])
    finally:
        tmp.unlink(missing_ok=True)
    if n == 0 or r.returncode != 0 or not out.exists() or out.stat().st_size == 0:
        out.unlink(missing_ok=True)
        return False
    out.replace(webm)
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--part", choices=["ground", "upper"], default="ground")
    ap.add_argument("--fixes", action="store_true", help="near wall solid to the LiDAR + stamped openings + 240 s stay")
    ap.add_argument("--person", choices=["v4", "v3"], default="v4", help="v4: Gazebo-trained (default); v3: trained on v3 frames")
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--speed", type=float, default=3.0, help="animation playback, x the robot's real speed")
    ap.add_argument("--budget", type=float, default=900.0, help="mission time budget (s)")
    ap.add_argument("--max-decisions", type=int, default=300)
    ap.add_argument("--port", type=int, default=8771)
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--no-compact", action="store_true", help="keep Playwright's VP8 recording as is (~2x larger)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--shots", type=int, default=0, help="save page + AI camera images every N camera frames (checking)")
    a = ap.parse_args()
    sys.stdout.reconfigure(encoding="utf-8")
    if a.fixes:
        os.environ["V3_NEAR_WALL"] = "1"            # before v3_world is imported: sensors only, not drawn

    import onnxruntime as ort
    from playwright.sync_api import sync_playwright

    import search_env
    import v3_mission as VM
    from bench_search import POLICIES
    from morphobot.perception.person_net import OnnxPersonDetector
    from report import insarag

    search_env.BUDGET = a.budget
    part = VM.PARTS[a.part]
    VM.V3Labels.part = part
    Env = VM.make_env_class(stamp_openings=a.fixes, min_stay=240.0 if a.fixes else 0.0, modelled_camera=False)
    det = OnnxPersonDetector(ROOT / "outputs" / ("person_v4" if a.person == "v4" else "person_v3") / "onnx")
    gate = float(det.meta.get("gate", 0.8))
    trav = ort.InferenceSession(str(ROOT / "outputs" / "trav_v1" / "onnx" / "travnet.onnx"), providers=["CPUExecutionProvider"])

    tag = f"live_{a.part}{'_fixes' if a.fixes else ''}{'' if a.person == 'v4' else '_pv3'}"
    OUT.mkdir(parents=True, exist_ok=True)
    vdir = OUT / "video_tmp"
    lines = []

    def log(*m):
        s = " ".join(str(x) for x in m)
        print(s, flush=True)
        lines.append(s)

    srv = start_server(a.port)
    url = f"http://127.0.0.1:{a.port}/"
    log(f"v3.1 simulator at {url} | storeys {part['storeys']} | detector {det.name} gate {gate:.2f} | fixes {a.fixes}")
    with sync_playwright() as pw:
        args = ["--ignore-gpu-blocklist", "--enable-gpu-rasterization"]
        try:
            browser = pw.chromium.launch(channel="chrome", headless=a.headless, args=args)
        except Exception:
            browser = pw.chromium.launch(channel="msedge", headless=a.headless, args=args)
        ctx_kw = {"viewport": {"width": 1600, "height": 900}}
        if not a.no_video:
            ctx_kw.update(record_video_dir=str(vdir), record_video_size={"width": 1600, "height": 900})
        ctx = browser.new_context(**ctx_kw)
        page = ctx.new_page()
        errors = []
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.goto(url)
        r = page.evaluate("() => AI.ready()")
        if not r.get("ok"):
            raise SystemExit(f"page not ready: {r} {errors}")
        bridge = BrowserBridge(page, part["storeys"], a.seed)
        if a.shots:
            bridge.shots, bridge.shot_dir = a.shots, OUT / f"{tag}_shots"
            bridge.shot_dir.mkdir(parents=True, exist_ok=True)
        sx, sy = part["start"]
        page.evaluate("([p, o]) => AI.start(p, o)", [bridge.to_page([sx, sy, 0.31, 0.0], "drive"), {"view": "section"}])
        page.wait_for_timeout(1500)                  # let the camera settle on the robot before the mission starts

        env = Env(1000 + a.seed, bridge, det, trav, gate, log, start="spawn", noise=1.0, smooth=True,
                  speed=a.speed, fly_anim=True)
        bridge.env = env
        env.loglines = lines
        pol = POLICIES["ai_search"]()
        env.ui = PageUI(page, a.part, pol)
        t_wall, t_start, complete = time.time(), dt.datetime.now(), False
        n, still, last = 0, 0, (env.x, env.y, env.floor)
        while env.t < search_env.BUDGET and n < a.max_decisions:
            t0 = env.t
            if not pol.act(env):
                log(f"policy finished the search at t={env.t:.0f}s")
                complete = True
                break
            log(f"t={t0:4.0f}s {getattr(pol, 'last', '')}")
            n += 1
            moved = env.floor != last[2] or math.hypot(env.x - last[0], env.y - last[1]) > 0.05
            still = 0 if moved else still + 1
            last = (env.x, env.y, env.floor)
            if still >= 15:
                log(f"robot has not moved for 15 decisions at ({env.x:.1f}, {env.y:.1f}): mission ended")
                break
        s = env.score()
        pe = np.array(env.pose_err or [0.0])
        s.update({"part": a.part, "storeys": part["storeys"], "fixes": a.fixes, "detector": det.name, "gate": gate,
                  "decisions": n, "camera_frames": bridge.n_frames, "wall_time_s": time.time() - t_wall,
                  "pose_err_mean_m": float(pe.mean()), "pose_err_max_m": float(pe.max()), "page_errors": errors[:20],
                  "openings_found": [{k: round(float(o[k]), 2) for k in ("x0", "x1", "y0", "y1")} for o in env.openings]})
        log(f"RESULT v3.1 live {a.part}: found {s['found']}/{s['survivors']}, false confirmations {s['false_confirmations']}, "
            f"unsafe steps {s['unsafe_steps']}, mission {s['time']:.0f}s, floor changes {s['floor_changes']}, "
            f"{bridge.n_frames} camera frames, {s['wall_time_s'] / 60:.1f} min wall time")
        rep = insarag(env, s, t_start, complete)
        log("INSARAG-style report:\n  " + "\n  ".join(rep))
        env.ui.update(env, mode="SEARCH COMPLETE" if complete else "END")
        page.wait_for_timeout(2500)
        video = page.video.path() if page.video else None
        ctx.close()
        browser.close()
    srv.shutdown()
    s["log"] = lines
    if video and Path(video).exists():
        webm = OUT / f"{tag}.webm"           # Playwright's recording (VP8): plays in Chrome / Edge / VLC / Windows
        shutil.move(video, webm)              # Media Player; no H.264 encoder here, and OpenCV's mp4v is ~50x larger
        s["video"] = str(webm)
        if not a.no_compact:
            log("video re-encoded (VP9)" if compact(webm) else "video kept as recorded (re-encode failed)")
        log("video ->", s["video"])
    shutil.rmtree(vdir, ignore_errors=True)
    (OUT / f"{tag}.json").write_text(json.dumps(s, indent=1, default=float))
    (OUT / f"{tag}_report.txt").write_text("\n".join(rep) + "\n", encoding="utf-8")
    VM.plot(env, part, OUT / f"{tag}.png")
    print("->", OUT / f"{tag}.json")


if __name__ == "__main__":
    main()
