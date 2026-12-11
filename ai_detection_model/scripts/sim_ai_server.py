"""Run the HTML sim with the real AI models in the loop.

Serves a patched copy of morphobot-sim-v3.0.html (or v2 with --sim v2; the original files are not modified).  The page renders the
robot's onboard camera ~10 times a second, posts each frame here, and this server runs the trained networks on it:

* TerrainNet (MobileNetV2; the newest of outputs/terrain_v3 and terrain_v2, temperature from calibration.json)
  -> calibrated P(impassable) plus a class-activation map showing which parts of the frame pushed the decision;
* the person detector (SSDLite320-MobileNetV3; fine-tuned weights from outputs/person_v3 if present, else the
  COCO model) -> P(person) and its box.

The page also has a capture mode (driven by scripts/capture_sim_dataset.py) that stores auto-labelled camera
frames under data/sim_v3/raw/ for training.

The live panel in the page compares those outputs with the sim's own modelled stand-ins and can let the real
outputs drive the sim's decision tree.  Every analysed frame is logged to outputs/sim_ai/live_<time>.csv.

Run:
    python scripts/sim_ai_server.py                 # opens http://127.0.0.1:8765/
    python scripts/sim_ai_server.py --save-every 25 # also keep every 25th analysed frame as a JPEG
    python scripts/sim_ai_server.py --no-person     # TerrainNet only (faster on slow laptops)
    python scripts/sim_ai_server.py --write-html    # also write the patched sim to outputs/sim_ai/ for inspection
"""

from __future__ import annotations

import argparse
import csv
import io
import json
import sys
import threading
import time
import webbrowser
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import torch
import torch.nn.functional as F
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src"))

SIMS = {"v2": ROOT / "morphobot-sim-v2.0.html", "v3": ROOT / "morphobot-sim-v3.0.html"}
WEB_DIR = ROOT / "web"
OUT_DIR = ROOT / "outputs" / "sim_ai"
CAPTURE_DIR = ROOT / "data" / "sim_v3" / "raw"

# ----------------------------------------------------------------------------------------------- sim patching
# Each patch must match exactly once in the minified sim, so a different sim build fails loudly instead of
# silently running without the models.  The two sim builds were minified separately, so their names differ.
_V2_SENSE = '(Dk(Se,he,tt,u.alt>.002||!["drive","crouch","gait","wp"].includes(u.node)))'
_V3_SENSE = '(lf(ce,Re,Ke,k.alt>.002||!["drive","crouch","gait","wp"].includes(k.node)))'
PATCHES = {
    "v2": [
        (  # 1. pass the modelled net outputs through the bridge (which may replace them with the real ones)
            "Ge=" + _V2_SENSE[1:-1],
            "Ge=(g=>window.MBAI?window.MBAI.sense(g,Se,u,tt,Ck):g)" + _V2_SENSE,
        ),
        (  # 2. render the onboard camera for the models just before the main view is drawn
            "S.target.updateMatrixWorld(),i.setScissorTest(!1),i.setViewport(0,0,Ln,zn),i.render(s,A)",
            "S.target.updateMatrixWorld(),window.MBAI&&window.MBAI.want()&&window.MBAI.cap(i,s,q,qt,P,R,y,b,I),"
            "i.setScissorTest(!1),i.setViewport(0,0,Ln,zn),i.render(s,A)",
        ),
        (  # 3. leave room on the right for the live panel
            "ie=Math.min(innerWidth/Ln,innerHeight/zn),t.style.transform=`translate(${(innerWidth-Ln*ie)/2}px,",
            "ie=Math.min((innerWidth-(window.MBAI_PW||0))/Ln,innerHeight/zn),"
            "t.style.transform=`translate(${(innerWidth-(window.MBAI_PW||0)-Ln*ie)/2}px,",
        ),
        (  # 4. FYP2 fix (also in morphobot/decision/mission.py): halt at a tall obstacle the camera has not
            #    confirmed, or a gap too low to crouch under, instead of cruising on.  The original sim only got
            #    away with cruising because its stand-in P(impassable) always passed the gate.
            "else return Math.min(s.dObs,s.dGap)<1.6?.3:n.floorY>0?.25:.5;return 0}",
            'else return r.near&&(r.action==="EVALUATING"||r.action==="BLOCKED")'
            "?(window.MBAI&&window.MBAI.holding(r.action),0)"
            ":Math.min(s.dObs,s.dGap)<1.6?.3:n.floorY>0?.25:.5;return 0}",
        ),
        (  # 5. BLOCKED is about the overhead gap, so "near" is measured to the gap (as in decision/rules.py)
            'S=l==="CROUCH UNDER"?n.dGap:s',
            'S=l==="CROUCH UNDER"||l==="BLOCKED"?n.dGap:s',
        ),
        (  # 6. load the bridge before the sim's module script
            '<script type="module">',
            '<script src="mbai.js"></script>\n<script type="module">',
        ),
    ],
    "v3": [
        (  # 1. stand-in nets -> bridge; also hands over the survivor-visibility model (Re) and nearest survivor (Ye)
            "_n=" + _V3_SENSE[1:-1],
            "_n=(g=>window.MBAI?window.MBAI.sense(g,ce,k,Ke,pf,Re,Ye):g)" + _V3_SENSE,
        ),
        (  # 2. onboard camera for the models; f = world (survivor boxes, markers), gr = the sim's ray caster
            "S.target.updateMatrixWorld(),i.setScissorTest(!1),i.setViewport(0,0,ri,ji),i.render(s,p)",
            "S.target.updateMatrixWorld(),window.MBAI&&window.MBAI.want()&&window.MBAI.cap(i,s,T,wn,V,Ne,R,U,j,f,gr),"
            "i.setScissorTest(!1),i.setViewport(0,0,ri,ji),i.render(s,p)",
        ),
        (  # 3. room for the live panel
            "ai=Math.min(innerWidth/ri,innerHeight/ji),t.style.transform=`translate(${(innerWidth-ri*ai)/2}px,",
            "ai=Math.min((innerWidth-(window.MBAI_PW||0))/ri,innerHeight/ji),"
            "t.style.transform=`translate(${(innerWidth-(window.MBAI_PW||0)-ri*ai)/2}px,",
        ),
        (  # 4. halt at an unconfirmed tall obstacle / too-low gap (same FYP2 fix as v2)
            "else return Math.min(s.dObs,s.dGap)<1.6?.5:1;return 0}",
            'else return r.near&&(r.action==="EVALUATING"||r.action==="BLOCKED")'
            "?(window.MBAI&&window.MBAI.holding(r.action),0)"
            ":Math.min(s.dObs,s.dGap)<1.6?.5:1;return 0}",
        ),
        (  # 5. BLOCKED "near" measured to the gap
            'S=l==="CROUCH UNDER"?n.dGap:s',
            'S=l==="CROUCH UNDER"||l==="BLOCKED"?n.dGap:s',
        ),
        (  # 6. bridge script
            '<script type="module">',
            '<script src="mbai.js"></script>\n<script type="module">',
        ),
    ],
}


def build_patched_html(version: str = "v3") -> bytes:
    html = SIMS[version].read_text(encoding="utf-8")
    for old, new in PATCHES[version]:
        n = html.count(old)
        if n != 1:
            raise RuntimeError(f"sim {version} patch expected exactly 1 match, found {n}: {old[:70]}...")
        html = html.replace(old, new)
    html = html.replace("<title>", "<title>[LIVE AI] ", 1)
    return html.encode("utf-8")


# ----------------------------------------------------------------------------------------------- models
def latest_terrain() -> str:
    """Newest TerrainNet that has a checkpoint: terrain_v3 (real + sim data) if trained, else terrain_v2."""
    for v in ("v3", "v2"):
        if (ROOT / "outputs" / f"terrain_{v}" / "checkpoints" / "best_model.pt").exists():
            return v
    raise FileNotFoundError("no TerrainNet checkpoint under outputs/terrain_v*/")


class LiveModels:
    def __init__(self, use_person: bool = True, terrain: str = "latest", person_weights: str | None = "auto"):
        from model import build_model  # src/model.py

        self.terrain_version = latest_terrain() if terrain == "latest" else terrain
        tdir = ROOT / "outputs" / f"terrain_{self.terrain_version}"
        CKPT, CALIB = tdir / "checkpoints" / "best_model.pt", tdir / "metrics" / "calibration.json"
        self.onnx_path = ONNX = tdir / "onnx" / "terrain_model.onnx"
        ck = torch.load(CKPT, map_location="cpu")
        self.net = build_model(freeze_backbone=True, pretrained=False)
        self.net.load_state_dict(ck["model_state_dict"])
        self.net.eval()
        self.T = float(json.loads(CALIB.read_text())["temperature"]) if CALIB.exists() else 1.0
        meta = json.loads(ONNX.with_suffix(".json").read_text()) if ONNX.with_suffix(".json").exists() else {}
        self.mean = np.array(meta.get("mean", [0.485, 0.456, 0.406]), np.float32)
        self.std = np.array(meta.get("std", [0.229, 0.224, 0.225]), np.float32)
        names = meta.get("class_names", ["driveable", "impassable"])
        self.imp, self.drv = names.index("impassable"), names.index("driveable")
        lin = self.net.classifier[-1]
        self.w_diff = (lin.weight[self.imp] - lin.weight[self.drv]).detach()  # (1280,)
        self.person, self.person_version = None, None
        if use_person:
            from person_detector import PersonDetector, latest_person_weights
            w = latest_person_weights() if person_weights == "auto" else person_weights
            self.person = PersonDetector(0.80, weights=w)
            self.person_version = Path(w).parent.parent.name if w else "coco"
        self.lock = threading.Lock()
        self.pool = ThreadPoolExecutor(max_workers=1)

    def _tensor(self, img: Image.Image) -> torch.Tensor:
        # identical to morphobot.perception.terrain_net.TerrainNet.preprocess (what the robot runs)
        a = np.asarray(img.convert("RGB").resize((224, 224)), np.float32) / 255.0
        a = (a - self.mean) / self.std
        return torch.from_numpy(a.transpose(2, 0, 1)[None].copy())

    @torch.no_grad()
    def terrain(self, img: Image.Image) -> dict:
        feats = self.net.features(self._tensor(img))                     # (1,1280,7,7)
        logits = self.net.classifier(F.adaptive_avg_pool2d(feats, 1).flatten(1))
        p = torch.softmax(logits / self.T, 1)[0, self.imp].item()
        # class-activation map: per-cell contribution to logit(impassable) - logit(driveable)
        cam = torch.einsum("c,chw->hw", self.w_diff, feats[0])
        scale = cam.abs().max().clamp_min(1e-6)
        return {"p_imp": p, "cam": (cam / scale).flatten().tolist(), "cam_hw": list(cam.shape),
                "cam_scale": float(scale)}

    def check_against_onnx(self) -> float | None:
        """Max |p_torch - p_onnx| on a few random frames: proves the server runs the exported model."""
        try:
            from morphobot.perception.terrain_net import TerrainNet
            onnx = TerrainNet(self.onnx_path)
        except Exception:
            return None
        rng = np.random.default_rng(0)
        diffs = []
        for _ in range(3):
            img = Image.fromarray(rng.integers(0, 255, (252, 448, 3), dtype=np.uint8))
            diffs.append(abs(self.terrain(img)["p_imp"] - onnx(img)))
        return max(diffs)

    def _timed_person(self, img):
        t0 = time.perf_counter()
        det = self.person(img)
        return {"p": det["p_person"], "box": det["box"]}, (time.perf_counter() - t0) * 1e3

    def __call__(self, img: Image.Image) -> dict:
        with self.lock:  # one frame at a time; the two networks run in parallel on it
            fut = self.pool.submit(self._timed_person, img) if self.person is not None else None
            t0 = time.perf_counter()
            out = self.terrain(img)
            ms_terrain = (time.perf_counter() - t0) * 1e3
            out["person"], ms_person = fut.result() if fut else (None, 0.0)
        out["ms"] = {"terrain": ms_terrain, "person": ms_person}
        out["size"] = [img.width, img.height]
        return out


def decode_frame(body: bytes, headers) -> Image.Image:
    """Raw RGBA from the sim page (X-Width/X-Height), or any encoded image (JPEG/PNG)."""
    w, h = int(headers.get("X-Width", 0) or 0), int(headers.get("X-Height", 0) or 0)
    if w and h:
        if len(body) != w * h * 4:
            raise ValueError(f"expected {w * h * 4} bytes for {w}x{h} RGBA, got {len(body)}")
        return Image.frombuffer("RGBA", (w, h), body, "raw", "RGBA", 0, 1).convert("RGB")
    return Image.open(io.BytesIO(body)).convert("RGB")


# ----------------------------------------------------------------------------------------------- HTTP
class Session:
    FIELDS = ["wall_time", "sim_time", "stage", "node", "mode", "p_imp_model", "p_imp_standin",
              "p_person_model", "p_person_standin", "net_paused", "ms_terrain", "ms_person"]

    def __init__(self, save_every: int):
        OUT_DIR.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.csv_path = OUT_DIR / f"live_{stamp}.csv"
        self._f = open(self.csv_path, "w", newline="")
        self._w = csv.DictWriter(self._f, self.FIELDS)
        self._w.writeheader()
        self.frames_dir = OUT_DIR / f"frames_{stamp}"
        self.save_every = save_every
        self.n = 0
        self.lock = threading.Lock()

    def log(self, hdr, out, img):
        def h(k):
            return hdr.get(k, "")
        with self.lock:
            self.n += 1
            self._w.writerow({
                "wall_time": f"{time.time():.3f}", "sim_time": h("X-Sim-Time"), "stage": h("X-Stage"),
                "node": h("X-Node"), "mode": h("X-Mode"), "p_imp_model": f"{out['p_imp']:.4f}",
                "p_imp_standin": h("X-Standin-Imp"),
                "p_person_model": f"{out['person']['p']:.4f}" if out["person"] else "",
                "p_person_standin": h("X-Standin-Person"), "net_paused": h("X-Paused"),
                "ms_terrain": f"{out['ms']['terrain']:.1f}", "ms_person": f"{out['ms']['person']:.1f}"})
            self._f.flush()
            if self.save_every and self.n % self.save_every == 0:
                self.frames_dir.mkdir(exist_ok=True)
                img.save(self.frames_dir / f"t{float(h('X-Sim-Time') or 0):07.2f}_{h('X-Stage') or 'na'}"
                         f"_imp{out['p_imp']:.2f}.jpg", quality=90)


class CaptureStore:
    """Labelled frames for the synthetic dataset (data/sim_v3/raw/<episode>/), written by the page in capture mode."""

    def __init__(self):
        self.lock = threading.Lock()
        self.n = 0

    def save(self, img: Image.Image, meta: dict):
        ep = "".join(c for c in str(meta.get("episode", "ep")) if c.isalnum() or c in "_-") or "ep"
        d = CAPTURE_DIR / ep
        with self.lock:
            d.mkdir(parents=True, exist_ok=True)
            name = f"{int(meta.get('idx', self.n)):06d}_{meta.get('view', {}).get('k', 0)}.jpg"
            img.save(d / name, quality=92)
            meta["file"] = name
            with open(d / "labels.jsonl", "a", encoding="utf-8") as f:
                f.write(json.dumps(meta) + "\n")
            self.n += 1


def make_handler(page: bytes, models: LiveModels, session: Session, store: CaptureStore | None = None):
    static = {"/": (page, "text/html; charset=utf-8")}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):  # keep the console readable
            pass

        def _send(self, code, body: bytes, ctype: str):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path in static:
                return self._send(200, *static[path])
            if path == "/mbai.js":  # read on every request so edits show up on reload
                return self._send(200, (WEB_DIR / "mbai.js").read_bytes(), "text/javascript; charset=utf-8")
            if path == "/health":
                if models is None:  # --capture-only
                    info = {"ok": True, "capture_only": True, "temperature": 1.0, "person": False,
                            "captured": store.n if store else 0}
                else:
                    info = {"ok": True, "temperature": models.T, "person": models.person is not None,
                            "terrain_version": models.terrain_version, "person_version": models.person_version,
                            "log": str(session.csv_path.relative_to(ROOT)), "captured": store.n if store else 0}
                return self._send(200, json.dumps(info).encode(), "application/json")
            self._send(404, b"not found", "text/plain")

        def do_POST(self):
            if self.path not in ("/infer", "/capture"):
                return self._send(404, b"not found", "text/plain")
            n = int(self.headers.get("Content-Length", 0))
            if not 0 < n < 5_000_000:
                return self._send(400, b"bad frame", "text/plain")
            if self.path == "/capture":
                try:
                    from urllib.parse import unquote
                    img = decode_frame(self.rfile.read(n), self.headers)
                    store.save(img, json.loads(unquote(self.headers.get("X-Meta", "%7B%7D"))))
                    return self._send(200, b'{"ok":true}', "application/json")
                except Exception as exc:
                    return self._send(500, json.dumps({"error": f"{type(exc).__name__}: {exc}"}).encode(),
                                      "application/json")
            if models is None:
                return self._send(503, b'{"error":"capture-only server"}', "application/json")
            try:
                img = decode_frame(self.rfile.read(n), self.headers)
                out = models(img)
                session.log(self.headers, out, img)
                self._send(200, json.dumps(out).encode(), "application/json")
            except Exception as exc:  # report, keep serving
                self._send(500, json.dumps({"error": f"{type(exc).__name__}: {exc}"}).encode(), "application/json")

    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--no-person", action="store_true", help="run TerrainNet only")
    ap.add_argument("--save-every", type=int, default=0, help="save every Nth analysed frame as JPEG")
    ap.add_argument("--write-html", action="store_true", help="also write the patched sim to outputs/sim_ai/")
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--sim", choices=sorted(SIMS), default="v3", help="which HTML sim build to serve")
    ap.add_argument("--terrain", default="latest", help="TerrainNet version: latest, v3 or v2")
    ap.add_argument("--person-weights", default="auto",
                    help="fine-tuned person detector checkpoint; 'auto' = newest under outputs/person_v*/, "
                         "'coco' = the original COCO detector")
    ap.add_argument("--capture-only", action="store_true",
                    help="serve the sim for dataset capture only (no models loaded)")
    args = ap.parse_args()

    torch.set_num_threads(max(1, min(4, torch.get_num_threads())))
    page = build_patched_html(args.sim)
    if args.write_html:
        OUT_DIR.mkdir(parents=True, exist_ok=True)
        (OUT_DIR / "morphobot-sim-ai.html").write_bytes(page)
    class Server(ThreadingHTTPServer):
        # On Windows SO_REUSEADDR lets a second server bind the same port silently, and the browser then talks to
        # whichever old instance answers.  Without it, a second start fails with "address already in use".
        allow_reuse_address = False

    try:  # bind first, so a port clash fails before the slow model loading
        server = Server(("127.0.0.1", args.port), BaseHTTPRequestHandler)
    except OSError:
        sys.exit(f"Port {args.port} is already in use: another sim_ai_server is probably running. "
                 f"Stop it, or start this one with --port {args.port + 1}.")
    if args.capture_only:
        server.RequestHandlerClass = make_handler(page, None, None, CaptureStore())
        print(f"Capture-only server: http://127.0.0.1:{args.port}/ -> {CAPTURE_DIR.relative_to(ROOT)}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        return
    print("Loading models ...", flush=True)
    models = LiveModels(use_person=not args.no_person, terrain=args.terrain,
                        person_weights=None if args.person_weights == "coco" else args.person_weights)
    d = models.check_against_onnx()
    msg = f"TerrainNet {models.terrain_version} loaded (T = {models.T:.3f})"
    print(msg + (f"; matches its exported ONNX to {d:.1e}" if d is not None else ""), flush=True)
    if models.person is not None:
        print(f"Person detector: {models.person_version}", flush=True)
    session = Session(args.save_every)
    server.RequestHandlerClass = make_handler(page, models, session, CaptureStore())
    url = f"http://127.0.0.1:{args.port}/"
    print(f"Sim with live AI: {url}\nLogging analysed frames to {session.csv_path.relative_to(ROOT)}\nCtrl+C to stop.",
          flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print(f"\nStopped. {session.n} frames analysed.")


if __name__ == "__main__":
    main()
