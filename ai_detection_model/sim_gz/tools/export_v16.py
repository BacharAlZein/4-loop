"""Export the real robot (v1.6 kneel & flip, arm-wheel 1.2) from the team's v3.1 simulator into Gazebo meshes.

The geometry is NOT redrawn here: the team's own morphobot-v3.1/robot.js (real component sizes, CAD arm length)
is loaded in a headless browser with three.js (served by sim_v3_ai/serve_v31.py, read-only), and every mesh is
read back and split into the robot's rigid parts:

    body        chassis, electronics, landing feet, hip-pitch servos (servo A), O2 cradle
    yaw_<leg>   what turns with the hip pitch J1: servo cover + roll servo (servo B)
    roll_<leg>  what turns with the roll J2: arm, axle stem, MAD 5010, 14" prop, the 400 mm wheel, the N20

Legs FL FR RL RR (morph.js LEGS). Each part is written in its own joint frame (three.js axes: x forward, y up, z to
the leg's side), grouped by colour into binary STL files, plus models/morphobot_v16/parts.json with the colours and
the leg constants the kinematics need (v16.py). The left/right mirror of robot.js is baked into the vertices, so
every part pose in Gazebo is a proper rotation.

    python sim_gz/tools/export_v16.py          (Windows: needs playwright + Chrome or Edge, like sim_v3_ai)
"""

from __future__ import annotations

import base64
import json
import struct
import sys
import threading
from http.server import ThreadingHTTPServer
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]                                      # ai_detection_model
sys.path.insert(0, str(ROOT / "sim_v3_ai"))
from serve_v31 import IMPORT_MAP, make_handler  # noqa: E402

OUT = HERE.parent / "models" / "morphobot_v16"

JS = r"""
async () => {
  const THREE = await import('three');
  const {buildRobot} = await import('/v31/robot.js');
  const {P, LEGS} = await import('/v31/morph.js');
  const R = buildRobot();
  R.root.updateMatrixWorld(true);
  // proper (mirror-free) frame of each part at J1 = J2 = 0, in the robot (root) frame
  const frames = {body: new THREE.Matrix4()};
  LEGS.forEach(({name, fx, side}, i) => {
    frames['yaw_' + name] = new THREE.Matrix4().makeTranslation(fx * P.ax, 0, side * P.zy);
    frames['roll_' + name] = new THREE.Matrix4().makeTranslation(fx * P.ax, 0, side * (P.zy + P.zr));
  });
  const partOf = (o) => {
    for (let a = o; a; a = a.parent) {
      for (let i = 0; i < R.legs.length; i++) {
        if (a === R.legs[i].roll) return 'roll_' + LEGS[i].name;
        if (a === R.legs[i].yaw) return 'yaw_' + LEGS[i].name;
      }
    }
    return 'body';
  };
  const out = {};
  const v = new THREE.Vector3();
  const push = (part, color, opacity, geo, M) => {
    const inv = frames[part].clone().invert();
    const T = inv.multiply(M);
    const flip = T.determinant() < 0;
    const pos = geo.attributes.position;
    const idx = geo.index ? geo.index.array : null;
    const n = idx ? idx.length : pos.count;
    const key = part + '|' + color;
    const arr = (out[key] = out[key] || {part, color, opacity, tri: []});
    for (let k = 0; k < n; k += 3) {
      const ids = idx ? [idx[k], idx[k + 1], idx[k + 2]] : [k, k + 1, k + 2];
      if (flip) ids.reverse();
      for (const j of ids) {
        v.fromBufferAttribute(pos, j).applyMatrix4(T);
        arr.tri.push(v.x, v.y, v.z);
      }
    }
  };
  const tmp = new THREE.Matrix4();
  R.root.traverse((o) => {
    if (!o.isMesh || !o.visible) return;
    const mat = Array.isArray(o.material) ? o.material[0] : o.material;
    if (mat.transparent && mat.opacity < 0.05) return;           // the prop blur disc (shown only in flight)
    const part = partOf(o);
    const color = '#' + mat.color.getHexString();
    if (o.isInstancedMesh) {
      for (let i = 0; i < o.count; i++) {
        o.getMatrixAt(i, tmp);
        push(part, color, 1, o.geometry, o.matrixWorld.clone().multiply(tmp));
      }
    } else push(part, color, 1, o.geometry, o.matrixWorld);
  });
  const res = [];
  for (const k in out) {
    const f = new Float32Array(out[k].tri);
    let s = '';
    const b = new Uint8Array(f.buffer);
    for (let i = 0; i < b.length; i += 8192) s += String.fromCharCode.apply(null, b.subarray(i, i + 8192));
    res.push({part: out[k].part, color: out[k].color, b64: btoa(s), n: f.length / 9});
  }
  const legs = LEGS.map(({name, fx, side}) => ({name, fx, side}));
  return {meshes: res, P: {ax: P.ax, zy: P.zy, zr: P.zr, L: P.L, wheelR: P.wheelR, wheelMid: P.wheelMid,
          propR: P.propR, servoRate: P.servoRate}, legs};
}
"""


def write_stl(path: Path, tri: np.ndarray):
    tri = tri.reshape(-1, 3, 3)
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(tri), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, tri
    with open(path, "wb") as f:
        f.write(b"morphobot v1.6 from morphobot-v3.1/robot.js".ljust(80, b" "))
        f.write(struct.pack("<I", len(tri)))
        f.write(rec.tobytes())


def main():
    from playwright.sync_api import sync_playwright

    page_html = f"""<!doctype html><html><head><meta charset="utf-8">{IMPORT_MAP}</head><body></body></html>""".encode()
    srv = ThreadingHTTPServer(("127.0.0.1", 8781), make_handler(page_html))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    with sync_playwright() as pw:
        try:
            browser = pw.chromium.launch(channel="chrome", headless=True)
        except Exception:
            browser = pw.chromium.launch(channel="msedge", headless=True)
        page = browser.new_page()
        errors = []
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.goto("http://127.0.0.1:8781/")
        res = page.evaluate(JS)
        browser.close()
    srv.shutdown()
    if errors:
        print("page errors:", errors)
    (OUT / "meshes").mkdir(parents=True, exist_ok=True)
    for old in (OUT / "meshes").glob("*.stl"):
        old.unlink()
    parts = {}
    for m in res["meshes"]:
        tri = np.frombuffer(base64.b64decode(m["b64"]), np.float32)
        name = f"{m['part']}_{m['color'][1:]}.stl"
        write_stl(OUT / "meshes" / name, tri)
        parts.setdefault(m["part"], []).append({"mesh": name, "color": m["color"], "triangles": m["n"]})
    meta = {"source": "morphobot-v3.1/robot.js (buildRobot), morph.js P / LEGS", "axes": "three.js: x forward, y up, z side",
            "P": res["P"], "legs": res["legs"], "parts": parts}
    (OUT / "parts.json").write_text(json.dumps(meta, indent=1))
    tot = sum(m["n"] for m in res["meshes"])
    print(f"{len(res['meshes'])} meshes, {tot} triangles, parts: " +
          ", ".join(f"{k} {sum(x['triangles'] for x in v)}" for k, v in parts.items()))
    print("->", OUT)


if __name__ == "__main__":
    main()
