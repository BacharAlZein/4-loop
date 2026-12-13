"""Check 2: does TravNet (trained on the Gazebo buildings) map the v3 building correctly from the two Airy clouds?

Random robot poses on the storeys the robot can stand on (0, 2, 3; storey 1 is pancaked, 4 is not reachable),
on free cells with 0.35 m clearance (the robot's radius), random heading. At each pose: both Airy clouds from
airy_v3.py -> TravNet (ONNX) -> per-cell FREE / CROUCH / BLOCKED / DROP, scored against the exact labels of the
v3 building with the same scorer as the Gazebo test report (train_trav.Scorer), next to the height-band rule.
A separate "street" group (outside the door) checks the known limit "TravNet calls the street a drop".

    python sim_v3_ai/check_trav.py [--per-floor 50] [--workers 6]  -> outputs/sim_v3_ai/trav_check.{json,png}
    V3_NEAR_WALL=1 python ...  (PowerShell: $env:V3_NEAR_WALL=1)    -> trav_check_nearwall.*: near wall solid to the
                                                                       LiDAR (the sim cuts it away for the viewer)
"""

from __future__ import annotations

import argparse
import json
import math
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from scipy import ndimage

import common_v3  # noqa: F401
from common_v3 import OUT, ROOT

TRAV_ONNX = ROOT / "outputs" / "trav_v1" / "onnx" / "travnet.onnx"
GROUPS = {"storey 0 (inside)": 0, "storey 2": 2, "storey 3": 3, "street": 0}


def sample_poses(n_per: int, seed: int = 0):
    import v3_world as W

    rng = np.random.default_rng(seed)
    lab = W.label_rasters()
    r = int(round(0.35 / W.RES))
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    disk = xx ** 2 + yy ** 2 <= r * r
    poses = []
    for g, f in GROUPS.items():
        ok = ndimage.binary_erosion(lab[f] == 0, structure=disk)          # FREE all around the robot
        i, j = np.nonzero(ok)
        x = W.X0 + (i + 0.5) * W.RES
        y = W.Y0 + (j + 0.5) * W.RES
        inside = W.interior_mask(np.c_[x, y], f)
        if g == "street":
            sel = (~inside) & (x > -10.0) & (x < W.SCN["door"] - 0.5) & (np.abs(y) < 2.5)
        else:
            sel = inside
        idx = np.nonzero(sel)[0]
        for k in rng.choice(idx, size=min(n_per, len(idx)), replace=False):
            poses.append((g, float(x[k]), float(y[k]), f, float(rng.uniform(-math.pi, math.pi))))
    return poses


def _one(args):
    g, x, y, f, yaw, k = args
    import onnxruntime as ort

    import v3_world as W
    from airy_v3 import scan
    from geometry import IGNORE, worst
    from trav_data import CELL_X, CELL_Y, bev_features, evidence, rule_baseline

    global _SESS
    if "_SESS" not in globals():
        _SESS = ort.InferenceSession(str(TRAV_ONNX), providers=["CPUExecutionProvider"])
    top, bot = scan(x, y, f, yaw, np.random.default_rng(k))
    X = bev_features(np.concatenate([top, bot]), bot)
    pred = _SESS.run(None, {"bev": X[None]})[0][0].argmax(0).astype(np.uint8)
    c, s = math.cos(yaw), math.sin(yaw)
    Y = None
    for dx in (-0.025, 0.025):
        for dy in (-0.025, 0.025):
            bx, by = CELL_X + dx, CELL_Y + dy
            lab = W.lookup(np.stack([x + c * bx - s * by, y + s * bx + c * by], -1), f)
            Y = lab if Y is None else worst(Y, lab)
    ev = evidence(X)
    Y[~ev] = IGNORE
    # the slab holes on their own (storey 3): what TravNet calls the observed cells of a hole
    wxy = np.stack([x + c * CELL_X - s * CELL_Y, y + s * CELL_X + c * CELL_Y], -1).reshape(-1, 2)
    hole = W.hole_mask(wxy, f).reshape(CELL_X.shape) & ev
    hole_pred = np.bincount(pred[hole], minlength=4)[:4]
    return g, X, pred, rule_baseline(X), Y, hole_pred


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--per-floor", type=int, default=50)
    ap.add_argument("--workers", type=int, default=6)
    a = ap.parse_args()
    from train_trav import Scorer

    poses = sample_poses(a.per_floor)
    jobs = [(*p, k) for k, p in enumerate(poses)]
    sc = {g: (Scorer(), Scorer()) for g in GROUPS}
    sc_all = (Scorer(), Scorer())
    examples = {}
    hole_pred = np.zeros(4, np.int64)
    with ProcessPoolExecutor(a.workers) as ex:
        for n, (g, X, pred, rule, Y, hp) in enumerate(ex.map(_one, jobs, chunksize=2)):
            hole_pred += hp
            sc[g][0].add(pred, Y)
            sc[g][1].add(rule, Y)
            if g != "street":
                sc_all[0].add(pred, Y)
                sc_all[1].add(rule, Y)
            examples.setdefault(g, (X, pred, rule, Y))
            if n % 20 == 0:
                print(f"{n}/{len(jobs)}", flush=True)
    keys = ("accuracy", "miou", "unsafe_rate", "missed_hazard_10cm", "false_hazard_rate", "recall", "cells")
    import v3_world as W

    tag = "_nearwall" if W.NEAR_WALL else ""
    res = {"poses": len(jobs), "near_wall_for_sensors": W.NEAR_WALL, "per_group": {}, "gazebo_test_reference": None,
           "hole_cells_predicted": dict(zip(("free", "crouch", "blocked", "drop"), hole_pred.tolist()))}
    print("observed slab-hole cells (storey 3) predicted free/crouch/blocked/drop:", hole_pred.tolist())
    for name, (t, r) in [("all inside (0, 2, 3)", sc_all), *sc.items()]:
        rt, rr = t.report()["all"], r.report()["all"]
        res["per_group"][name] = {"travnet": {k: rt[k] for k in keys}, "rule": {k: rr[k] for k in keys},
                                  "travnet_confusion": rt["confusion"]}
        print(f"{name:22s} TravNet acc {rt['accuracy']:.3f} mIoU {rt['miou']:.3f} unsafe {rt['unsafe_rate']:.3f} "
              f"missed {rt['missed_hazard_10cm']:.3f} false-hazard {rt['false_hazard_rate']:.3f} | rule acc "
              f"{rr['accuracy']:.3f} unsafe {rr['unsafe_rate']:.3f}")
    ref = ROOT / "outputs" / "trav_v1" / "metrics" / "test_report.json"
    if ref.exists():
        g = json.loads(ref.read_text())["travnet"]["all"]
        res["gazebo_test_reference"] = {k: g[k] for k in keys}
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / f"trav_check{tag}.json").write_text(json.dumps(res, indent=1))
    plot(examples, OUT / f"trav_check{tag}.png")
    print("->", OUT / f"trav_check{tag}.json")


def plot(examples, path):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap

    cmap = ListedColormap(["#e9efe6", "#f2c14e", "#555555", "#d1495b", "#ffffff"])
    fig, ax = plt.subplots(len(examples), 4, figsize=(12, 3 * len(examples)))
    for r, (g, (X, pred, rule, Y)) in enumerate(examples.items()):
        Yv = np.where(Y == 255, 4, Y)
        for c, (img, t) in enumerate(((X[2:5].sum(0), "returns 5-55 cm"), (Yv, "v3 truth"), (pred, "TravNet"), (rule, "height rule"))):
            kw = {} if c == 0 else {"cmap": cmap, "vmin": 0, "vmax": 4}
            ax[r, c].imshow(img.T, origin="lower", **kw)
            ax[r, c].set_title(f"{g}: {t}", fontsize=8)
            ax[r, c].axis("off")
    fig.tight_layout()
    fig.savefig(path, dpi=90)


if __name__ == "__main__":
    main()
