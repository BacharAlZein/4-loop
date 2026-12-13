"""Does the deployed TravNet (ONNX) still hold with the v3.1 LiDAR noise? Test buildings, no retraining.

    python sim_gz/ai/eval_trav_noise.py [--smoke 0.3]

Scores the 1200 test scans three ways: as captured (Gazebo's 1 cm noise), with the v3.1 noise added (2 cm in total
+ 1 % beam dropout, realism.py), and optionally with smoke dropout. Writes outputs/trav_v1/metrics/noise_report.md.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import LIDAR_Z, OUT, ROOT, load_index, load_lidar  # noqa: E402
from geometry import CLASSES, IGNORE  # noqa: E402
from realism import extra_lidar_sigma, lidar_noise  # noqa: E402
from train_trav import Scorer  # noqa: E402
from trav_data import TravDataset, bev_features, evidence, labels_for  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--smoke", type=float, default=None, help="also test this smoke density (dropout 1 % + 0.6 x smoke)")
    a = ap.parse_args()
    import onnxruntime as ort

    sess = ort.InferenceSession(str(OUT / "trav_v1" / "onnx" / "travnet.onnx"), providers=["CPUExecutionProvider"])
    recs = load_index("test")
    ds = TravDataset(recs, False)
    cases = {"Gazebo only (1 cm)": None, "v3.1 (2 cm + 1 % dropout)": 0.0}
    if a.smoke is not None:
        cases[f"v3.1 + smoke {a.smoke:g}"] = a.smoke
    sig = extra_lidar_sigma()
    res = {}
    for name, smoke in cases.items():
        rng = np.random.default_rng(0)
        sc = Scorer()
        for r in recs:
            top, bot = load_lidar(ROOT / r["lidar"], ("top",)), load_lidar(ROOT / r["lidar"], ("bottom",))
            if smoke is not None:
                top = lidar_noise(top, (0, 0, LIDAR_Z), rng, sig, smoke)
                bot = lidar_noise(bot, (0, 0, -LIDAR_Z), rng, sig, smoke)
            X = bev_features(np.concatenate([top, bot]), bot)
            Y = labels_for(ds.building(r["seed"]), r["pose"], r["floor"]).astype(np.int64)
            Y[~evidence(X)] = IGNORE
            pred = sess.run(None, {"bev": X[None]})[0][0].argmax(0)
            sc.add(pred, Y)
        res[name] = sc.report()
        x = res[name]
        print(name, {k: (round(x[k]["miou"], 3), round(x[k]["unsafe_rate"], 4)) for k in ("<2 m", "all")}, flush=True)
    L = ["# TravNet with the v3.1 LiDAR noise (test buildings s136-s139, 1200 scans, no retraining)", "",
         "| LiDAR | range | mIoU | unsafe rate | missed hazard (10 cm tol.) | false hazard | recall free/crouch/blocked/drop |",
         "|---|---|---|---|---|---|---|"]
    for name, rep in res.items():
        for k in ("<2 m", "2-4 m", "all"):
            x = rep[k]
            L.append(f"| {name} | {k} | {x['miou']:.3f} | {x['unsafe_rate']:.4f} | {x['missed_hazard_10cm']:.4f} | "
                     f"{x['false_hazard_rate']:.3f} | " + " / ".join(f"{x['recall'][c]:.2f}" for c in CLASSES) + " |")
    out = OUT / "trav_v1" / "metrics"
    (out / "noise_report.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    (out / "noise_report.json").write_text(json.dumps(res, indent=1))
    print("\n".join(L))


if __name__ == "__main__":
    main()
