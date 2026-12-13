"""Check 1: does the Gazebo-trained survivor detector (PersonNet v4) see the v3 simulator's survivors?

Test set: data/sim_v3/person/test.json (held-out mission ep07 of the v3.0 simulator, rendered onboard camera,
448 x 252, 64 deg; boxes from the 3-D scene). PersonNet v3 was trained on the other v3 missions, so it is the
in-domain reference; PersonNet v4 was fine-tuned from v3 on Gazebo buildings only.

    python sim_v3_ai/check_person.py            -> outputs/sim_v3_ai/person_check.json
"""

from __future__ import annotations

import json
import time

import numpy as np
from PIL import Image

from common_v3 import OUT, ROOT
from det_eval import summary  # sim_gz/ai
from morphobot.perception.person_net import OnnxPersonDetector

MODELS = {"v4 (Gazebo)": ROOT / "outputs" / "person_v4" / "onnx",
          "v3 (v3 sim, in-domain)": ROOT / "outputs" / "person_v3" / "onnx"}


def main():
    recs = json.loads((ROOT / "data" / "sim_v3" / "person" / "test.json").read_text())
    res = {"test_frames": len(recs), "positive_frames": sum(r["kind"] == "pos" for r in recs)}
    for name, d in MODELS.items():
        if not (d / "person_detector.onnx").exists():
            res[name] = "not exported"
            continue
        det = OnnxPersonDetector(d)
        preds, t0 = [], time.perf_counter()
        for r in recs:
            b, s = det.detect(Image.open(ROOT / r["path"]))
            preds.append({"boxes": b, "scores": s})
        ms = 1000 * (time.perf_counter() - t0) / len(recs)
        res[name] = {g: summary(preds, recs, gate=g) for g in (0.5, 0.8)}
        res[name]["cpu_ms_per_frame"] = round(ms, 1)
        # recall by box height (a proxy for distance: the v3 camera is 252 px tall)
        by = {}
        for lo, hi in ((0, 20), (20, 40), (40, 80), (80, 999)):
            sel = [i for i, r in enumerate(recs) if r["boxes"] and lo <= max(b[3] - b[1] for b in r["boxes"]) < hi]
            if sel:
                hit = [len(preds[i]["scores"]) and float(np.max(preds[i]["scores"])) >= 0.5 for i in sel]
                by[f"box height {lo}-{hi} px"] = {"frames": len(sel), "frame_tpr@0.5": round(float(np.mean(hit)), 3)}
        res[name]["by_size"] = by
        print(name, json.dumps({g: {k: round(v, 3) if isinstance(v, float) else v for k, v in res[name][g].items()}
                                for g in (0.5, 0.8)}, indent=1), by, f"{ms:.0f} ms/frame")
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "person_check.json").write_text(json.dumps(res, indent=1, default=float))
    print("->", OUT / "person_check.json")


if __name__ == "__main__":
    main()
