"""Reproduce the FYP2 v3 models end to end (after scripts/capture_sim_dataset.py has captured the sim episodes).

Steps (each logged to outputs/pipeline_logs/<step>.log; a failing step stops the pipeline):
  1. src/prepare_sim_dataset.py           sim terrain/person splits + Penn-Fudan splits
  2. TerrainNet v3: train -> calibrate -> evaluate (vs v1) -> export ONNX (+ INT8)
  3. person detector v3: train_person -> export_person_onnx (+ INT8)
  4. src/reliability.py                   full reliability suite -> outputs/reliability/

Run:  python scripts/run_v3_pipeline.py                 (~1.5-2.5 h on a laptop CPU)
      python scripts/run_v3_pipeline.py --from 3        (resume at step 3)
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LOGS = ROOT / "outputs" / "pipeline_logs"
V3 = {"TERRAIN_MODEL_VERSION": "v3"}
STEPS = [
    (1, "prepare_sim_dataset", ["src/prepare_sim_dataset.py"], {}),
    (2, "terrain_v3_train", ["src/train.py"], V3),
    (2, "terrain_v3_calibrate", ["src/calibrate.py"], V3),
    (2, "terrain_v3_evaluate", ["src/evaluate.py", "--compare-v1"], V3),
    (2, "terrain_v3_export", ["src/export_onnx.py"], V3),
    (3, "person_v3_train", ["src/train_person.py"], {}),
    (3, "person_v3_export", ["src/export_person_onnx.py"], {}),
    (4, "reliability", ["src/reliability.py"], {}),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--from", dest="start", type=int, default=1)
    ap.add_argument("--to", dest="stop", type=int, default=4)
    args = ap.parse_args()
    LOGS.mkdir(parents=True, exist_ok=True)
    for num, name, cmd, env in STEPS:
        if not args.start <= num <= args.stop:
            continue
        t0 = time.time()
        print(f"[{num}] {name} ...", flush=True)
        with open(LOGS / f"{name}.log", "w", encoding="utf-8") as log:
            r = subprocess.run([sys.executable, *cmd], cwd=ROOT, env={**os.environ, **env, "PYTHONIOENCODING": "utf-8"},
                               stdout=log, stderr=subprocess.STDOUT)
        print(f"    {'ok' if r.returncode == 0 else 'FAILED'} in {time.time() - t0:.0f} s  (log: {LOGS / (name + '.log')})",
              flush=True)
        if r.returncode:
            sys.exit(r.returncode)


if __name__ == "__main__":
    main()
