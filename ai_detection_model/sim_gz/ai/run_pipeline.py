"""Run the whole new-design AI pipeline in order, with one log per step.

    python sim_gz/ai/run_pipeline.py                     # everything (~4-5 h on a laptop CPU)
    python sim_gz/ai/run_pipeline.py --wait-capture      # start now, begin when capture_all.sh has finished
    python sim_gz/ai/run_pipeline.py --from trav         # resume from a step
    python sim_gz/ai/run_pipeline.py --only det_eval,search

Steps
    index        build_index.py --check        dataset index, split by building, statistics
    det_train    train_survivor.py             PersonNet v4                         (~2-3 h)
    det_eval     eval_survivor.py              test buildings: v4 vs v3 vs COCO, gate from validation
    det_export   export_survivor.py            ONNX FP32 + INT8 (+ TensorRT command for the Jetson)
    fusion       fusion.py --eval              camera + LiDAR survivor localisation error
    trav         train_trav.py                 TravNet train, test vs height rule, ONNX  (~30-60 min)
    search       bench_search.py (x2)          AI search vs baselines, normal and degraded sensing
Logs: outputs/pipeline_logs/sim_gz_<step>.log
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
LOGS = ROOT / "outputs" / "pipeline_logs"
CAPTURE_LOG = ROOT / "data" / "sim_gz" / "capture_log.txt"

STEPS = [
    ("index", [["build_index.py", "--check"]]),
    ("det_train", [["train_survivor.py"]]),
    ("det_eval", [["eval_survivor.py"]]),
    ("det_export", [["export_survivor.py"]]),
    ("fusion", [["fusion.py", "--eval", "--split", "test"]]),
    ("trav", [["train_trav.py"]]),
    ("search", [["bench_search.py"], ["bench_search.py", "--recall-scale", "0.4", "--tag", "_hard"]]),
]


def capture_finished() -> bool:
    if not CAPTURE_LOG.exists():
        return False
    lines = CAPTURE_LOG.read_text(errors="ignore").splitlines()
    starts = [i for i, l in enumerate(lines) if l.startswith("=== capture")]
    return bool(starts) and any(l.startswith("=== done") for l in lines[starts[-1]:])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--from", dest="start", default=None, choices=[s for s, _ in STEPS])
    ap.add_argument("--only", default=None, help="comma-separated steps")
    ap.add_argument("--wait-capture", action="store_true")
    a = ap.parse_args()
    names = [s for s, _ in STEPS]
    todo = names[names.index(a.start):] if a.start else names
    if a.only:
        todo = [s for s in names if s in a.only.split(",")]
    if a.wait_capture:
        print("waiting for capture_all.sh to finish ...", flush=True)
        while not capture_finished():
            time.sleep(60)
        print("capture finished", flush=True)
    LOGS.mkdir(parents=True, exist_ok=True)
    for name, cmds in STEPS:
        if name not in todo:
            continue
        log = LOGS / f"sim_gz_{name}.log"
        t0 = time.time()
        print(f"[{time.strftime('%H:%M')}] {name} ... (log: {log})", flush=True)
        with log.open("w", encoding="utf-8") as fh:
            for c in cmds:
                fh.write(f"$ python {' '.join(c)}\n")
                fh.flush()
                r = subprocess.run([sys.executable, "-u", str(HERE / c[0]), *c[1:]], cwd=ROOT, stdout=fh,
                                   stderr=subprocess.STDOUT)
                if r.returncode != 0:
                    print(f"  FAILED (exit {r.returncode}); see {log}", flush=True)
                    raise SystemExit(r.returncode)
        tail = [l for l in log.read_text(encoding="utf-8", errors="ignore").splitlines() if l.strip()][-4:]
        print(f"  done in {(time.time() - t0) / 60:.1f} min", *("    " + l for l in tail), sep="\n", flush=True)
    print("pipeline complete: reports in outputs/person_v4, outputs/fusion, outputs/trav_v1, outputs/search")


if __name__ == "__main__":
    main()
