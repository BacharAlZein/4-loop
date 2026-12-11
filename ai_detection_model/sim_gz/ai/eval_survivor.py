"""Test the survivor detector on the held-out test buildings (never seen in training) and compare models.

  1. the decision gate is chosen on the VALIDATION buildings (lowest gate with <= 1 % false alarms per frame);
  2. every model is scored on the TEST buildings: AP@0.5, box recall / precision at the gate, frame-level
     ROC-AUC, true- and false-alarm rates;
  3. recall is broken down by distance, posture, buried / not buried, floor and box size, the questions a
     rescue team will ask ("does it find someone lying face down under debris 5 m away?");
  4. CPU latency, a PR-curve plot, a recall-by-condition plot and a gallery of the misses and false alarms.

    python sim_gz/ai/eval_survivor.py                         # v4 vs v3 vs COCO
    python sim_gz/ai/eval_survivor.py --models v4 --limit 300 # quick look
Writes outputs/person_v4/metrics/test_report.{json,md} and outputs/person_v4/plots/*.png
"""

from __future__ import annotations

import argparse
import json
import random
import sys
import time
from collections import defaultdict
from pathlib import Path

import numpy as np
import torch
from PIL import Image, ImageDraw
from torchvision.transforms.functional import pil_to_tensor

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from common import OUT, ROOT, load_index  # noqa: E402
from det_eval import apply_ignore, choose_gate, iou, summary  # noqa: E402
from person_detector import build_detector  # noqa: E402
from train_survivor import predict  # noqa: E402

RUN = OUT / "person_v4"
WEIGHTS = {"v4": RUN / "checkpoints" / "best_model.pt", "v3": OUT / "person_v3" / "checkpoints" / "best_model.pt", "coco": None}


def recs_of(split, limit, seed=0):
    rs = [{"path": r["image"], "boxes": r["boxes"], "ignore": r["ignore"], "people": r["people"], "floor": r["floor"],
           "id": r["id"]} for r in load_index(split)]
    if limit and len(rs) > limit:
        rs = random.Random(seed).sample(rs, limit)
    return rs


def breakdown(preds, recs, gate):
    """Box recall at the gate for each condition (a ground-truth box is found if a detection >= gate has IoU >= 0.5)."""
    groups = defaultdict(lambda: [0, 0])
    for p, r in zip(preds, recs):
        boxes, scores = np.asarray(p["boxes"]).reshape(-1, 4), np.asarray(p["scores"])
        keep = boxes[scores >= gate]
        for b, ig, who in zip(r["boxes"], r["ignore"], r["people"]):
            if ig:
                continue
            hit = bool(len(keep)) and iou([b], keep).max() >= 0.5
            h = b[3] - b[1]
            keys = [f"box height {'<24' if h < 24 else '24-48' if h < 48 else '48-96' if h < 96 else '>=96'} px",
                    f"floor {r['floor']}"]
            if who:
                d = who["dist"]
                keys += [f"distance {'<2' if d < 2 else '2-4' if d < 4 else '4-6' if d < 6 else '>=6'} m",
                         f"posture: {who['posture']}", "buried" if who["buried"] else "not buried", f"model: {who['model']}"]
            for k in keys:
                groups[k][0] += hit
                groups[k][1] += 1
    return {k: {"recall": v[0] / v[1], "n": v[1]} for k, v in sorted(groups.items())}


def latency(model, n=30):
    x = [torch.rand(3, 360, 640)]
    with torch.no_grad():
        for _ in range(3):
            model(x)
        t0 = time.perf_counter()
        for _ in range(n):
            model(x)
    return 1000 * (time.perf_counter() - t0) / n


def gallery(preds, recs, gate, path, kind, k=12):
    """Misses (survivor present, nothing >= gate) or false alarms (no survivor, detection >= gate)."""
    pp, gg = apply_ignore(preds, recs)
    idx = []
    for i, (p, g) in enumerate(zip(pp, gg)):
        best = float(np.max(p["scores"])) if len(p["scores"]) else 0.0
        if (kind == "miss" and g and best < gate) or (kind == "false_alarm" and not g and best >= gate):
            idx.append(i)
    random.Random(0).shuffle(idx)
    idx = idx[:k]
    if not idx:
        return 0
    tiles = []
    for i in idx:
        im = Image.open(ROOT / recs[i]["path"]).convert("RGB")
        d = ImageDraw.Draw(im)
        for b, ig in zip(recs[i]["boxes"], recs[i]["ignore"]):
            d.rectangle(b, outline=(120, 120, 120) if ig else (40, 220, 40), width=2)
        for b, s in zip(pp[i]["boxes"], pp[i]["scores"]):
            if s >= 0.3:
                d.rectangle(list(b), outline=(230, 40, 40) if s >= gate else (240, 170, 40), width=2)
                d.text((b[0] + 2, b[1] + 2), f"{s:.2f}", fill=(255, 255, 255))
        d.text((4, 4), recs[i]["id"], fill=(255, 255, 0))
        tiles.append(im.resize((320, 180)))
    cols = 4
    sheet = Image.new("RGB", (cols * 320, ((len(tiles) + cols - 1) // cols) * 180))
    for j, t in enumerate(tiles):
        sheet.paste(t, ((j % cols) * 320, (j // cols) * 180))
    sheet.save(path)
    return len(idx)


def pr_curve(preds, recs):
    p, g = apply_ignore(preds, recs)
    dets = sorted(((s, i, b) for i, x in enumerate(p) for b, s in zip(x["boxes"], x["scores"])), key=lambda d: -d[0])
    used = [np.zeros(len(x), bool) for x in g]
    n_gt = sum(len(x) for x in g)
    tp = []
    for s, i, b in dets:
        ok = False
        if g[i]:
            o = iou([b], g[i])[0]
            j = int(o.argmax())
            if o[j] >= 0.5 and not used[i][j]:
                used[i][j] = ok = True
        tp.append(ok)
    tp = np.asarray(tp, float)
    c = np.cumsum(tp)
    return c / max(n_gt, 1), c / np.arange(1, len(tp) + 1), np.asarray([d[0] for d in dets])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--models", default="v4,v3,coco")
    ap.add_argument("--limit", type=int, default=0, help="max frames per split (0 = all)")
    ap.add_argument("--max-fpr", type=float, default=0.01)
    ap.add_argument("--val", default="val", help="split the gate is chosen on")
    ap.add_argument("--test", default="test", help="split that is scored")
    ap.add_argument("--v4", default=str(WEIGHTS["v4"]), help="v4 checkpoint")
    a = ap.parse_args()
    WEIGHTS["v4"] = Path(a.v4)
    (RUN / "metrics").mkdir(parents=True, exist_ok=True)
    (RUN / "plots").mkdir(parents=True, exist_ok=True)
    val, test = recs_of(a.val, a.limit, 1), recs_of(a.test, a.limit, 2)
    print(f"validation {len(val)} frames, test {len(test)} frames (held-out buildings)")
    report, curves = {"test_frames": len(test), "val_frames": len(val)}, {}
    for name in a.models.split(","):
        w = WEIGHTS[name]
        if w is not None and not Path(w).exists():
            print(f"{name}: no weights at {w}, skipped")
            continue
        model, _ = build_detector(str(w) if w else None)
        t0 = time.time()
        gate = choose_gate(predict(model, val), val, a.max_fpr)
        preds = predict(model, test)
        res = summary(preds, test, gate["gate"])
        res80 = summary(preds, test, 0.80)
        res.update({"val_gate": gate, "at_0.80": {k: res80[k] for k in ("box_recall", "box_precision", "frame_tpr", "frame_fpr")},
                    "breakdown": breakdown(preds, test, gate["gate"]), "cpu_ms_640x360": latency(model)})
        report[name] = res
        curves[name] = pr_curve(preds, test)
        print(f"{name:5s} AP50 {res['ap50']:.3f} | gate {gate['gate']:.2f}: box recall {res['box_recall']:.3f} "
              f"precision {res['box_precision']:.3f}, frame TPR {res['frame_tpr']:.3f} FPR {res['frame_fpr']:.3f} | "
              f"{res['cpu_ms_640x360']:.0f} ms/frame CPU | {time.time() - t0:.0f}s")
        if name == a.models.split(",")[0]:
            for kind, fname in (("miss", "test_misses.png"), ("false_alarm", "test_false_alarms.png")):
                n = gallery(preds, test, gate["gate"], RUN / "plots" / fname, kind)
                print(f"  {n} examples ({kind}) -> plots/{fname}")
    (RUN / "metrics" / "test_report.json").write_text(json.dumps(report, indent=2, default=float))
    write_md(report)
    plot(report, curves)
    print("->", RUN / "metrics" / "test_report.md")


def write_md(rep):
    names = [k for k in ("v4", "v3", "coco") if k in rep]
    L = [f"# Survivor detector, held-out test buildings ({rep['test_frames']} frames)", "",
         "| model | AP@0.5 | gate (from val) | box recall | box precision | frame TPR | frame FPR | CPU ms |",
         "|---|---|---|---|---|---|---|---|"]
    for n in names:
        r = rep[n]
        L.append(f"| {n} | {r['ap50']:.3f} | {r['val_gate']['gate']:.2f} | {r['box_recall']:.3f} | {r['box_precision']:.3f} | "
                 f"{r['frame_tpr']:.3f} | {r['frame_fpr']:.3f} | {r['cpu_ms_640x360']:.0f} |")
    L += ["", "## Box recall by condition (at each model's gate)", "", "| condition | " + " | ".join(names) + " | n |",
          "|---|" + "---|" * (len(names) + 1)]
    keys = sorted({k for n in names for k in rep[n]["breakdown"]})
    for k in keys:
        cells = [f"{rep[n]['breakdown'][k]['recall']:.2f}" if k in rep[n]["breakdown"] else "-" for n in names]
        L.append(f"| {k} | " + " | ".join(cells) + f" | {rep[names[0]]['breakdown'].get(k, {}).get('n', '-')} |")
    (RUN / "metrics" / "test_report.md").write_text("\n".join(L) + "\n", encoding="utf-8")


def plot(rep, curves):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    col = {"v4": "#2a78d6", "v3": "#eb6834", "coco": "#888888"}
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.5), gridspec_kw={"width_ratios": [1, 1.6]})
    for n, (r, p, s) in curves.items():
        ax[0].plot(r, p, color=col[n], lw=2, label=f"{n} (AP {rep[n]['ap50']:.2f})")
        g = rep[n]["val_gate"]["gate"]
        k = np.searchsorted(-s, -g)
        if 0 < k <= len(r):
            ax[0].plot(r[k - 1], p[k - 1], "o", color=col[n])
    ax[0].set_xlabel("Recall")
    ax[0].set_ylabel("Precision")
    ax[0].set_title("Test buildings: precision-recall (dot = gate)")
    ax[0].legend(frameon=False)
    names = list(curves)
    keys = [k for k in rep[names[0]]["breakdown"] if not k.startswith("model")]
    x = np.arange(len(keys))
    wbar = 0.8 / max(len(names), 1)
    for j, n in enumerate(names):
        ax[1].bar(x + j * wbar, [rep[n]["breakdown"].get(k, {}).get("recall", 0) for k in keys], wbar, color=col[n], label=n)
    ax[1].set_xticks(x + wbar * (len(names) - 1) / 2, keys, rotation=60, ha="right", fontsize=8)
    ax[1].set_ylim(0, 1)
    ax[1].set_title("Box recall at the gate, by condition")
    ax[1].legend(frameon=False)
    for a_ in ax:
        a_.spines[["top", "right"]].set_visible(False)
        a_.grid(alpha=0.25)
    fig.savefig(RUN / "plots" / "test_results.png", dpi=150, bbox_inches="tight")


if __name__ == "__main__":
    main()
