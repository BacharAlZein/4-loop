"""TravNet: traversability from the two Airy LiDARs (BEV U-Net), trained, tested and exported.

For every 10 cm cell within 4 m of the robot it predicts FREE / CROUCH / BLOCKED / DROP, the input the search
planner needs to decide where it can drive, where it must crouch (low beam), and what it must avoid or fly
over (debris, walls, the hole in the slab, the open floor edge).

Safety is measured directly, not only IoU:
    unsafe rate   true BLOCKED/DROP cells predicted FREE/CROUCH, or true CROUCH predicted FREE
                  (the robot would drive into or off something). Must be as close to 0 as possible.
    false hazard  true FREE cells predicted BLOCKED/DROP (costs detours, not safety).
Both are reported near the robot (< 2 m, where it acts) and at 2-4 m, and compared with a hand-written
height-band rule on the same input (trav_data.rule_baseline).

    python sim_gz/ai/train_trav.py                 # train (~30-60 min CPU), test, export ONNX
    python sim_gz/ai/train_trav.py --smoke         # quick check of the whole loop
    python sim_gz/ai/train_trav.py --eval-only     # re-test the saved model
Outputs: outputs/trav_v1/{checkpoints,metrics,plots,onnx}
"""

from __future__ import annotations

import argparse
import json
import math
import random
import sys
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import OUT, load_index, seed_everything  # noqa: E402
from geometry import BLOCKED, CLASSES, CROUCH, DROP, FREE, IGNORE  # noqa: E402
from trav_data import C_IN, C_OUT, N, RANGE, TravDataset, rule_baseline  # noqa: E402

RUN = OUT / "trav_v1"


# ---------------------------------------------------------------------------------------------- model
def block(i, o):
    return nn.Sequential(nn.Conv2d(i, o, 3, padding=1, bias=False), nn.BatchNorm2d(o), nn.ReLU(inplace=True),
                         nn.Conv2d(o, o, 3, padding=1, bias=False), nn.BatchNorm2d(o), nn.ReLU(inplace=True))


class TravNet(nn.Module):
    """Small U-Net, 80x80 BEV in, 4 classes out (~1 M parameters, a few ms on a Jetson)."""

    def __init__(self, c_in=C_IN, c_out=C_OUT, w=32):
        super().__init__()
        self.e1, self.e2, self.e3, self.b = block(c_in, w), block(w, 2 * w), block(2 * w, 4 * w), block(4 * w, 4 * w)
        self.d3, self.d2, self.d1 = block(8 * w, 4 * w), block(6 * w, 2 * w), block(3 * w, w)
        self.head = nn.Conv2d(w, c_out, 1)

    def forward(self, x):
        e1 = self.e1(x)
        e2 = self.e2(F.max_pool2d(e1, 2))
        e3 = self.e3(F.max_pool2d(e2, 2))
        b = self.b(F.max_pool2d(e3, 2))
        d3 = self.d3(torch.cat([F.interpolate(b, scale_factor=2.0, mode="nearest"), e3], 1))
        d2 = self.d2(torch.cat([F.interpolate(d3, scale_factor=2.0, mode="nearest"), e2], 1))
        d1 = self.d1(torch.cat([F.interpolate(d2, scale_factor=2.0, mode="nearest"), e1], 1))
        return self.head(d1)


# -------------------------------------------------------------------------------------------- metrics
class Scorer:
    """Confusion matrices over observed cells, overall and by distance from the robot."""

    RINGS = {"<2 m": RANGE < 2.0, "2-4 m": (RANGE >= 2.0) & (RANGE < 4.0)}

    def __init__(self):
        self.cm = {k: np.zeros((4, 4), np.int64) for k in ("all", *self.RINGS)}
        self.tol = {k: [0, 0] for k in self.cm}      # hazard cells with no predicted hazard within 10 cm, hazard cells

    def add(self, pred: np.ndarray, Y: np.ndarray):
        ph = np.pad(np.isin(pred, (BLOCKED, DROP)), 1)
        near = np.max([ph[a:a + N, b:b + N] for a in range(3) for b in range(3)], 0)
        th = np.isin(Y, (BLOCKED, DROP))
        for k, m in (("all", np.ones((N, N), bool)), *self.RINGS.items()):
            ok = (Y != IGNORE) & m
            self.cm[k] += np.bincount(Y[ok].astype(int) * 4 + pred[ok].astype(int), minlength=16).reshape(4, 4)
            self.tol[k][0] += int((th & m & ~near).sum())
            self.tol[k][1] += int((th & m).sum())

    def report(self) -> dict:
        out = {}
        for k, cm in self.cm.items():
            tp = np.diag(cm)
            iou = tp / np.maximum(cm.sum(0) + cm.sum(1) - tp, 1)
            hazard = cm[[BLOCKED, DROP]].sum()
            unsafe = cm[[BLOCKED, DROP]][:, [FREE, CROUCH]].sum() + cm[CROUCH, FREE]
            out[k] = {"iou": dict(zip(CLASSES, iou.round(4).tolist())), "miou": float(iou.mean()),
                      "accuracy": float(tp.sum() / max(cm.sum(), 1)),
                      "unsafe_rate": float(unsafe / max(hazard + cm[CROUCH].sum(), 1)),
                      "missed_hazard_10cm": float(self.tol[k][0] / max(self.tol[k][1], 1)),
                      "false_hazard_rate": float(cm[FREE, [BLOCKED, DROP]].sum() / max(cm[FREE].sum(), 1)),
                      "recall": dict(zip(CLASSES, (tp / np.maximum(cm.sum(1), 1)).round(4).tolist())),
                      "cells": int(cm.sum()), "confusion": cm.tolist()}
        return out


def collate(batch):
    X = torch.from_numpy(np.stack([b[0] for b in batch]))
    Y = torch.from_numpy(np.stack([b[1] for b in batch]))
    return X, Y


@torch.no_grad()
def run_eval(model, ds, bs=32, baseline=False, limit_plot=None):
    model.eval()
    sm, sb = Scorer(), Scorer() if baseline else None
    loader = torch.utils.data.DataLoader(ds, batch_size=bs, shuffle=False, num_workers=2, collate_fn=collate)
    examples = []
    for X, Y in loader:
        P = model(X).argmax(1).numpy()
        Yn, Xn = Y.numpy(), X.numpy()
        for k in range(len(P)):
            sm.add(P[k], Yn[k])
            if sb:
                sb.add(rule_baseline(Xn[k]), Yn[k])
            if limit_plot and len(examples) < limit_plot and random.random() < 0.05:
                examples.append((Xn[k], Yn[k], P[k]))
    return sm.report(), (sb.report() if sb else None), examples


# ----------------------------------------------------------------------------------------------- main
def splits(smoke: bool):
    tr = load_index("train")
    try:
        va, te = load_index("val"), load_index("test")
    except FileNotFoundError:
        last = max(r["seed"] for r in tr)
        print(f"no val/test buildings yet: using s{last} for both (smoke / early check only)")
        va = te = [r for r in tr if r["seed"] == last]
        tr = [r for r in tr if r["seed"] != last]
    if smoke:
        rng = random.Random(0)
        tr, va, te = rng.sample(tr, 96), rng.sample(va, 48), rng.sample(te, 48)
    return tr, va, te


def class_weights(ds, n=300):
    cnt = np.zeros(4)
    for k in random.Random(0).sample(range(len(ds)), min(n, len(ds))):
        y = ds[k][1]
        cnt += np.bincount(y[y != IGNORE], minlength=4)
    w = (cnt / cnt.sum() + 1e-4) ** -0.5
    w = w / w.mean()
    w[[BLOCKED, DROP]] *= 1.5       # missing a hazard is worse than a detour
    return torch.tensor(w, dtype=torch.float32), cnt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--epochs", type=int, default=20)
    ap.add_argument("--batch", type=int, default=32)
    ap.add_argument("--lr", type=float, default=2e-3)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--smoke", action="store_true")
    ap.add_argument("--eval-only", action="store_true")
    a = ap.parse_args()
    if a.smoke:
        a.epochs = 2
    seed_everything(0)
    run = RUN if not a.smoke else OUT / "trav_v1_smoke"
    for d in ("checkpoints", "metrics", "plots", "onnx"):
        (run / d).mkdir(parents=True, exist_ok=True)
    tr, va, te = splits(a.smoke)
    ds_tr, ds_va, ds_te = TravDataset(tr, True), TravDataset(va, False), TravDataset(te, False)
    print(f"train {len(tr)} | val {len(va)} | test {len(te)} scans")
    model = TravNet()
    print(f"TravNet: {sum(p.numel() for p in model.parameters()) / 1e6:.2f} M parameters")

    if not a.eval_only:
        w, cnt = class_weights(ds_tr, 60 if a.smoke else 300)
        print("label shares (observed cells):", dict(zip(CLASSES, (cnt / cnt.sum()).round(4).tolist())), "weights:", w.numpy().round(2))
        loader = torch.utils.data.DataLoader(ds_tr, batch_size=a.batch, shuffle=True, num_workers=a.workers,
                                             collate_fn=collate, persistent_workers=a.workers > 0, drop_last=True)
        opt = torch.optim.AdamW(model.parameters(), lr=a.lr, weight_decay=1e-4)
        steps = a.epochs * len(loader)
        sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=a.lr, total_steps=max(steps, 1), pct_start=0.1)
        hist, best = {"epoch": [], "loss": [], "val": []}, -1e9
        for ep in range(1, a.epochs + 1):
            model.train()
            t0, tot, n = time.time(), 0.0, 0
            for X, Y in loader:
                loss = F.cross_entropy(model(X), Y, weight=w, ignore_index=IGNORE)
                opt.zero_grad()
                loss.backward()
                opt.step()
                sched.step()
                tot, n = tot + loss.item(), n + 1
            rep, _, _ = run_eval(model, ds_va)
            v = rep["all"]
            score = v["miou"] - 2.0 * rep["<2 m"]["unsafe_rate"]
            hist["epoch"].append(ep)
            hist["loss"].append(tot / max(n, 1))
            hist["val"].append(rep)
            print(f"epoch {ep}/{a.epochs} loss {tot / max(n, 1):.3f} | val mIoU {v['miou']:.3f} "
                  f"unsafe <2 m {rep['<2 m']['unsafe_rate']:.4f} all {v['unsafe_rate']:.4f} missed hazard (10 cm) {v['missed_hazard_10cm']:.4f} "
                  f"false hazard {v['false_hazard_rate']:.3f} | {time.time() - t0:.0f}s", flush=True)
            if score > best:
                best = score
                hist["best_epoch"] = ep
                torch.save({"model_state_dict": model.state_dict(), "epoch": ep, "val": rep}, run / "checkpoints" / "best_model.pt")
            (run / "metrics" / "train_history.json").write_text(json.dumps(hist, indent=1))

    ck = torch.load(run / "checkpoints" / "best_model.pt", map_location="cpu", weights_only=False)
    model.load_state_dict(ck["model_state_dict"])
    rep, base, ex = run_eval(model, ds_te, baseline=True, limit_plot=6)
    result = {"epoch": ck["epoch"], "travnet": rep, "rule_baseline": base}
    (run / "metrics" / "test_report.json").write_text(json.dumps(result, indent=1))
    lines = ["| model | range | mIoU | unsafe rate | missed hazard (10 cm tol.) | false hazard | recall free/crouch/blocked/drop |",
             "|---|---|---|---|---|---|---|"]
    for name, r in (("TravNet", rep), ("rule", base)):
        for k in ("<2 m", "2-4 m", "all"):
            x = r[k]
            lines.append(f"| {name} | {k} | {x['miou']:.3f} | {x['unsafe_rate']:.4f} | {x['missed_hazard_10cm']:.4f} | {x['false_hazard_rate']:.3f} | "
                         + " / ".join(f"{x['recall'][c]:.2f}" for c in CLASSES) + " |")
    (run / "metrics" / "test_report.md").write_text("# TravNet on the test buildings\n\n" + "\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    plot_examples(ex, run / "plots" / "test_examples.png")
    export(model, run / "onnx")


def plot_examples(ex, path):
    if not ex:
        return
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap

    cmap = ListedColormap(["#e9efe6", "#f2c14e", "#555555", "#d1495b", "#ffffff"])
    fig, ax = plt.subplots(len(ex), 4, figsize=(12, 3 * len(ex)), squeeze=False)
    for r, (X, Y, P) in enumerate(ex):
        ax[r, 0].imshow((X[2] + X[3] + X[4]).T, origin="lower", cmap="magma")
        ax[r, 1].imshow(np.where(Y == IGNORE, 4, Y).T, origin="lower", cmap=cmap, vmin=0, vmax=4)
        ax[r, 2].imshow(P.T, origin="lower", cmap=cmap, vmin=0, vmax=4)
        ax[r, 3].imshow(rule_baseline(X).T, origin="lower", cmap=cmap, vmin=0, vmax=4)
        for c, t in enumerate(("LiDAR returns 5-55 cm", "ground truth", "TravNet", "height rule")):
            ax[r, c].set_title(t, fontsize=9)
            ax[r, c].set_xticks([])
            ax[r, c].set_yticks([])
    fig.suptitle("free (light) / crouch (yellow) / blocked (grey) / drop (red) / unobserved (white); robot at centre, facing up")
    fig.savefig(path, dpi=90, bbox_inches="tight")


def export(model, out: Path):
    model.eval()
    x = torch.rand(1, C_IN, N, N)
    path = out / "travnet.onnx"
    torch.onnx.export(model, (x,), str(path), input_names=["bev"], output_names=["logits"], opset_version=17, dynamo=False)
    try:
        import onnxruntime as ort

        s = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
        d = float(np.abs(s.run(None, {"bev": x.numpy()})[0] - model(x).detach().numpy()).max())
        print(f"exported {path} (max |diff| vs PyTorch {d:.1e})")
    except ImportError:
        print(f"exported {path}")
    (out / "travnet.json").write_text(json.dumps({
        "input": "bev [1,12,80,80] float32 (sim_gz/ai/trav_data.py: bev_features), robot at the grid centre, row = +x forward, column = +y left, 0.1 m cells",
        "output": "logits [1,4,80,80]: free, crouch, blocked, drop",
        "tensorrt": "trtexec --onnx=travnet.onnx --fp16 --saveEngine=travnet_fp16.engine"}, indent=2))


if __name__ == "__main__":
    main()
