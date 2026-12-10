"""Fine-tune the person (victim) detector: SSDLite320-MobileNetV3, COCO weights -> person v3.

Why: the COCO detector recognises upright, unoccluded people in photos.  Trapped survivors sit or lie against
rubble and are partly hidden, which COCO covers poorly; in the v3 sim the COCO detector missed survivors V1 and
V2 (it found V3).  Fine-tuning on survivor views from the sim, while keeping real pedestrian photos
(Penn-Fudan) in every batch, teaches the new poses without forgetting real people.  Both are measured: AP@0.5 on
held-out Penn-Fudan photos and on a held-out sim mission.

Recipe (CPU-friendly transfer learning, same idea as TerrainNet):
  * architecture and COCO label layout unchanged (class 1 = person), so every runtime keeps working;
  * early backbone layers frozen (first 7 of 14 inverted-residual blocks), BatchNorm statistics frozen
    (batch 8 is too small to re-estimate them);
  * SGD momentum 0.9, lr 0.004 with 100-iteration warm-up and cosine decay, weight decay 4e-5, 7 epochs;
  * at most 600 frames per survivor and 900 survivor-free frames (consecutive captures are near-duplicates);
  * augmentation: horizontal flip, colour jitter, sensor noise; Penn-Fudan oversampled x3 to balance domains;
  * model selection on the mean of sim-val and Penn-Fudan-val AP@0.5.

Run:  python src/train_person.py           (outputs/person_v3/)
"""

from __future__ import annotations

import json
import math
import random
import sys
import time
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import torch
from PIL import Image
from torchvision.transforms import ColorJitter
from torchvision.transforms.functional import pil_to_tensor

sys.path.insert(0, str(Path(__file__).resolve().parent))
import config  # noqa: E402
from det_metrics import average_precision, frame_level  # noqa: E402
from person_detector import PERSON_LABEL, build_detector  # noqa: E402

ROOT = config.ROOT_DIR
OUT = config.OUTPUTS_DIR / "person_v3"
EPOCHS, BATCH, LR, WD, WARMUP, FREEZE_BLOCKS, PF_OVERSAMPLE, MAX_SIDE = 7, 8, 0.004, 4e-5, 100, 7, 3, 640
POS_CAP, NEG_CAP = 600, 900  # frames per survivor / negative frames per epoch (see main)


def load_split(split: str) -> tuple[list, list]:
    sim = json.loads((config.SIM_PERSON_DIR / f"{split}.json").read_text())
    pf_file = ROOT / "data" / "pennfudan" / f"{split}.json"
    pf = json.loads(pf_file.read_text()) if pf_file.exists() else []
    for r in sim:
        r["domain"] = "sim"
    for r in pf:
        r["domain"] = "real"
    return sim, pf


def load_image(rec):
    img = Image.open(ROOT / rec["path"]).convert("RGB")
    boxes = np.asarray(rec["boxes"], np.float32).reshape(-1, 4)
    s = min(1.0, MAX_SIDE / max(img.size))
    if s < 1.0:
        img = img.resize((round(img.width * s), round(img.height * s)))
        boxes = boxes * s
    return img, boxes


_jitter = ColorJitter(0.35, 0.35, 0.3, 0.02)


def train_sample(rec):
    img, boxes = load_image(rec)
    if random.random() < 0.5:
        img = img.transpose(Image.FLIP_LEFT_RIGHT)
        if len(boxes):
            boxes = boxes[:, [2, 1, 0, 3]].copy()
            boxes[:, [0, 2]] = img.width - boxes[:, [0, 2]]
    if random.random() < 0.8:
        img = _jitter(img)
    x = pil_to_tensor(img).float() / 255.0
    if random.random() < 0.3:
        x = (x + torch.randn_like(x) * random.uniform(0.01, 0.05)).clamp(0, 1)
    t = {"boxes": torch.as_tensor(boxes).reshape(-1, 4), "labels": torch.full((len(boxes),), PERSON_LABEL, dtype=torch.int64)}
    return x, t


@torch.no_grad()
def predict(model, recs, bs: int = 8):
    model.eval()
    out = []
    for i in range(0, len(recs), bs):
        chunk = recs[i:i + bs]
        imgs = [pil_to_tensor(load_image(r)[0]).float() / 255.0 for r in chunk]
        for r, o in zip(chunk, model(imgs)):
            m = o["labels"] == PERSON_LABEL
            s = min(1.0, MAX_SIDE / max(Image.open(ROOT / r["path"]).size))
            out.append({"boxes": (o["boxes"][m] / s).numpy(), "scores": o["scores"][m].numpy()})
    return out


def evaluate(model, sim, pf) -> dict:
    res = {}
    if sim:
        p = predict(model, sim)
        res["sim_ap50"] = average_precision(p, [r["boxes"] for r in sim])["ap"]
        best = [float(x["scores"].max()) if len(x["scores"]) else 0.0 for x in p]
        res["sim_frame"] = frame_level(best, [r["kind"] == "pos" for r in sim])
    if pf:
        p = predict(model, pf)
        res["real_ap50"] = average_precision(p, [r["boxes"] for r in pf])["ap"]
    return res


def set_trainable(model):
    for i, layer in enumerate(model.backbone.features[0]):
        for prm in layer.parameters():
            prm.requires_grad = i >= FREEZE_BLOCKS
    model.train()
    for m in model.modules():  # freeze BN statistics
        if isinstance(m, torch.nn.BatchNorm2d):
            m.eval()


def main():
    random.seed(0)
    torch.manual_seed(0)
    torch.set_num_threads(max(1, torch.get_num_threads()))
    (OUT / "checkpoints").mkdir(parents=True, exist_ok=True)
    (OUT / "metrics").mkdir(parents=True, exist_ok=True)
    (OUT / "plots").mkdir(parents=True, exist_ok=True)

    sim_tr, pf_tr = load_split("train")
    sim_va, pf_va = load_split("val")
    # CPU budget: consecutive captures are near-duplicates, so cap frames per survivor (all of the rarer V2 are
    # kept) and the negatives, instead of training on every frame
    rng = random.Random(1)
    by = {}
    for r in sim_tr:
        by.setdefault(r["ids"][0] if r["kind"] == "pos" else "neg", []).append(r)
    sim_tr = []
    for k, rs in by.items():
        cap = POS_CAP if k != "neg" else NEG_CAP
        sim_tr += rs if len(rs) <= cap else rng.sample(rs, cap)
    train = sim_tr + pf_tr * PF_OVERSAMPLE
    print(f"train: {len(sim_tr)} sim frames ({sum(r['kind'] == 'pos' for r in sim_tr)} with survivors) + "
          f"{len(pf_tr)} Penn-Fudan photos x{PF_OVERSAMPLE}; val: {len(sim_va)} sim + {len(pf_va)} real", flush=True)

    model, _ = build_detector(None)
    print("COCO baseline on val ...", flush=True)
    base = evaluate(model, sim_va, pf_va)
    print("  ", json.dumps(base), flush=True)

    set_trainable(model)
    params = [p for p in model.parameters() if p.requires_grad]
    opt = torch.optim.SGD(params, lr=LR, momentum=0.9, weight_decay=WD)
    steps = EPOCHS * math.ceil(len(train) / BATCH)
    sched = torch.optim.lr_scheduler.LambdaLR(
        opt, lambda k: min(1.0, (k + 1) / WARMUP) * 0.5 * (1 + math.cos(math.pi * min(k, steps) / steps)))
    hist = {"epoch": [], "loss": [], "sim_ap50": [], "real_ap50": [], "sim_auc": [], "baseline": base}
    best, step = -1.0, 0
    for ep in range(1, EPOCHS + 1):
        set_trainable(model)
        random.shuffle(train)
        t0, tot, n = time.time(), 0.0, 0
        for i in range(0, len(train), BATCH):
            xs, ts = zip(*(train_sample(r) for r in train[i:i + BATCH]))
            loss_d = model(list(xs), list(ts))
            loss = sum(loss_d.values())
            opt.zero_grad()
            loss.backward()
            torch.nn.utils.clip_grad_norm_(params, 10.0)
            opt.step()
            sched.step()
            step += 1
            tot += loss.item()
            n += 1
            if n % 50 == 0:
                print(f"  epoch {ep} it {n} loss {tot / n:.3f} ({time.time() - t0:.0f}s)", flush=True)
        ev = evaluate(model, sim_va, pf_va)
        score = np.nanmean([ev.get("sim_ap50", np.nan), ev.get("real_ap50", np.nan)])
        hist["epoch"].append(ep)
        hist["loss"].append(tot / max(n, 1))
        hist["sim_ap50"].append(ev.get("sim_ap50"))
        hist["real_ap50"].append(ev.get("real_ap50"))
        hist["sim_auc"].append(ev.get("sim_frame", {}).get("auc"))
        print(f"epoch {ep}/{EPOCHS} loss {tot / max(n, 1):.3f} | val sim AP50 {ev.get('sim_ap50', 0):.3f} "
              f"real AP50 {ev.get('real_ap50', 0):.3f} | {time.time() - t0:.0f}s", flush=True)
        if score > best:
            best = score
            hist["best_epoch"] = ep
            torch.save({"model_state_dict": model.state_dict(), "epoch": ep, "val": ev,
                        "recipe": {"epochs": EPOCHS, "batch": BATCH, "lr": LR, "freeze_blocks": FREEZE_BLOCKS}},
                       OUT / "checkpoints" / "best_model.pt")
            print("  -> new best", flush=True)
    (OUT / "metrics" / "train_history.json").write_text(json.dumps(hist, indent=2))
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    ax[0].plot(hist["epoch"], hist["loss"], color="#2a78d6", lw=2)
    ax[0].set_title("Training loss (SSD: localisation + classification)")
    ax[1].plot(hist["epoch"], hist["sim_ap50"], color="#2a78d6", lw=2, label="sim val (held-out mission)")
    ax[1].plot(hist["epoch"], hist["real_ap50"], color="#eb6834", lw=2, label="Penn-Fudan val (real photos)")
    ax[1].axhline(base.get("sim_ap50", 0), color="#2a78d6", ls=":", lw=1, label="COCO model, sim")
    ax[1].axhline(base.get("real_ap50", 0), color="#eb6834", ls=":", lw=1, label="COCO model, real")
    ax[1].set_title("Person AP@0.5 on validation")
    for a in ax:
        a.set_xlabel("Epoch")
        a.spines[["top", "right"]].set_visible(False)
        a.grid(alpha=0.25)
    ax[1].legend(frameon=False, fontsize=8)
    fig.savefig(OUT / "plots" / "training_curves.png", dpi=150, bbox_inches="tight")
    print(f"best epoch {hist.get('best_epoch')} -> {OUT / 'checkpoints' / 'best_model.pt'}")


if __name__ == "__main__":
    main()
