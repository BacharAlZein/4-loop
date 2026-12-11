"""PersonNet v4: survivor detector for the new design (front RGB camera), trained on the Gazebo buildings.

Same architecture and label layout as PersonNet v3 (SSDLite320-MobileNetV3, class 1 = person), so every runtime
(torchvision, ONNX/NumPy post-processing, TensorRT on the Jetson) keeps working. What changes is the data:

  * 30+ procedurally generated buildings, survivors lying / on their side / slumped / standing, 40 % partly
    buried, random textures and lighting; boxes come from the simulator, so they are exact;
  * Penn-Fudan real pedestrian photos stay in every epoch, so the detector keeps working on real people;
  * stronger augmentation for search and rescue: zoom crops (far, small survivors), dim light (gamma),
    dust / haze, blur, sensor noise and random occluders.

Recipe (CPU friendly, like v3): start from the v3 weights (or COCO), freeze the first 7 inverted-residual blocks
and the BatchNorm statistics, SGD momentum 0.9 with warm-up and cosine decay. Each epoch draws a fresh random
subset (positives, negatives, real photos), so over the epochs the model sees most of the dataset without the
CPU cost of every near-duplicate frame. The best epoch on the validation buildings is kept.

    python sim_gz/ai/train_survivor.py                  # full run (~1.5-2 h on a laptop CPU)
    python sim_gz/ai/train_survivor.py --smoke          # 20 iterations, checks the whole loop
    python sim_gz/ai/train_survivor.py --resume         # continue from outputs/person_v4/checkpoints/last.pt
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
from PIL import Image, ImageFilter
from torchvision.transforms import ColorJitter
from torchvision.transforms.functional import pil_to_tensor

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from common import OUT, ROOT, load_index, seed_everything  # noqa: E402
from det_eval import summary  # noqa: E402
from person_detector import PERSON_LABEL, build_detector  # noqa: E402

RUN = OUT / "person_v4"
V3 = OUT / "person_v3" / "checkpoints" / "best_model.pt"
FREEZE_BLOCKS, MAX_SIDE = 7, 640


# --------------------------------------------------------------------------------------------- data
def gz_records(split: str) -> tuple[list, list]:
    """(positives, negatives) of the Gazebo split. Frames whose only person is an ignored sliver are left out."""
    pos, neg = [], []
    for r in load_index(split):
        keep = [b for b, ig in zip(r["boxes"], r["ignore"]) if not ig]
        rec = {"path": r["image"], "boxes": keep, "all_boxes": r["boxes"], "ignore": r["ignore"], "domain": "sim"}
        if keep:
            pos.append(rec)
        elif not r["boxes"]:
            neg.append(rec)
    return pos, neg


def pf_records(split: str) -> list:
    p = ROOT / "data" / "pennfudan" / f"{split}.json"
    if not p.exists():
        return []
    return [{"path": r["path"], "boxes": r["boxes"], "domain": "real"} for r in json.loads(p.read_text())]


def load_image(rec):
    img = Image.open(ROOT / rec["path"]).convert("RGB")
    boxes = np.asarray(rec["boxes"], np.float32).reshape(-1, 4)
    s = min(1.0, MAX_SIDE / max(img.size))
    if s < 1.0:
        img = img.resize((round(img.width * s), round(img.height * s)))
        boxes = boxes * s
    return img, boxes, s


_jitter = ColorJitter(0.4, 0.4, 0.35, 0.03)


def zoom_crop(img, boxes, rng):
    """Random crop (55-100 % of the frame, same aspect): small far-away survivors become bigger."""
    s = rng.uniform(0.55, 1.0)
    cw, ch = img.width * s, img.height * s
    x0, y0 = rng.uniform(0, img.width - cw), rng.uniform(0, img.height - ch)
    img = img.crop((round(x0), round(y0), round(x0 + cw), round(y0 + ch)))
    if len(boxes):
        b = boxes - np.array([x0, y0, x0, y0], np.float32)
        area0 = (b[:, 2] - b[:, 0]) * (b[:, 3] - b[:, 1])
        b[:, [0, 2]] = b[:, [0, 2]].clip(0, img.width)
        b[:, [1, 3]] = b[:, [1, 3]].clip(0, img.height)
        area1 = (b[:, 2] - b[:, 0]) * (b[:, 3] - b[:, 1])
        keep = (area1 >= 0.4 * area0) & (b[:, 2] - b[:, 0] >= 4) & (b[:, 3] - b[:, 1] >= 4)
        boxes = b[keep]
    return img, boxes


def train_sample(rec, rng):
    img, boxes, _ = load_image(rec)
    if rng.random() < 0.5:
        img, boxes = zoom_crop(img, boxes, rng)
    if rng.random() < 0.5:
        img = img.transpose(Image.FLIP_LEFT_RIGHT)
        if len(boxes):
            boxes = boxes[:, [2, 1, 0, 3]].copy()
            boxes[:, [0, 2]] = img.width - boxes[:, [0, 2]]
    if rng.random() < 0.15:
        img = img.filter(ImageFilter.GaussianBlur(rng.uniform(0.6, 1.8)))
    if rng.random() < 0.8:
        img = _jitter(img)
    x = pil_to_tensor(img).float() / 255.0
    if rng.random() < 0.25:                                   # dim light
        x = x ** rng.uniform(1.2, 2.2)
    if rng.random() < 0.2:                                    # dust / smoke haze
        a = rng.uniform(0.1, 0.4)
        x = x * (1 - a) + a * rng.uniform(0.4, 0.8)
    if rng.random() < 0.3:                                    # sensor noise
        x = x + torch.randn_like(x) * rng.uniform(0.01, 0.05)
    if rng.random() < 0.3:                                    # random occluder (debris in front of the lens)
        h, w = x.shape[1:]
        oh, ow = int(h * rng.uniform(0.1, 0.35)), int(w * rng.uniform(0.1, 0.3))
        oy, ox = rng.randrange(0, h - oh), rng.randrange(0, w - ow)
        x[:, oy:oy + oh, ox:ox + ow] = rng.uniform(0.1, 0.7) + 0.05 * torch.randn(3, oh, ow)
    x = x.clamp(0, 1)
    t = {"boxes": torch.as_tensor(boxes, dtype=torch.float32).reshape(-1, 4),
         "labels": torch.full((len(boxes),), PERSON_LABEL, dtype=torch.int64)}
    return x, t


# --------------------------------------------------------------------------------------------- eval
@torch.no_grad()
def predict(model, recs, bs: int = 8) -> list[dict]:
    model.eval()
    out = []
    for i in range(0, len(recs), bs):
        chunk = recs[i:i + bs]
        loaded = [load_image(r) for r in chunk]
        for (img, _, s), o in zip(loaded, model([pil_to_tensor(im).float() / 255.0 for im, _, _ in loaded])):
            m = o["labels"] == PERSON_LABEL
            out.append({"boxes": (o["boxes"][m] / s).numpy(), "scores": o["scores"][m].numpy()})
    return out


def evaluate(model, sim_val, pf_val) -> dict:
    res = {}
    if sim_val:
        recs = [{"boxes": r["all_boxes"], "ignore": r["ignore"]} for r in sim_val]
        res["sim"] = summary(predict(model, sim_val), recs)
    if pf_val:
        res["real"] = summary(predict(model, pf_val), [{"boxes": r["boxes"]} for r in pf_val])
    return res


def set_trainable(model):
    for i, layer in enumerate(model.backbone.features[0]):
        for prm in layer.parameters():
            prm.requires_grad = i >= FREEZE_BLOCKS
    model.train()
    for m in model.modules():
        if isinstance(m, torch.nn.BatchNorm2d):
            m.eval()


# --------------------------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--epochs", type=int, default=12)
    ap.add_argument("--batch", type=int, default=8)
    ap.add_argument("--lr", type=float, default=0.003)
    ap.add_argument("--pos", type=int, default=2000, help="positive Gazebo frames per epoch")
    ap.add_argument("--neg", type=int, default=800, help="survivor-free Gazebo frames per epoch")
    ap.add_argument("--real", type=int, default=3, help="Penn-Fudan oversampling per epoch")
    ap.add_argument("--val-frames", type=int, default=600, help="validation frames scored each epoch")
    ap.add_argument("--init", choices=["v3", "coco"], default="v3" if V3.exists() else "coco")
    ap.add_argument("--threads", type=int, default=0)
    ap.add_argument("--resume", action="store_true")
    ap.add_argument("--smoke", action="store_true", help="tiny run to test the loop")
    a = ap.parse_args()
    if a.smoke:
        a.epochs, a.pos, a.neg, a.real, a.val_frames = 1, 112, 40, 0, 40
    seed_everything(0)
    rng = random.Random(0)
    if a.threads:
        torch.set_num_threads(a.threads)
    run = RUN if not a.smoke else OUT / "person_v4_smoke"
    for d in ("checkpoints", "metrics", "plots"):
        (run / d).mkdir(parents=True, exist_ok=True)

    tr_pos, tr_neg = gz_records("train")
    va_pos, va_neg = gz_records("val") if (ROOT / "data/sim_gz/index/val.json").exists() else ([], [])
    if not va_pos:  # before the validation buildings are captured, hold out the last training building
        last = max(int(Path(r["path"]).parts[-3][1:]) for r in tr_pos)
        va_pos = [r for r in tr_pos if f"/s{last}/" in r["path"]]
        va_neg = [r for r in tr_neg if f"/s{last}/" in r["path"]]
        tr_pos = [r for r in tr_pos if f"/s{last}/" not in r["path"]]
        tr_neg = [r for r in tr_neg if f"/s{last}/" not in r["path"]]
        print(f"no validation buildings yet: holding out s{last}")
    vrng = random.Random(1)
    sim_val = vrng.sample(va_pos, min(len(va_pos), int(a.val_frames * 0.7))) + \
        vrng.sample(va_neg, min(len(va_neg), a.val_frames - int(a.val_frames * 0.7)))
    pf_tr, pf_va = pf_records("train"), pf_records("val")
    print(f"pool: {len(tr_pos)} positive + {len(tr_neg)} negative Gazebo frames, {len(pf_tr)} real photos | "
          f"per epoch {a.pos} + {a.neg} + {len(pf_tr)}x{a.real} | val {len(sim_val)} sim + {len(pf_va)} real", flush=True)

    model, _ = build_detector(str(V3) if a.init == "v3" else None)
    hist = {"epoch": [], "loss": [], "val": [], "args": vars(a)}
    start, best = 1, -1.0
    epoch_len = math.ceil((min(a.pos, len(tr_pos)) + min(a.neg, len(tr_neg)) + len(pf_tr) * a.real) / a.batch)
    steps, warm = a.epochs * epoch_len, min(150, epoch_len)
    set_trainable(model)
    params = [p for p in model.parameters() if p.requires_grad]
    opt = torch.optim.SGD(params, lr=a.lr, momentum=0.9, weight_decay=4e-5)
    sched = torch.optim.lr_scheduler.LambdaLR(
        opt, lambda k: min(1.0, (k + 1) / warm) * 0.5 * (1 + math.cos(math.pi * min(k, steps) / steps)))
    if a.resume and (run / "checkpoints" / "last.pt").exists():
        ck = torch.load(run / "checkpoints" / "last.pt", map_location="cpu", weights_only=False)
        model.load_state_dict(ck["model_state_dict"])
        opt.load_state_dict(ck["opt"])
        sched.load_state_dict(ck["sched"])
        hist, best, start = ck["hist"], ck["best"], ck["epoch"] + 1
        print(f"resumed after epoch {ck['epoch']}")
    else:
        print(f"baseline ({a.init}) on validation ...", flush=True)
        hist["baseline"] = evaluate(model, sim_val, pf_va)
        print("  ", json.dumps(hist["baseline"]), flush=True)

    for ep in range(start, a.epochs + 1):
        set_trainable(model)
        erng = random.Random(100 + ep)
        train = erng.sample(tr_pos, min(a.pos, len(tr_pos))) + erng.sample(tr_neg, min(a.neg, len(tr_neg))) + pf_tr * a.real
        erng.shuffle(train)
        t0, tot, n = time.time(), 0.0, 0
        for i in range(0, len(train), a.batch):
            xs, ts = zip(*(train_sample(r, rng) for r in train[i:i + a.batch]))
            loss = sum(model(list(xs), list(ts)).values())
            opt.zero_grad()
            loss.backward()
            torch.nn.utils.clip_grad_norm_(params, 10.0)
            opt.step()
            sched.step()
            tot += loss.item()
            n += 1
            if n % 50 == 0 or (a.smoke and n % 5 == 0):
                print(f"  epoch {ep} it {n}/{epoch_len} loss {tot / n:.3f} ({time.time() - t0:.0f}s)", flush=True)
        ev = evaluate(model, sim_val, pf_va)
        sim_ap, real_ap = ev.get("sim", {}).get("ap50", float("nan")), ev.get("real", {}).get("ap50", float("nan"))
        # deployment target first, real photos second (they guard against forgetting real people)
        score = np.nansum([0.75 * sim_ap, 0.25 * (real_ap if real_ap == real_ap else sim_ap)])
        hist["epoch"].append(ep)
        hist["loss"].append(tot / max(n, 1))
        hist["val"].append(ev)
        print(f"epoch {ep}/{a.epochs} loss {tot / max(n, 1):.3f} | val sim AP50 {sim_ap:.3f} "
              f"(frame TPR {ev.get('sim', {}).get('frame_tpr', 0):.3f} FPR {ev.get('sim', {}).get('frame_fpr', 0):.3f} @0.80) "
              f"real AP50 {real_ap:.3f} | {time.time() - t0:.0f}s", flush=True)
        if score > best:
            best = score
            hist["best_epoch"] = ep
            torch.save({"model_state_dict": model.state_dict(), "epoch": ep, "val": ev, "recipe": vars(a)},
                       run / "checkpoints" / "best_model.pt")
            print("  -> new best", flush=True)
        torch.save({"model_state_dict": model.state_dict(), "opt": opt.state_dict(), "sched": sched.state_dict(),
                    "hist": hist, "best": best, "epoch": ep}, run / "checkpoints" / "last.pt")
        (run / "metrics" / "train_history.json").write_text(json.dumps(hist, indent=2))
    plot(hist, run)
    print(f"best epoch {hist.get('best_epoch')} -> {run / 'checkpoints' / 'best_model.pt'}")


def plot(hist, run):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    if not hist["epoch"]:
        return
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    ax[0].plot(hist["epoch"], hist["loss"], color="#2a78d6", lw=2)
    ax[0].set_title("Training loss")
    sim = [v.get("sim", {}).get("ap50") for v in hist["val"]]
    real = [v.get("real", {}).get("ap50") for v in hist["val"]]
    ax[1].plot(hist["epoch"], sim, color="#2a78d6", lw=2, label="Gazebo val buildings")
    ax[1].plot(hist["epoch"], real, color="#eb6834", lw=2, label="Penn-Fudan val (real photos)")
    b = hist.get("baseline", {})
    if b.get("sim"):
        ax[1].axhline(b["sim"]["ap50"], color="#2a78d6", ls=":", lw=1, label="start weights, Gazebo")
    if b.get("real"):
        ax[1].axhline(b["real"]["ap50"], color="#eb6834", ls=":", lw=1, label="start weights, real")
    ax[1].set_title("Person AP@0.5 on validation")
    for x in ax:
        x.set_xlabel("Epoch")
        x.spines[["top", "right"]].set_visible(False)
        x.grid(alpha=0.25)
    ax[1].legend(frameon=False, fontsize=8)
    fig.savefig(run / "plots" / "training_curves.png", dpi=150, bbox_inches="tight")


if __name__ == "__main__":
    main()
