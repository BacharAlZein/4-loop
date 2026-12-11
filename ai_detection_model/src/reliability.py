"""Reliability test suite for the two camera networks (FYP2 final evaluation).

Everything is measured on data the models never trained on:
  real  : Places365 test split (270 photos, v2 protocol) | Penn-Fudan test split (40 photos, 95+ people)
  sim   : the held-out mission of the v3 sim (episode ep07: unseen run, unseen domain randomisation)

Sections (all written to outputs/reliability/):
  1. TerrainNet v1 / v2 / v3: accuracy, ROC-AUC, F1, calibration (ECE), 85 % gate operating point, per domain.
  2. Robustness: 7 camera corruptions x 3 severities (sensor noise, defocus blur, low light, glare, smoke haze,
     lens occlusion, JPEG) -> accuracy and false-trigger rate at the gate (ImageNet-C style protocol).
  3. Temporal stability over the held-out mission: decision flips per minute and false latches, raw per-frame
     decision vs the FYP2 temporal gate (EMA 0.35, 4 frames, hysteresis 0.10).
  4. Person detector, COCO vs fine-tuned v3: AP@0.5 (real, sim), recall / precision at the 80 % gate, frame-level
     ROC-AUC and false alarms, per-survivor recall; robustness on sim frames.
  5. Deployment parity: ONNX FP32 vs INT8 agreement and CPU latency for both networks.

Run:  python src/reliability.py             (~15-25 min on a laptop CPU)
      python src/reliability.py --quick     (smaller subsets, for a smoke test)
"""

from __future__ import annotations

import argparse
import io
import json
import sys
import time
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import torch
from PIL import Image, ImageDraw, ImageEnhance, ImageFilter

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import config  # noqa: E402
from calibrate import ece_score  # noqa: E402
from dataset import eval_transform  # noqa: E402
from det_metrics import average_precision, frame_level, recall_at  # noqa: E402
from evaluate import load_model  # noqa: E402

ROOT = config.ROOT_DIR
OUT = ROOT / "outputs" / "reliability"
GATE_T, GATE_P = 0.85, 0.80
PAL = {"v1": "#9aa4b1", "v2": "#eb6834", "v3": "#2a78d6", "coco": "#eb6834", "person_v3": "#2a78d6"}


# ----------------------------------------------------------------------------------------------- data
def terrain_items(domain: str) -> list[tuple[Path, int]]:
    base = (ROOT / "data" / "processed_v2" / "test") if domain == "real" else (config.SIM_TERRAIN_DIR / "test")
    return [(p, i) for i, c in enumerate(config.CLASS_NAMES) for p in sorted((base / c).glob("*.jpg"))]


def person_recs(domain: str) -> list[dict]:
    f = (ROOT / "data" / "pennfudan" / "test.json") if domain == "real" else (config.SIM_PERSON_DIR / "test.json")
    return json.loads(f.read_text()) if f.exists() else []


# ----------------------------------------------------------------------------------------------- corruptions
def _noise(img, s):
    a = np.asarray(img, np.float32) / 255 + np.random.default_rng(0).normal(0, s, (img.height, img.width, 3))
    return Image.fromarray((np.clip(a, 0, 1) * 255).astype(np.uint8))


def _haze(img, a):
    return Image.blend(img, Image.new("RGB", img.size, (190, 188, 182)), a)


def _occlude(img, frac):
    im = img.copy()
    w, h = im.size
    s = int((frac * w * h) ** 0.5)
    rng = np.random.default_rng(1)
    x, y = int(rng.uniform(0, w - s)), int(rng.uniform(0, h - s))
    ImageDraw.Draw(im).ellipse([x, y, x + s, y + s], fill=(25, 22, 20))
    return im


def _jpeg(img, q):
    b = io.BytesIO()
    img.save(b, "JPEG", quality=q)
    return Image.open(io.BytesIO(b.getvalue())).convert("RGB")


CORRUPTIONS = {
    "sensor noise": (lambda im, s: _noise(im, s), [0.04, 0.08, 0.15]),
    "defocus blur": (lambda im, s: im.filter(ImageFilter.GaussianBlur(s)), [1.0, 2.0, 4.0]),
    "low light": (lambda im, s: ImageEnhance.Brightness(im).enhance(s), [0.5, 0.3, 0.15]),
    "glare": (lambda im, s: ImageEnhance.Brightness(im).enhance(s), [1.5, 2.0, 2.6]),
    "smoke haze": (lambda im, s: _haze(im, s), [0.3, 0.5, 0.7]),
    "lens occlusion": (lambda im, s: _occlude(im, s), [0.08, 0.18, 0.32]),
    "jpeg": (lambda im, s: _jpeg(im, s), [30, 15, 8]),
}


# ----------------------------------------------------------------------------------------------- terrain
def terrain_models() -> dict:
    out = {}
    for v, ck, cal in (("v1", ROOT / "outputs" / "checkpoints" / "best_model.pt", None),
                       ("v2", ROOT / "outputs" / "terrain_v2" / "checkpoints" / "best_model.pt",
                        ROOT / "outputs" / "terrain_v2" / "metrics" / "calibration.json"),
                       ("v3", ROOT / "outputs" / "terrain_v3" / "checkpoints" / "best_model.pt",
                        ROOT / "outputs" / "terrain_v3" / "metrics" / "calibration.json")):
        if ck.exists():
            T = json.loads(cal.read_text())["temperature"] if cal and cal.exists() else 1.0
            out[v] = (load_model(ck, torch.device("cpu")), float(T))
    return out


@torch.no_grad()
def p_imp(model, T, images: list[Image.Image], bs: int = 64) -> np.ndarray:
    ps = []
    for i in range(0, len(images), bs):
        x = torch.stack([eval_transform(im) for im in images[i:i + bs]])
        ps.append(torch.softmax(model(x) / T, 1)[:, 1].numpy())
    return np.concatenate(ps) if ps else np.zeros(0)


def terrain_metrics(p: np.ndarray, y: np.ndarray) -> dict:
    from sklearn.metrics import f1_score, roc_auc_score
    pred = (p >= 0.5).astype(int)
    ece = ece_score(p, y)
    ece = ece[0] if isinstance(ece, tuple) else ece
    return {"n": int(len(y)), "accuracy": float((pred == y).mean()),
            "auc": float(roc_auc_score(y, p)) if len(set(y)) > 1 else None,
            "f1_driveable": float(f1_score(y, pred, pos_label=0)), "f1_impassable": float(f1_score(y, pred, pos_label=1)),
            "ece": float(ece),
            "gate_caught": float((p[y == 1] >= GATE_T).mean()) if (y == 1).any() else None,
            "gate_false_trigger": float((p[y == 0] >= GATE_T).mean()) if (y == 0).any() else None}


def section_terrain(models, quick):
    res, cache = {}, {}
    for dom in ("real", "sim"):
        items = terrain_items(dom)
        if quick:
            items = items[::4]
        if not items:
            continue
        imgs = [Image.open(p).convert("RGB") for p, _ in items]
        y = np.array([c for _, c in items])
        cache[dom] = (imgs, y, items)
        for v, (m, T) in models.items():
            res.setdefault(v, {})[dom] = terrain_metrics(p_imp(m, T, imgs), y)
            print(f"  terrain {v} {dom}: {json.dumps({k: round(x, 3) if isinstance(x, float) else x for k, x in res[v][dom].items()})}",
                  flush=True)
    return res, cache


def section_terrain_robustness(models, cache, quick):
    res = {}
    for dom, (imgs, y, _) in cache.items():
        sub = list(range(0, len(imgs), 3 if not quick else 8))
        base = [imgs[i] for i in sub]
        ys = y[sub]
        for v in [k for k in ("v2", "v3") if k in models]:
            m, T = models[v]
            for name, (fn, levels) in CORRUPTIONS.items():
                for lvl_i, lvl in enumerate(levels):
                    p = p_imp(m, T, [fn(im, lvl) for im in base])
                    res.setdefault(v, {}).setdefault(dom, {}).setdefault(name, []).append(
                        {"severity": lvl_i + 1, "param": lvl, "accuracy": float(((p >= 0.5) == ys).mean()),
                         "false_trigger": float((p[ys == 0] >= GATE_T).mean()) if (ys == 0).any() else None,
                         "caught": float((p[ys == 1] >= GATE_T).mean()) if (ys == 1).any() else None})
            print(f"  robustness {v} {dom} done", flush=True)
    return res


def gate_sequence(ps, alpha=0.35, n_confirm=4, hyst=0.10, gate=GATE_T):
    ema, n, latched, out = None, 0, False, []
    for p in ps:
        ema = p if ema is None else alpha * p + (1 - alpha) * ema
        if not latched:
            n = n + 1 if ema >= gate else 0
            latched = n >= n_confirm
        elif ema < gate - hyst:
            latched, n = False, 0
        out.append(latched)
    return np.array(out)


def section_temporal(models):
    raw = ROOT / "data" / "sim_v3" / "raw"
    eps = sorted(d.name for d in raw.iterdir() if (d / "labels.jsonl").exists()) if raw.exists() else []
    if not eps:
        return {}
    ep = eps[-1]
    rows = [json.loads(l) for l in open(raw / ep / "labels.jsonl", encoding="utf-8")]
    rows = [r for r in rows if r["view"]["k"] == 0 and r.get("terrain")]
    rows.sort(key=lambda r: r["idx"])
    imgs = [Image.open(raw / ep / r["file"]).convert("RGB") for r in rows]
    t = np.array([r["t"] for r in rows])
    lab = np.array([r["terrain"]["label"] for r in rows])
    res = {"episode": ep, "frames": len(rows), "sim_seconds": float(t[-1] - t[0])}
    traces = {}
    for v in [k for k in ("v2", "v3") if k in models]:
        m, T = models[v]
        p = p_imp(m, T, imgs)
        rawd = p >= GATE_T
        gated = gate_sequence(p)
        minutes = max((t[-1] - t[0]) / 60, 1e-6)
        drv = lab == 0
        res[v] = {"raw_flips_per_min": float(np.sum(rawd[1:] != rawd[:-1]) / minutes),
                  "gated_flips_per_min": float(np.sum(gated[1:] != gated[:-1]) / minutes),
                  "raw_false_trigger_frames": float(rawd[drv].mean()) if drv.any() else None,
                  "gated_false_trigger_frames": float(gated[drv].mean()) if drv.any() else None,
                  "raw_caught_frames": float(rawd[lab == 1].mean()) if (lab == 1).any() else None,
                  "gated_caught_frames": float(gated[lab == 1].mean()) if (lab == 1).any() else None}
        traces[v] = p
    # trace plot
    fig, ax = plt.subplots(figsize=(12, 3.6))
    for v, p in traces.items():
        ax.plot(t, p, lw=1.2, color=PAL[v], label=f"TerrainNet {v}")
    ax.fill_between(t, 0, 1, where=lab == 1, color="#e3562a", alpha=0.10, step="mid", label="LiDAR label: impassable")
    ax.axhline(GATE_T, color="#52514e", ls="--", lw=1)
    ax.set_ylim(0, 1)
    ax.set_xlabel("sim time in the held-out mission [s]")
    ax.set_ylabel("P(impassable)")
    ax.legend(frameon=False, ncol=3, fontsize=8, loc="upper left")
    ax.spines[["top", "right"]].set_visible(False)
    fig.savefig(OUT / "temporal_trace.png", dpi=150, bbox_inches="tight")
    plt.close(fig)
    return res


# ----------------------------------------------------------------------------------------------- person
def person_models() -> dict:
    from person_detector import build_detector, latest_person_weights
    out = {"coco": build_detector(None)[0]}
    w = latest_person_weights()
    if w:
        out["person_v3"] = build_detector(w)[0]
    return out


@torch.no_grad()
def detect(model, images: list[Image.Image], bs=8):
    from torchvision.transforms.functional import pil_to_tensor
    out = []
    for i in range(0, len(images), bs):
        for o in model([pil_to_tensor(im).float() / 255.0 for im in images[i:i + bs]]):
            m = o["labels"] == 1
            out.append({"boxes": o["boxes"][m].numpy(), "scores": o["scores"][m].numpy()})
    return out


def section_person(models, quick):
    res, cache = {}, {}
    for dom in ("real", "sim"):
        recs = person_recs(dom)
        if quick:
            recs = recs[::4]
        if not recs:
            continue
        imgs = [Image.open(ROOT / r["path"]).convert("RGB") for r in recs]
        gts = [r["boxes"] for r in recs]
        cache[dom] = (imgs, recs)
        for name, m in models.items():
            preds = detect(m, imgs)
            best = [float(p["scores"].max()) if len(p["scores"]) else 0.0 for p in preds]
            d = {"ap50": average_precision(preds, gts)["ap"], **{f"gate_{k}": v for k, v in recall_at(preds, gts, GATE_P).items()}}
            if dom == "sim":
                d["frame"] = frame_level(best, [r["kind"] == "pos" for r in recs], GATE_P)
                per = {}
                for sid in ("V1", "V2", "V3"):
                    idx = [i for i, r in enumerate(recs) if sid in r.get("ids", [])]
                    if idx:
                        per[sid] = {"frames": len(idx), "frame_tpr_at_gate": float(np.mean([best[i] >= GATE_P for i in idx]))}
                d["per_survivor"] = per
            res.setdefault(name, {})[dom] = d
            print(f"  person {name} {dom}: AP50 {d['ap50']:.3f}  gate recall {d['gate_recall']:.3f} "
                  f"precision {d['gate_precision']:.3f}", flush=True)
    return res, cache


def section_person_robustness(models, cache, quick):
    if "sim" not in cache:
        return {}
    imgs, recs = cache["sim"]
    sub = list(range(0, len(imgs), 4 if not quick else 10))
    base = [imgs[i] for i in sub]
    pos = [recs[i]["kind"] == "pos" for i in sub]
    res = {}
    for name, m in models.items():
        for cname, (fn, levels) in CORRUPTIONS.items():
            for li, lvl in enumerate(levels):
                preds = detect(m, [fn(im, lvl) for im in base])
                best = [float(p["scores"].max()) if len(p["scores"]) else 0.0 for p in preds]
                fl = frame_level(best, pos, GATE_P)
                res.setdefault(name, {}).setdefault(cname, []).append(
                    {"severity": li + 1, "param": lvl, "tpr_at_gate": fl["tpr_at_gate"], "fpr_at_gate": fl["fpr_at_gate"]})
        print(f"  person robustness {name} done", flush=True)
    return res


# ----------------------------------------------------------------------------------------------- deployment parity
def section_deploy(term_cache, pers_cache):
    import onnxruntime as ort
    from morphobot.perception.person_net import OnnxPersonDetector
    from morphobot.perception.terrain_net import TerrainNet
    res = {}
    so = ort.SessionOptions()
    so.intra_op_num_threads = 4
    for v in ("v3", "v2"):
        d = ROOT / "outputs" / f"terrain_{v}" / "onnx"
        if (d / "terrain_model.onnx").exists():
            break
    fp, i8 = d / "terrain_model.onnx", d / "terrain_model_int8.onnx"
    if fp.exists():
        nets = {"fp32": TerrainNet(fp)}
        if i8.exists():
            nets["int8"] = TerrainNet(i8)
        r = {"model": f"terrain_{v}"}
        for dom, (imgs, y, _) in term_cache.items():
            ps = {k: np.array([n(im) for im in imgs]) for k, n in nets.items()}
            r[dom] = {k: {"accuracy": float(((p >= 0.5) == y).mean()),
                          "gate_false_trigger": float((p[y == 0] >= GATE_T).mean())} for k, p in ps.items()}
            if "int8" in ps:
                r[dom]["max_abs_dp"] = float(np.abs(ps["int8"] - ps["fp32"]).max())
                r[dom]["decision_agreement"] = float(((ps["int8"] >= 0.5) == (ps["fp32"] >= 0.5)).mean())
        x = imgs[0]
        for k, n in nets.items():
            for _ in range(5):
                n(x)
            ts = []
            for _ in range(40):
                t0 = time.perf_counter()
                n(x)
                ts.append((time.perf_counter() - t0) * 1e3)
            r.setdefault("latency_ms", {})[k] = float(np.median(ts))
        res["terrain"] = r
    try:
        dets = {"fp32": OnnxPersonDetector(int8=False)}
        try:
            dets["int8"] = OnnxPersonDetector(int8=True)
        except Exception:
            pass
        r = {"model": dets["fp32"].name}
        if "sim" in pers_cache:
            imgs, recs = pers_cache["sim"]
            imgs = imgs[::3]
            recs = recs[::3]
            for k, dt in dets.items():
                best = [dt(im)["p_person"] for im in imgs]
                r[k] = frame_level(best, [x["kind"] == "pos" for x in recs], GATE_P)
        im = Image.new("RGB", (448, 252), (120, 120, 120))
        for k, dt in dets.items():
            for _ in range(3):
                dt(im)
            ts = []
            for _ in range(20):
                t0 = time.perf_counter()
                dt(im)
                ts.append((time.perf_counter() - t0) * 1e3)
            r.setdefault("latency_ms", {})[k] = float(np.median(ts))
        res["person"] = r
    except FileNotFoundError:
        pass
    return res


# ----------------------------------------------------------------------------------------------- plots
def plots(res):
    t = res.get("terrain", {})
    if t:
        fig, axes = plt.subplots(1, 3, figsize=(13, 3.8))
        for ax, (key, title) in zip(axes, (("accuracy", "Accuracy"), ("gate_false_trigger", "False triggers at 85 % gate"),
                                           ("ece", "Calibration error (ECE)"))):
            doms = ["real", "sim"]
            vs = [v for v in ("v1", "v2", "v3") if v in t]
            w = 0.8 / len(vs)
            for j, v in enumerate(vs):
                vals = [t[v].get(d, {}).get(key, np.nan) for d in doms]
                bars = ax.bar(np.arange(2) + (j - (len(vs) - 1) / 2) * w, vals, w * 0.92, color=PAL[v], label=f"TerrainNet {v}")
                for b, val in zip(bars, vals):
                    if np.isfinite(val):
                        ax.text(b.get_x() + b.get_width() / 2, val + 0.01, f"{val:.2f}", ha="center", fontsize=7)
            ax.set_xticks(range(2), ["real photos", "sim (held-out mission)"])
            ax.set_title(title)
            ax.spines[["top", "right"]].set_visible(False)
        h, l = axes[0].get_legend_handles_labels()
        fig.legend(h, l, loc="lower center", ncol=3, frameon=False, fontsize=9, bbox_to_anchor=(0.5, -0.06))
        for ax in axes:
            ax.set_ylim(0, ax.get_ylim()[1] * 1.08)
        fig.savefig(OUT / "terrain_versions.png", dpi=150, bbox_inches="tight")
        plt.close(fig)
    rob = res.get("terrain_robustness", {})
    if rob:
        names = list(CORRUPTIONS)
        fig, axes = plt.subplots(2, len(names), figsize=(2.3 * len(names), 5), sharey="row")
        for col, cname in enumerate(names):
            for row, dom in enumerate(("real", "sim")):
                ax = axes[row, col]
                for v, vr in rob.items():
                    pts = vr.get(dom, {}).get(cname)
                    if pts:
                        ax.plot([0] + [p["severity"] for p in pts],
                                [res["terrain"][v][dom]["accuracy"]] + [p["accuracy"] for p in pts],
                                marker="o", ms=3, color=PAL[v], label=v)
                ax.set_ylim(0.3, 1.0)
                ax.set_xticks([0, 1, 2, 3])
                if row == 0:
                    ax.set_title(cname, fontsize=9)
                if col == 0:
                    ax.set_ylabel(f"{dom}: accuracy")
                ax.spines[["top", "right"]].set_visible(False)
        axes[0, 0].legend(frameon=False, fontsize=7)
        fig.supxlabel("corruption severity (0 = clean)")
        fig.savefig(OUT / "terrain_robustness.png", dpi=150, bbox_inches="tight")
        plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--skip", default="", help="comma list of sections to skip: robustness,person,deploy,temporal")
    args = ap.parse_args()
    skip = set(filter(None, args.skip.split(",")))
    OUT.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(max(1, torch.get_num_threads()))
    res = {"protocol": {"terrain_gate": GATE_T, "person_gate": GATE_P, "corruptions": {k: v[1] for k, v in CORRUPTIONS.items()}}}
    t0 = time.time()
    print("1. TerrainNet versions", flush=True)
    tm = terrain_models()
    res["terrain"], tcache = section_terrain(tm, args.quick)
    if "robustness" not in skip:
        print("2. TerrainNet robustness", flush=True)
        res["terrain_robustness"] = section_terrain_robustness(tm, tcache, args.quick)
    if "temporal" not in skip:
        print("3. temporal stability", flush=True)
        res["temporal"] = section_temporal(tm)
    pcache = {}
    if "person" not in skip:
        print("4. person detector", flush=True)
        pm = person_models()
        res["person"], pcache = section_person(pm, args.quick)
        if "robustness" not in skip:
            res["person_robustness"] = section_person_robustness(pm, pcache, args.quick)
    if "deploy" not in skip:
        print("5. deployment parity (ONNX FP32 / INT8)", flush=True)
        res["deploy"] = section_deploy(tcache, pcache)
    res["runtime_s"] = round(time.time() - t0, 1)
    (OUT / "reliability.json").write_text(json.dumps(res, indent=2))
    plots(res)
    print(f"done in {res['runtime_s']} s -> {OUT / 'reliability.json'}")


if __name__ == "__main__":
    main()
