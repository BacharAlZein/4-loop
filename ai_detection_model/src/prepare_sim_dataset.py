"""Build the synthetic (sim v3) training sets from the captured episodes, and the Penn-Fudan person splits.

Input : data/sim_v3/raw/<episode>/{*.jpg, labels.jsonl}   (scripts/capture_sim_dataset.py)
        data/raw/pennfudan_dl/PennFudanPed/                (public pedestrian dataset, 170 photos)
Output: data/sim_v3/terrain/{train,val,test}/{driveable,impassable}/*.jpg   -> TerrainNet v3
        data/sim_v3/person/{train,val,test}.json                           -> person detector v3 (sim)
        data/pennfudan/{train,val,test}.json                               -> person detector v3 (real photos)
        data/sim_v3/stats.json                                             -> datasheet numbers

Splits are by *episode*, never by frame: consecutive frames of one mission are near-duplicates, so a frame-level
split would leak.  With 8 episodes: ep00-ep05 train, ep06 val, ep07 test (test = a whole unseen mission with
unseen randomisation).

Labelling rules (see web/mbai.js labelsFor):
  terrain : only the robot's own (mount-jitter) view on the ground; label 1 = obstacle > 12 cm within 1.8 m or a
            gap below crouch height; 0 = clear within 2.6 m; ambiguous frames (-1) are dropped.  Training frames
            are thinned to every 2nd capture (consecutive captures are ~0.1 s apart).
  person  : positive box = survivor with >= 30 % of the body visible and a box at least 10 x 10 px;
            frames where a survivor is 5-30 % visible or tiny are *ambiguous* and dropped (neither a clean
            positive nor a clean negative); negatives = no survivor visible at all (< 2 %).
"""

from __future__ import annotations

import json
import random
import shutil
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
RAW = ROOT / "data" / "sim_v3" / "raw"
OUT_T = ROOT / "data" / "sim_v3" / "terrain"
OUT_P = ROOT / "data" / "sim_v3" / "person"
PF_SRC = ROOT / "data" / "raw" / "pennfudan_dl" / "PennFudanPed"
PF_OUT = ROOT / "data" / "pennfudan"
CLASSES = ["driveable", "impassable"]
POS_VIS, AMB_VIS, NEG_VIS, MIN_BOX = 0.30, 0.05, 0.02, 10.0


def split_of(ep: str, episodes: list[str]) -> str:
    if ep == episodes[-1]:
        return "test"
    if ep == episodes[-2]:
        return "val"
    return "train"


def person_record(m: dict, rel: str):
    boxes, ids, amb, anyvis = [], [], False, 0.0
    for v in m.get("victims", []):
        x0, y0, x1, y1 = v["box"]
        big = (x1 - x0) >= MIN_BOX and (y1 - y0) >= MIN_BOX
        anyvis = max(anyvis, v["vis"])
        if v["vis"] >= POS_VIS and big:
            boxes.append([x0, y0, x1, y1])
            ids.append(v["id"])
        elif v["vis"] >= AMB_VIS:
            amb = True
    if amb:
        return None                                  # ambiguous frame
    if boxes:
        return {"path": rel, "boxes": boxes, "ids": ids, "kind": "pos"}
    if anyvis < NEG_VIS:
        return {"path": rel, "boxes": [], "ids": [], "kind": "neg"}
    return None


def build_sim(seed: int = 42):
    episodes = sorted(d.name for d in RAW.iterdir() if (d / "labels.jsonl").exists())
    if len(episodes) < 3:
        raise SystemExit(f"need >= 3 captured episodes under {RAW}, found {episodes}")
    for d in (OUT_T, OUT_P):
        if d.exists():
            shutil.rmtree(d)
    rng = random.Random(seed)
    stats = {"episodes": {}, "terrain": defaultdict(Counter), "person": defaultdict(Counter),
             "terrain_by_stage": defaultdict(Counter)}
    person = defaultdict(list)
    for ep in episodes:
        split = split_of(ep, episodes)
        rows = [json.loads(line) for line in open(RAW / ep / "labels.jsonl", encoding="utf-8")]
        stats["episodes"][ep] = {"split": split, "frames": len(rows)}
        kept_t = 0
        for m in rows:
            rel = f"data/sim_v3/raw/{ep}/{m['file']}"
            t = m.get("terrain")
            if t and t["label"] in (0, 1) and m["view"]["k"] == 0:
                if split != "train" or m["idx"] % 2 == 0:
                    dst = OUT_T / split / CLASSES[t["label"]] / f"{ep}_{m['file']}"
                    dst.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(RAW / ep / m["file"], dst)
                    stats["terrain"][split][CLASSES[t["label"]]] += 1
                    stats["terrain_by_stage"][CLASSES[t["label"]]][m["stage"]] += 1
                    kept_t += 1
            elif t and t["label"] == -1:
                stats["terrain"][split]["ambiguous_dropped"] += 1
            rec = person_record(m, rel)
            if rec is None:
                stats["person"][split]["ambiguous_dropped"] += 1
                continue
            rec.update(t=m["t"], stage=m["stage"], episode=ep, view=m["view"]["k"], smoke=m.get("smoke", 0))
            person[split].append(rec)
        stats["episodes"][ep]["terrain_kept"] = kept_t
    # balance detector training negatives to about the number of positive frames (val/test keep all)
    for split, recs in person.items():
        pos = [r for r in recs if r["kind"] == "pos"]
        neg = [r for r in recs if r["kind"] == "neg"]
        if split == "train" and len(neg) > len(pos):
            neg = rng.sample(neg, len(pos))
        recs[:] = pos + neg
        stats["person"][split]["pos_frames"] = len(pos)
        stats["person"][split]["neg_frames"] = len(neg)
        stats["person"][split]["boxes"] = sum(len(r["boxes"]) for r in pos)
        stats["person"][split]["by_survivor"] = dict(Counter(i for r in pos for i in r["ids"]))
        OUT_P.mkdir(parents=True, exist_ok=True)
        (OUT_P / f"{split}.json").write_text(json.dumps(recs))
    return {k: (dict(v) if not isinstance(v, dict) else {kk: dict(vv) if isinstance(vv, Counter) else vv
                                                          for kk, vv in v.items()}) for k, v in stats.items()}


def build_pennfudan(seed: int = 42):
    if not PF_SRC.exists():
        print(f"Penn-Fudan not found under {PF_SRC}; skipping (download PennFudanPed.zip there)")
        return None
    imgs = sorted((PF_SRC / "PNGImages").glob("*.png"))
    recs = []
    for p in imgs:
        mask = np.array(Image.open(PF_SRC / "PedMasks" / (p.stem + "_mask.png")))
        boxes = []
        for inst in np.unique(mask)[1:]:
            ys, xs = np.where(mask == inst)
            boxes.append([float(xs.min()), float(ys.min()), float(xs.max() + 1), float(ys.max() + 1)])
        recs.append({"path": str(p.relative_to(ROOT)).replace("\\", "/"), "boxes": boxes, "kind": "pos"})
    rng = random.Random(seed)
    rng.shuffle(recs)
    splits = {"train": recs[:110], "val": recs[110:130], "test": recs[130:]}
    PF_OUT.mkdir(parents=True, exist_ok=True)
    for k, v in splits.items():
        (PF_OUT / f"{k}.json").write_text(json.dumps(v))
    return {k: {"images": len(v), "people": sum(len(r["boxes"]) for r in v)} for k, v in splits.items()}


def main():
    stats = {"sim_v3": build_sim(), "pennfudan": build_pennfudan()}
    (ROOT / "data" / "sim_v3" / "stats.json").write_text(json.dumps(stats, indent=2))
    print(json.dumps(stats, indent=2))


if __name__ == "__main__":
    main()
