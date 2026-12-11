"""Index the captured Gazebo dataset: one record per sample, split by building, plus dataset statistics.

Each person box from the bounding-box camera is matched to the survivor it belongs to (the survivor's body
centre is projected into the image), so later scripts can break results down by distance, posture,
buried / not buried and floor. Boxes that are slivers (a hand or foot around a wall corner) are kept but
flagged `ignore`: training skips them, and evaluation neither rewards nor penalises detections on them.

    python sim_gz/ai/build_index.py            # writes data/sim_gz/index/{train,val,test,stats}.json
    python sim_gz/ai/build_index.py --check    # also opens every image and cloud (slower)
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import DATA, INDEX, ROOT, W, H, load_truth, person_centre, project, split_of, world_to_base  # noqa: E402

MIN_SIDE, MIN_AREA = 8, 150      # px: smaller boxes are flagged `ignore`


def match_people(boxes, pose, truth, floor):
    """For each box, the survivor whose projected body centre explains it best (or None)."""
    people = [q for q in truth["people"] if q["floor"] == floor]
    if not people or not boxes:
        return [None] * len(boxes)
    P = np.stack([person_centre(q) for q in people])
    u, v, d = project(world_to_base(P, pose))
    out = []
    for b in boxes:
        x0, y0, x1, y1 = b
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        best, best_cost = None, 1e9
        for k, q in enumerate(people):
            if d[k] <= 0.2:
                continue
            # inside the (enlarged) box is best; otherwise pixel distance to the box centre
            pad = 0.25 * max(x1 - x0, y1 - y0) + 20
            inside = x0 - pad <= u[k] <= x1 + pad and y0 - pad <= v[k] <= y1 + pad
            cost = math.hypot(u[k] - cx, v[k] - cy) + (0 if inside else 1000)
            if cost < best_cost:
                best, best_cost = k, cost
        if best is None or best_cost > 1600:
            out.append(None)
            continue
        q = people[best]
        out.append({"id": q["id"], "model": q["model"], "posture": q["posture"], "buried": q["buried"],
                    "dist": round(float(math.hypot(q["x"] - pose[0], q["y"] - pose[1])), 2)})
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="open every image and LiDAR file")
    a = ap.parse_args()
    INDEX.mkdir(parents=True, exist_ok=True)
    recs = defaultdict(list)
    seeds = sorted(int(p.name[1:]) for p in DATA.glob("s*") if p.is_dir() and p.name[1:].isdigit())
    bad = []
    for seed in seeds:
        d = DATA / f"s{seed}"
        try:
            truth = load_truth(seed)
        except FileNotFoundError:
            print(f"s{seed}: no ground-truth json, skipped")
            continue
        n = 0
        for lab in sorted((d / "labels").glob("*.json")):
            img, lid = d / "images" / (lab.stem + ".png"), d / "lidar" / (lab.stem + ".npz")
            if not img.exists() or not lid.exists():
                bad.append(str(lab))
                continue
            L = json.loads(lab.read_text())
            if a.check:
                try:
                    from PIL import Image

                    Image.open(img).verify()
                    np.load(lid)["top"]
                except Exception as exc:  # noqa: BLE001
                    bad.append(f"{lab}: {exc}")
                    continue
            boxes = []
            for b in L["boxes"]:
                if b["label"] != 1:
                    continue
                x0, y0, x1, y1 = b["xyxy"]
                x0, x1 = max(0.0, x0), min(float(W), x1)
                y0, y1 = max(0.0, y0), min(float(H), y1)
                if x1 - x0 < 1 or y1 - y0 < 1:
                    continue
                boxes.append([x0, y0, x1, y1])
            who = match_people(boxes, L["pose"], truth, L["floor"])
            ign = [min(b[2] - b[0], b[3] - b[1]) < MIN_SIDE or (b[2] - b[0]) * (b[3] - b[1]) < MIN_AREA for b in boxes]
            recs[split_of(seed)].append({
                "id": f"s{seed}/{lab.stem}", "seed": seed, "floor": L["floor"], "aim": L["aim"], "pose": L["pose"],
                "image": img.relative_to(ROOT).as_posix(), "lidar": lid.relative_to(ROOT).as_posix(),
                "boxes": boxes, "ignore": ign, "people": who, "nearest_person": L.get("nearest_person")})
            n += 1
        print(f"s{seed} [{split_of(seed)}]: {n} samples")

    stats = {"buildings": {}, "bad_files": bad[:50], "n_bad": len(bad)}
    for split, rs in recs.items():
        (INDEX / f"{split}.json").write_text(json.dumps(rs))
        boxes = [(b, ig, p) for r in rs for b, ig, p in zip(r["boxes"], r["ignore"], r["people"])]
        used = [(b, p) for b, ig, p in boxes if not ig]
        hts = np.array([b[3] - b[1] for b, _ in used]) if used else np.zeros(0)
        stats[split] = {
            "samples": len(rs), "buildings": len({r["seed"] for r in rs}),
            "frames_with_survivor": sum(any(not g for g in r["ignore"]) for r in rs),
            "boxes": len(used), "boxes_ignored": len(boxes) - len(used),
            "boxes_unmatched": sum(p is None for _, p in used),
            "box_height_px_pct": dict(zip(["p10", "p50", "p90"], np.percentile(hts, [10, 50, 90]).round(1).tolist())) if len(hts) else None,
            "posture": Counter(p["posture"] for _, p in used if p),
            "buried": Counter(str(p["buried"]) for _, p in used if p),
            "model": Counter(p["model"] for _, p in used if p),
            "distance_m": Counter(f"{int(min(p['dist'], 8) // 2) * 2}-{int(min(p['dist'], 8) // 2) * 2 + 2}" for _, p in used if p),
            "floor": Counter(str(r["floor"]) for r in rs),
        }
    (INDEX / "stats.json").write_text(json.dumps(stats, indent=2))
    for split in ("train", "val", "test"):
        s = stats.get(split)
        if s:
            print(f"{split:5s}: {s['samples']} samples from {s['buildings']} buildings, {s['frames_with_survivor']} with a survivor, "
                  f"{s['boxes']} boxes (+{s['boxes_ignored']} slivers ignored, {s['boxes_unmatched']} unmatched)")
    if bad:
        print(f"{len(bad)} incomplete samples skipped (see stats.json)")
    print("->", INDEX)


if __name__ == "__main__":
    main()
