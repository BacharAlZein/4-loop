"""Camera + LiDAR fusion: where exactly is the survivor the camera just detected?

SurvivorLocator: a detection box (pixels) + both Airy clouds (robot frame) -> 3D position.
    The LiDAR points that project inside the box are split into depth clusters; the nearest cluster with
    enough points is the survivor (the wall or floor behind them is further away). Its median point is the
    position. If too few points fall in the box (small, far survivor), the ray through the bottom centre of
    the box is intersected with the floor instead ("ground_ray", less accurate).

SurvivorMap: multi-view confirmation in the world frame. Each located detection is merged with earlier ones
    within 0.7 m. A survivor is CONFIRMED only when it was seen in >= 3 frames from >= 2 viewpoints at least
    0.5 m apart with a mean score above the gate, so a single false alarm never triggers a rescue report.

    python sim_gz/ai/fusion.py --eval                 # localisation error on the test buildings (GT boxes)
    python sim_gz/ai/fusion.py --eval --split train --limit 400
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import (BASE_Z, CAM_T, OUT, ROOT, base_to_world, load_index, load_lidar, load_truth,  # noqa: E402
                    pixel_ray_base, project)


@dataclass
class Location:
    base: np.ndarray            # [3] robot frame
    range_m: float
    bearing_deg: float          # + = left
    method: str                 # "lidar" or "ground_ray"
    n_points: int


class SurvivorLocator:
    def __init__(self, min_points: int = 4, gap: float = 0.35, shrink: float = 0.15):
        self.min_points, self.gap, self.shrink = min_points, gap, shrink

    @staticmethod
    def _ground(x0, x1, y1):
        """Where the bottom centre of the box meets the floor (None if the ray does not reach it)."""
        r = pixel_ray_base((x0 + x1) / 2, min(y1, 359.0))
        if r[2] >= -1e-3:
            return None
        t = (-BASE_Z - CAM_T[2]) / r[2]
        return None if t > 20 else CAM_T + t * r

    def locate(self, box, pts_base: np.ndarray, uvd=None) -> Location | None:
        x0, y0, x1, y1 = box
        sx, sy = self.shrink * (x1 - x0), 0.5 * self.shrink * (y1 - y0)
        u, v, d = uvd if uvd is not None else project(pts_base)
        sel = (u >= x0 + sx) & (u <= x1 - sx) & (v >= y0 + sy) & (v <= y1 - sy) & (d > 0.3)
        g = self._ground(x0, x1, y1)
        # the box's bottom edge on the floor says roughly how far the person is (only if the box is not cut
        # off by the bottom of the image); a LiDAR cluster well beyond it is the wall / floor BEHIND them
        rg = float(math.hypot(g[0], g[1])) if g is not None and y1 < 355 else None
        if sel.sum() >= self.min_points:
            P, dep = pts_base[sel], d[sel]
            order = np.argsort(dep)
            P, dep = P[order], dep[order]
            cuts = np.where(np.diff(dep) > self.gap)[0] + 1
            need = max(self.min_points, int(0.15 * len(dep)))
            groups = np.split(np.arange(len(dep)), cuts)
            for c in groups:
                if len(c) >= need:
                    p = np.median(P[c], 0)
                    rng = float(math.hypot(p[0], p[1]))
                    if rg is not None and rng < rg - 1.0 and float(P[c, 2].min()) + BASE_Z >= 0.4:
                        # an overhang IN FRONT of them (a beam the person is seen under: it does not reach the
                        # floor): the cluster at the expected distance that does reach the floor is the person
                        # (16/12, s3139: a survivor seen under a fallen beam was put on the beam, 2 m short)
                        near = [c2 for c2 in groups if len(c2) >= self.min_points
                                and abs(math.hypot(*np.median(P[c2], 0)[:2]) - rg) < 0.8
                                and float(P[c2, 2].min()) + BASE_Z < 0.3]
                        if near:
                            p = np.median(P[near[0]], 0)
                            return Location(p, float(math.hypot(p[0], p[1])), math.degrees(math.atan2(p[1], p[0])),
                                            "lidar", len(near[0]))
                    if rg is not None and rng > rg + 1.0:
                        # background: take a smaller cluster at the expected distance, else the floor estimate
                        near = [c2 for c2 in groups if len(c2) >= self.min_points
                                and abs(math.hypot(*np.median(P[c2], 0)[:2]) - rg) < 0.8]
                        if near:
                            p = np.median(P[near[0]], 0)
                            return Location(p, float(math.hypot(p[0], p[1])), math.degrees(math.atan2(p[1], p[0])),
                                            "lidar", len(near[0]))
                        break
                    return Location(p, rng, math.degrees(math.atan2(p[1], p[0])), "lidar", len(c))
        # fallback: bottom centre of the box, projected onto the floor
        if g is None:
            return None
        return Location(g, float(math.hypot(g[0], g[1])), math.degrees(math.atan2(g[1], g[0])), "ground_ray", int(sel.sum()))


@dataclass
class Track:
    pos: np.ndarray
    hits: int = 0
    score_sum: float = 0.0
    views: list = field(default_factory=list)
    confirmed: bool = False

    @property
    def score(self):
        return self.score_sum / max(self.hits, 1)


class SurvivorMap:
    def __init__(self, gate: float = 0.8, merge_m: float = 0.7, min_hits: int = 3, min_baseline: float = 0.5):
        self.gate, self.merge, self.min_hits, self.min_base = gate, merge_m, min_hits, min_baseline
        self.tracks: list[Track] = []

    def add(self, loc: Location, score: float, pose) -> Track:
        w = base_to_world(loc.base, pose)[0]
        best = min(self.tracks, key=lambda t: np.linalg.norm(t.pos[:2] - w[:2]), default=None)
        if best is None or np.linalg.norm(best.pos[:2] - w[:2]) > self.merge:
            best = Track(w.copy())
            self.tracks.append(best)
        # LiDAR fixes are trusted more than ground-ray guesses when averaging the position
        wt = 1.0 if loc.method == "lidar" else 0.3
        k = best.hits
        best.pos = (best.pos * k + w * wt) / (k + wt) if k else w
        best.hits += 1
        best.score_sum += score
        best.views.append(np.asarray(pose[:2], float))
        spread = max((np.linalg.norm(a - b) for a in best.views for b in best.views), default=0.0)
        best.confirmed = best.hits >= self.min_hits and best.score >= self.gate and spread >= self.min_base
        return best

    def confirmed(self):
        return [t for t in self.tracks if t.confirmed]


# ----------------------------------------------------------------------------------------- evaluation
def evaluate(split: str, limit: int):
    import random

    recs = load_index(split)
    recs = [r for r in recs if any(p for p, ig in zip(r["people"], r["ignore"]) if p and not ig)]
    if limit and len(recs) > limit:
        recs = random.Random(0).sample(recs, limit)
    loc = SurvivorLocator()
    rows = []
    for r in recs:
        pts = load_lidar(ROOT / r["lidar"])
        uvd = project(pts)
        truth = {q["id"]: q for q in load_truth(r["seed"])["people"]}
        for b, ig, who in zip(r["boxes"], r["ignore"], r["people"]):
            if ig or not who:
                continue
            L = loc.locate(b, pts, uvd)
            if L is None:
                rows.append({"dist": who["dist"], "method": "none", "err": float("inf")})
                continue
            w = base_to_world(L.base, r["pose"])[0]
            q = truth[who["id"]]
            rows.append({"dist": who["dist"], "method": L.method, "n": L.n_points, "posture": who["posture"],
                         "buried": who["buried"], "err": float(math.hypot(w[0] - q["x"], w[1] - q["y"])),
                         "range_err": float(math.hypot(L.base[0], L.base[1]) - who["dist"])})
    err = np.array([x["err"] for x in rows])
    rep = {"split": split, "boxes": len(rows), "median_err_m": float(np.median(err)),
           "p90_err_m": float(np.percentile(err, 90)), "within_0.5m": float((err <= 0.5).mean()),
           "within_1.0m": float((err <= 1.0).mean()),
           "method_share": {m: sum(x["method"] == m for x in rows) / len(rows) for m in ("lidar", "ground_ray", "none")}}
    by = defaultdict(list)
    for x in rows:
        d = x["dist"]
        by[f"distance {'<2' if d < 2 else '2-4' if d < 4 else '4-6' if d < 6 else '>=6'} m"].append(x["err"])
        by[f"method {x['method']}"].append(x["err"])
        if "posture" in x:
            by[f"posture: {x['posture']}"].append(x["err"])
            by["buried" if x["buried"] else "not buried"].append(x["err"])
    rep["breakdown"] = {k: {"median_err_m": float(np.median(v)), "within_1.0m": float((np.array(v) <= 1).mean()), "n": len(v)}
                        for k, v in sorted(by.items())}
    out = OUT / "fusion"
    out.mkdir(parents=True, exist_ok=True)
    (out / f"fusion_report_{split}.json").write_text(json.dumps(rep, indent=2))
    print(json.dumps({k: v for k, v in rep.items() if k != "breakdown"}, indent=1))
    for k, v in rep["breakdown"].items():
        print(f"  {k:28s} median {v['median_err_m']:.2f} m, within 1 m {v['within_1.0m']:.0%}  (n={v['n']})")
    print("->", out / f"fusion_report_{split}.json")
    print("note: ground truth is the body centre; LiDAR sees the body surface, so ~0.2-0.4 m is the floor of this error")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--eval", action="store_true")
    ap.add_argument("--split", default="test")
    ap.add_argument("--limit", type=int, default=0)
    a = ap.parse_args()
    if a.eval:
        evaluate(a.split, a.limit)
    else:
        ap.print_help()


if __name__ == "__main__":
    main()
