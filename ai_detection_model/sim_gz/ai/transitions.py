"""When would the REAL robot (v1.6 kneel & flip) have to change mode along the path the AI chose?

The Gazebo robot is a larger box that drives over anything up to 16 cm and only flies between floors
(decision 12/12/2026: keep it, no retraining). The real hardware design has different limits, and its decision
tree lives in the team's v3.1 simulator. This script applies that tree, unchanged, to the exact building
geometry along the AI's path, and reports every place where the real robot would CROUCH, CRAWL, or switch to
the air (FLY OVER an obstacle, FLY UP / DOWN through the slab opening).

Rules and numbers, ported from morphobot-v3.1 (tags as there):
    building.js RULES  step 0.05 [A], crawlMax 0.12, margin 0.03 [A], stopAt 0.85, flyOverClear 0.8 [A],
                       openMargin 0.2 [A]
    morph.js H         drive top 0.535 m, crouch top 0.443 m (measured from the posed v2.0 model)
    building.js        FOOTPRINT len 0.79 x wid 1.03 m (flight, props)
    perception.js decide():
        obstacle h <= step         -> DRIVE if the gap >= drive top + margin, CROUCH UNDER if >= crouch top + margin,
                                      else BLOCKED
        step < h <= crawlMax       -> CRAWL
        h > crawlMax               -> (MobileNetV2 impassable >= 0.85, assumed met here [A])
                                      FLY UP if an opening >= FOOTPRINT.len + 2 x openMargin,
                                      FLY OVER if the clearance above the obstacle >= flyOverClear, else SCOUT

What is assumed here [A]: the real robot drives the same path (it is narrower: 0.32 m vs the Gazebo 0.68 m, so
the path fits); the obstacle is measured over its 0.32 m track (+-0.16 m about the path); the decision fires at
stopAt (0.85 m) from the front LiDAR, which sits ~0.45 m ahead of the centre (half of the 0.9 m length); the
camera classifier agrees with the geometry. Geometry is the exact building (geometry.world_boxes), not a sensor:
this shows where the real robot MUST transition, not yet that its LiDAR rules detect it in time.

    python sim_gz/ai/transitions.py --seeds 136-139            # test buildings: events, plots
    python sim_gz/ai/transitions.py --seeds 300-399 --no-plots # statistics over 100 new buildings
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1]))
from bench_search import parse_seeds, run_episode  # noqa: E402
from common import OUT  # noqa: E402
from geometry import column_intervals, world_boxes  # noqa: E402

import make_world as mw  # noqa: E402  (geometry put tools/ on the path)

# ---- the real robot, from morphobot-v3.1 (see the docstring)
STEP, CRAWL_MAX, MARGIN = 0.05, 0.12, 0.03
H_DRIVE, H_CROUCH = 0.535, 0.443
STOP_AT, FLY_OVER_CLEAR, OPEN_MARGIN = 0.85, 0.8, 0.2
FOOT_LEN, FOOT_WID = 0.79, 1.03
HALF_TRACK = 0.16          # [A] half of the 0.32 m drive width (PROJECT_KNOWLEDGE.md §4)
NOSE = 0.45                # [A] front LiDAR ahead of the centre, half of the ~0.9 m drive length
DS = 0.05                  # m between samples along the path
WALL_H = 1.0               # [A] taller than this = a wall or a pile the planner goes around, not something to cross
UNDER = 0.15               # [A] a solid less than this above the obstacle top is part of it (a 0.4 m wheel cannot pass under)

MODES = ["DRIVE", "CROUCH", "CRAWL", "FLY OVER", "BLOCKED", "WALL"]     # WALL: the 0.32 m track touches a full-height wall
AIR = ("FLY OVER", "FLY UP", "FLY DOWN")
COL = {"DRIVE": "#9aa4ad", "CROUCH": "#d29922", "CRAWL": "#39c5cf", "FLY OVER": "#f85149", "BLOCKED": "#a371f7", "WALL": "#3fb950"}


def column_profile(seed, xy, floor):
    """For vertical lines at xy [N,2] on a floor: height of the solid stack standing on the floor (0 = clear
    floor) and the height of the first solid above it (inf if none). Heights above that floor's surface."""
    boxes, _ = world_boxes(seed)
    zf = floor * (mw.FLOOR_H + mw.SLAB_T)
    lo_all, hi_all = [], []
    for bx in boxes:
        c, h, R, _ = bx
        ext = np.abs(R).dot(h)[2]
        if c[2] + ext < zf + 0.01 or c[2] - ext > zf + 3.5:
            continue
        lo, hi = column_intervals(xy, bx)
        hit = (lo <= hi) & (hi - zf > 0.01)
        lo_all.append(np.where(hit, lo - zf, np.inf))
        hi_all.append(np.where(hit, hi - zf, -np.inf))
    if not lo_all:
        return np.zeros(len(xy)), np.full(len(xy), np.inf)
    lo, hi = np.array(lo_all), np.array(hi_all)
    order = np.argsort(lo, axis=0)
    lo, hi = np.take_along_axis(lo, order, 0), np.take_along_axis(hi, order, 0)
    top = np.zeros(len(xy))
    above = np.full(len(xy), np.inf)
    open_ = np.ones(len(xy), bool)                 # still walking up the stack from the floor
    for k in range(len(lo)):
        touch = open_ & (lo[k] <= top + UNDER)     # on the stack, or too low to roll under: part of the obstacle
        top = np.where(touch, np.maximum(top, hi[k]), top)
        gap = open_ & ~touch & np.isfinite(lo[k])
        above = np.where(gap, lo[k], above)
        open_ &= ~gap
    return top, above


def classify(h, gap, clear):
    """perception.js decide() on one sample: h obstacle height, gap free height over the floor, clear free
    height above the obstacle."""
    if h <= STEP:
        if gap >= H_DRIVE + MARGIN:
            return "DRIVE"
        return "CROUCH" if gap >= H_CROUCH + MARGIN else "BLOCKED"
    if h <= CRAWL_MAX:
        return "CRAWL"
    return "FLY OVER" if clear >= FLY_OVER_CLEAR else "BLOCKED"


def opening_check(hole):
    a, b = sorted([hole["x1"] - hole["x0"], hole["y1"] - hole["y0"]])
    need_len = FOOT_LEN + 2 * OPEN_MARGIN       # v3.1 rule (along the robot)
    need_wid = FOOT_WID + 2 * OPEN_MARGIN       # [A] same margin across the props
    return {"size_m": [round(a, 2), round(b, 2)], "v31_rule_len_ge": need_len, "v31_rule_ok": b >= need_len,
            "both_sides_ok": a >= min(need_len, need_wid) and b >= max(need_len, need_wid),
            "both_sides_need": [need_len, need_wid]}


def analyse(seed, env):
    """Samples along the AI's trail (truth geometry) -> real-robot mode per sample and the transition events."""
    _, truth = world_boxes(seed)
    trail = env.trail
    samples = []                                 # (t, floor, x, y, yaw)
    flights = []
    for (f0, x0, y0, t0), (f1, x1, y1, t1) in zip(trail[:-1], trail[1:]):
        if f1 != f0:
            flights.append({"t": round(t1, 1), "action": "FLY UP" if f1 > f0 else "FLY DOWN", "from_floor": f0,
                            "to_floor": f1, "x": round(x1, 2), "y": round(y1, 2)})
            continue
        d = math.hypot(x1 - x0, y1 - y0)
        if d < 1e-6:
            continue
        yaw = math.atan2(y1 - y0, x1 - x0)
        for s in np.arange(0.0, d, DS):
            u = s / d
            samples.append((t0 + u * (t1 - t0), f0, x0 + u * (x1 - x0), y0 + u * (y1 - y0), yaw))
    S = np.array(samples) if samples else np.zeros((0, 5))
    off = np.linspace(-HALF_TRACK, HALF_TRACK, 5)
    modes = []
    h_all, gap_all, clr_all = (np.zeros(len(S)) for _ in range(3))
    wall_all = np.zeros(len(S), bool)
    for f in (0, 1):
        m = S[:, 1] == f if len(S) else np.zeros(0, bool)
        if not m.any():
            continue
        P = S[m]
        nxv, nyv = -np.sin(P[:, 4]), np.cos(P[:, 4])
        xy = np.concatenate([np.c_[P[:, 2] + o * nxv, P[:, 3] + o * nyv] for o in off])
        top, above = column_profile(seed, xy, f)
        top, above = top.reshape(len(off), -1), above.reshape(len(off), -1)
        wall = top > WALL_H                                # a wall or a big pile: not something to cross
        wall_all[m] = wall.any(0)
        top, above = np.where(wall, 0.0, top), np.where(wall, np.inf, above)
        h_all[m] = top.max(0)
        gap_all[m] = above.min(0)                          # free height over the floor (where it is clear)
        clr_all[m] = (above - top).min(0)                  # free height above the obstacle
    for k in range(len(S)):
        mo = classify(h_all[k], gap_all[k], clr_all[k])
        modes.append("WALL" if wall_all[k] and mo == "DRIVE" else mo)

    # segments of the same mode -> events; the decision fires STOP_AT ahead of the front LiDAR
    events, k = [], 0
    while k < len(S):
        j = k
        while j + 1 < len(S) and modes[j + 1] == modes[k] and S[j + 1, 1] == S[k, 1]:
            j += 1
        if modes[k] != "DRIVE":
            back = int(round((STOP_AT + NOSE) / DS))
            a = max(0, k - back)
            while a < k and S[a, 1] != S[k, 1]:
                a += 1
            events.append({"t": round(float(S[a, 0]), 1), "t_at_obstacle": round(float(S[k, 0]), 1),
                           "floor": int(S[k, 1]), "action": modes[k],
                           "x": round(float(S[k, 2]), 2), "y": round(float(S[k, 3]), 2),
                           "length_m": round((j - k + 1) * DS, 2),
                           "obstacle_h_m": round(float(h_all[k:j + 1].max()), 3),
                           "gap_m": None if not np.isfinite(gap_all[k:j + 1].min()) else round(float(gap_all[k:j + 1].min()), 3),
                           "clear_above_m": None if not np.isfinite(clr_all[k:j + 1].min()) else round(float(clr_all[k:j + 1].min()), 3)})
        k = j + 1
    for fl in flights:
        fl.update(opening_check(truth["hole"]))
    events = sorted(events + flights, key=lambda e: e["t"])
    dist = {mo: round(DS * sum(1 for x in modes if x == mo), 2) for mo in MODES}
    first_air = next((e for e in events if e["action"] in AIR), None)
    return {"seed": seed, "samples": len(S), "distance_by_mode_m": dist, "events": events,
            "n_fly_over": sum(e["action"] == "FLY OVER" for e in events),
            "n_floor_flights": len(flights), "n_crawl": sum(e["action"] == "CRAWL" for e in events),
            "n_crouch": sum(e["action"] == "CROUCH" for e in events),
            "n_blocked": sum(e["action"] == "BLOCKED" for e in events),
            "n_wall": sum(e["action"] == "WALL" for e in events),
            "first_aerial": first_air, "_S": S, "_modes": modes}


def plot(res, env, path):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from geometry import BuildingLabels

    L = BuildingLabels(res["seed"])
    S, modes = res["_S"], np.array(res["_modes"])
    fig, axs = plt.subplots(1, 2, figsize=(16, 6.2))
    for f, ax in enumerate(axs):
        ax.imshow((L.raster[f].T == 2) * 0.55 + (L.raster[f].T == 3) * 0.85, origin="lower", cmap="Greys",
                  vmin=0, vmax=1, extent=[L.x0, L.x0 + L.nx * 0.05, L.y0, L.y0 + L.ny * 0.05])
        m = S[:, 1] == f
        for mo in MODES:
            q = m & (modes == mo)
            if q.any():
                ax.scatter(S[q, 2], S[q, 3], s=6 if mo == "DRIVE" else 16, c=COL[mo], label=mo, zorder=3)
        labelled = []
        for e in res["events"]:
            if e["action"] in AIR and (e.get("floor", e.get("to_floor")) == f):
                ax.plot(e["x"], e["y"], marker="^", ms=14, mfc="none", mec="#f85149", mew=2.2, zorder=5)
                if any(math.hypot(e["x"] - u, e["y"] - v) < 1.0 for u, v in labelled):
                    continue                     # one label per cluster
                labelled.append((e["x"], e["y"]))
                ax.annotate(f"{e['action']}\nt={e['t']:.0f}s", (e["x"], e["y"]), xytext=(6, 8),
                            textcoords="offset points", fontsize=8, color="#f85149", weight="bold")
        ix0, ix1, iy0, iy1 = L.truth["interior"]
        ax.set_xlim(ix0 - 1, ix1 + 1)
        ax.set_ylim(iy0 - 1, iy1 + 1)
        ax.set_aspect("equal")
        ax.set_title(f"s{res['seed']} floor {'G' if f == 0 else 1}: the AI's path, coloured by the REAL robot's mode")
        ax.legend(loc="lower right", fontsize=8, markerscale=1.5)
    d = res["distance_by_mode_m"]
    fig.suptitle(f"v3.1 decision rules (step 5 cm, crawl <= 12 cm, fly over if >= 0.8 m clear) on building s{res['seed']}:  "
                 + ",  ".join(f"{k} {v:.1f} m" for k, v in d.items() if v) +
                 f"  |  aerial transitions: {res['n_fly_over']} fly-over + {res['n_floor_flights']} floor flights",
                 fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="136-139")
    ap.add_argument("--policy", default="ai_search")
    ap.add_argument("--no-plots", action="store_true")
    ap.add_argument("--tag", default="")
    a = ap.parse_args()
    out = OUT / "transitions"
    out.mkdir(parents=True, exist_ok=True)
    seeds = parse_seeds(a.seeds)
    rows = []
    for seed in seeds:
        s, env = run_episode(seed, a.policy)
        r = analyse(seed, env)
        if not a.no_plots:
            plot(r, env, out / f"transitions_s{seed}.png")
        r = {k: v for k, v in r.items() if not k.startswith("_")}
        r.update({"found": s["found"], "survivors": s["survivors"], "mission_s": round(s["time"], 1)})
        rows.append(r)
        fa = r["first_aerial"]
        print(f"s{seed}: " + ", ".join(f"{k} {v:.1f} m" for k, v in r["distance_by_mode_m"].items() if v) +
              f" | fly-over {r['n_fly_over']}, crawl {r['n_crawl']}, crouch {r['n_crouch']}, blocked {r['n_blocked']}, "
              f"wall touch {r['n_wall']}, floor flights {r['n_floor_flights']} | first aerial: "
              + (f"{fa['action']} at t={fa['t']:.0f}s floor {fa.get('floor', fa.get('from_floor'))} ({fa['x']}, {fa['y']})" if fa else "none"),
              flush=True)
    n = len(rows)
    summ = {"buildings": n, "policy": a.policy,
            "with_fly_over": sum(r["n_fly_over"] > 0 for r in rows),
            "with_crawl": sum(r["n_crawl"] > 0 for r in rows),
            "with_blocked": sum(r["n_blocked"] > 0 for r in rows),
            "with_floor_flight": sum(r["n_floor_flights"] > 0 for r in rows),
            "fly_over_events": sum(r["n_fly_over"] for r in rows),
            "crawl_events": sum(r["n_crawl"] for r in rows),
            "blocked_events": sum(r["n_blocked"] for r in rows),
            "wall_events": sum(r["n_wall"] for r in rows),
            "fly_over_h_m": sorted(e["obstacle_h_m"] for r in rows for e in r["events"] if e["action"] == "FLY OVER"),
            "distance_by_mode_m": {mo: round(sum(r["distance_by_mode_m"][mo] for r in rows), 1) for mo in MODES},
            "opening": rows[0]["events"] and next((e for e in rows[0]["events"] if "size_m" in e), None)}
    first = [r["first_aerial"]["t"] for r in rows if r["first_aerial"]]
    if first:
        summ["first_aerial_t_median_s"] = float(np.median(first))
    tag = a.tag or f"_{seeds[0]}-{seeds[-1]}"
    (out / f"transitions{tag}.json").write_text(json.dumps({"summary": summ, "buildings": rows}, indent=1, default=float))
    print("SUMMARY", json.dumps(summ, default=float))
    print("->", out)


if __name__ == "__main__":
    main()
