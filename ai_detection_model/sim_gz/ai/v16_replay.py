"""Replay the real robot (v1.6) over a recorded mission, without Gazebo: physics check of every frame.

    python sim_gz/ai/gz_mission.py --seed 137 --smooth --v16-trace --tag _x     # records the overlay inputs
    python sim_gz/ai/v16_replay.py outputs/search/gz_mission_s137_ai_search_x_v16trace.pkl

The AI's mission does not depend on the real robot (it is only drawn), so the recorded Gazebo-robot path, live
decisions and planned paths are exactly what the executor gets live. Prints and saves the collision / support
statistics (v16_exec.RealRobot.stats) and a plan view of where the real robot went and what it did.
"""

from __future__ import annotations

import json
import pickle
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from v16_exec import RealRobot  # noqa: E402


def replay(trace, limit=None, verbose=False):
    rr = RealRobot(trace["seed"], speed=trace.get("speed", 4.0))
    frames = []
    t0 = time.time()
    for k, c in enumerate(trace["calls"][:limit]):
        ox, oy = c["off"][0], c["off"][1]
        ev = [dict(e, x=e["x"] + ox, y=e["y"] + oy) for e in c["events"]]
        path = [(x + ox, y + oy) for x, y in c["path"]]
        out = rr.frames(c["poses"], ev, path, c["floor"])
        frames += [(c["t"], f[0], f[1], f[2], f[4]) for f in out]
        if verbose and k % 50 == 0:
            print(f"call {k}/{len(trace['calls'])}  t={c['t']:.0f}s  frames {len(frames)}  {time.time() - t0:.0f}s wall",
                  flush=True)
    return rr, frames


KIND_OK = {"CROUCH": ("CROUCH",), "FLY OVER": ("FLY OVER",), "FLY UP TO LOOK": ("FLY OVER",)}
NEAR = 1.0          # [A] m: a mode change this close to a designed barrier (its box) is that barrier's


def barrier_check(trans, truth):
    """Test sites (make_world.py SITES with 'barriers'): which designed barrier each of the real robot's mode
    changes belongs to. Floor flights belong to the slab opening; anything else is 'NOT AT A BARRIER'."""
    site = truth.get("site") or {}
    bars = site.get("barriers")
    if not bars:
        return None
    h = truth["hole"]
    rows = []
    for t in trans:
        x, y, f = t["x"], t["y"], t.get("floor", 0)
        bx, by = t.get("obstacle") or (x, y)        # a flight over something: where that is, not the take-off
        at = None
        if t["kind"] == "FLOOR FLIGHT":
            if h["x0"] - 2.0 <= x <= h["x1"] + 2.0 and h["y0"] - 2.0 <= y <= h["y1"] + 2.0:
                at = "slab opening"
        else:
            for b in bars:
                if b["floor"] == f and b["kind"] in KIND_OK.get(t["kind"], ()) and \
                        b["x0"] - NEAR <= bx <= b["x1"] + NEAR and b["y0"] - NEAR <= by <= b["y1"] + NEAR:
                    at = b["name"]
                    break
        rows.append({"kind": t["kind"], "why": t["why"], "x": x, "y": y, "floor": f, "at": at or "NOT AT A BARRIER"})
    stray = [r for r in rows if r["at"] == "NOT AT A BARRIER"]
    used = sorted({r["at"] for r in rows} - {"NOT AT A BARRIER"})
    return {"transitions": rows, "not_at_a_barrier": len(stray),
            "barriers_used": used, "barriers_not_used": [b["name"] for b in bars if b["name"] not in used]}


def main():
    p = Path(sys.argv[1])
    trace = pickle.loads(p.read_bytes())
    rr, frames = replay(trace, verbose=True)
    s = rr.stats()
    from common import load_truth
    bc = barrier_check(s.get("transitions", []), load_truth(trace["seed"]))
    if bc is not None:
        s["barrier_check"] = bc
    out = p.with_name(p.stem.replace("_v16trace", "") + "_v16physics.json")
    out.write_text(json.dumps(s, indent=1, default=float))
    print(json.dumps({k: v for k, v in s.items() if k != "incidents"}, indent=1, default=float))
    for i in s["incidents"][:25]:
        print("  ", i)
    if bc is not None:
        print(f"mode changes vs the designed barriers: {len(bc['transitions'])} changes, "
              f"{bc['not_at_a_barrier']} not at a barrier; barriers used: {bc['barriers_used']}; "
              f"not used: {bc['barriers_not_used']}")
        for r in bc["transitions"]:
            print(f"   {r['kind']:<15} {r['why']:<28} ({r['x']:.1f}, {r['y']:.1f}) floor {r['floor']}: {r['at']}")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        f = np.array([(x, y, z) for _, x, y, z, _ in frames])
        lab = [l for *_, l in frames]
        fig, axs = plt.subplots(1, 2, figsize=(14, 4.6))
        for fl, ax in enumerate(axs):
            m = np.abs(f[:, 2] - (fl * 3.2 + 0.31)) < 1.6
            ax.plot(f[m, 0], f[m, 1], lw=0.6, c="0.6")
            for key, col in (("FLY", "tab:orange"), ("CRAWL", "tab:green"), ("CROUCH", "tab:purple"),
                             ("WAIT", "tab:blue"), ("TAKE-OFF", "tab:red"), ("LANDING", "tab:red")):
                k = m & np.array([key in l for l in lab])
                ax.scatter(f[k, 0], f[k, 1], s=3, c=col, label=key.lower())
            ax.set_title(f"floor {fl}")
            ax.set_aspect("equal")
            ax.set_xlim(-0.5, 16.5)
            ax.set_ylim(-4.5, 4.5)
        axs[0].legend(loc="lower right", fontsize=7, markerscale=3)
        fig.tight_layout()
        fig.savefig(out.with_suffix(".png"), dpi=110)
    except Exception as e:                                  # the plot is optional
        print("plot skipped:", e)
    print("->", out)


if __name__ == "__main__":
    main()
