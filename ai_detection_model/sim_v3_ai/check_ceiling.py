"""Check 3: does the upper Airy's ceiling map (sim_gz/ai/ceiling.py, unchanged) find the v3 openings by itself?

The robot drives the corridor of a storey (scan every 0.5 m, as in the live Gazebo mission), each upper-Airy cloud
goes through ceiling_obs_from_cloud -> CeilingMap -> find_openings, with no building plan. Storey 2 has holes A
(x -1.9..-0.3) and B (x 3.9..5.3) in its ceiling; storeys 0 and 3 have none (a detection there is a false
opening, i.e. the robot would try to fly through a slab).

    python sim_v3_ai/check_ceiling.py      -> outputs/sim_v3_ai/ceiling_check.{json,png}
"""

from __future__ import annotations

import json
import math

import numpy as np

import common_v3  # noqa: F401
from common_v3 import OUT
from airy_v3 import pose_world, scan
from ceiling import C_CEIL, C_OPEN, CeilingMap, ceiling_obs_from_cloud, find_openings
from common import LIDAR_Z, base_to_world
from v3_world import FLOOR_H, HOLE_A, HOLE_B, SCN

RES = 0.1
X0, Y0, NX, NY = -12.0, -3.0, 220, 90
TRUE = {2: [("A", HOLE_A), ("B", HOLE_B)], 0: [], 3: []}


def run_floor(f, xs):
    cmap = CeilingMap(NX, NY, X0, Y0, RES)
    cmap.n = np.zeros((1, 3, NX, NY), np.int32)        # one floor at a time: use slot 0 (from below)
    hs = []
    for k, x in enumerate(xs):
        pose = pose_world(x, 0.0, f, 0.0)
        top, _ = scan(x, 0.0, f, 0.0, np.random.default_rng(k))
        top_w = base_to_world(top, pose)
        sensor = base_to_world(np.array([[0.0, 0.0, LIDAR_Z]]), pose)[0]
        _, _, hc = ceiling_obs_from_cloud(top_w, sensor, f * FLOOR_H)
        if hc is not None:
            hs.append(hc)
        h = float(np.median(hs)) if hs else None
        xy, kind, _ = ceiling_obs_from_cloud(top_w, sensor, f * FLOOR_H, h)
        cmap.add(0, xy, kind)
    ops = find_openings(cmap, None, 0)
    return cmap, ops, (float(np.median(hs)) if hs else None)


def main():
    res = {}
    figs = []
    for f, xs in ((2, np.arange(-7.0, 6.31, 0.5)), (0, np.arange(-7.0, -2.0, 0.5)), (3, np.arange(-7.0, 6.4, 0.5))):
        cmap, ops, h = run_floor(f, xs)
        found = []
        for o in ops:
            match = None
            for name, t in TRUE[f]:
                ty0, ty1 = -t["z1"], -t["z0"]
                if abs(o["cx"] - (t["x0"] + t["x1"]) / 2) < 0.6 and abs(o["cy"] - (ty0 + ty1) / 2) < 0.6:
                    match = {"hole": name, "err_x0": round(o["x0"] - t["x0"], 2), "err_x1": round(o["x1"] - t["x1"], 2),
                             "err_y0": round(o["y0"] - ty0, 2), "err_y1": round(o["y1"] - ty1, 2)}
            found.append({"x": [round(o["x0"], 2), round(o["x1"], 2)], "y": [round(o["y0"], 2), round(o["y1"], 2)],
                          "true_hole": match})
        missed = [n for n, _ in TRUE[f] if not any(fd["true_hole"] and fd["true_hole"]["hole"] == n for fd in found)]
        false = [fd for fd in found if fd["true_hole"] is None]
        res[f"storey {f}"] = {"scans": len(xs), "ceiling_height_m": h, "openings": found, "missed": missed,
                              "false_openings": len(false)}
        print(f"storey {f}: ceiling {h}, openings found {len(found)}, missed {missed}, false {len(false)}")
        for fd in found:
            print("   ", fd)
        figs.append((f, cmap.label(0), ops))
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "ceiling_check.json").write_text(json.dumps(res, indent=1))
    plot(figs, OUT / "ceiling_check.png")
    print("->", OUT / "ceiling_check.json")


def plot(figs, path):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Rectangle

    cmap = ListedColormap(["#ffffff", "#9ecae1", "#d1495b", "#555555"])
    fig, ax = plt.subplots(len(figs), 1, figsize=(11, 2.6 * len(figs)))
    for a, (f, lab, ops) in zip(ax, figs):
        a.imshow((lab + 1).T, origin="lower", cmap=cmap, vmin=0, vmax=3, extent=[X0, X0 + NX * RES, Y0, Y0 + NY * RES])
        for name, t in TRUE[f]:
            a.add_patch(Rectangle((t["x0"], -t["z1"]), t["x1"] - t["x0"], t["z1"] - t["z0"], fill=False, ec="k", ls="--", lw=1.5))
        for o in ops:
            a.add_patch(Rectangle((o["x0"], o["y0"]), o["x1"] - o["x0"], o["y1"] - o["y0"], fill=False, ec="#2ca02c", lw=2))
        a.set_xlim(-10, 9.5)
        a.set_ylim(-2.5, 2.5)
        a.set_title(f"v3 storey {f}: upper Airy ceiling map (blue ceiling, red open, grey wall); true holes dashed, "
                    f"detected openings green", fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=90)


if __name__ == "__main__":
    main()
