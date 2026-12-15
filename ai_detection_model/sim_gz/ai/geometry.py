"""Exact building geometry -> traversability ground truth.

tools/make_world.py is deterministic in the seed and every solid piece goes through its `box()` helper, so
re-running `build(seed)` with `box()` intercepted gives every wall, slab, beam, debris block and rubble stone
as an oriented box. Survivors (meshes) become oriented boxes from their measured mesh bounds and posture.

From that, each 5 cm cell of each floor gets a class for the robot:

    0 FREE      nothing between STEP_MAX and DRIVE_CLEAR above the floor (rubble <= 15 cm is drivable)
    1 CROUCH    an overhang between CROUCH_CLEAR and DRIVE_CLEAR only (the low beam): pass in crouch mode
    2 BLOCKED   something between STEP_MAX and CROUCH_CLEAR (wall, pile, slab, survivor): go around or fly
    3 DROP      no floor (the slab hole, or outside the building on floor 1): fall hazard

The heights below are the robot's, from sim_gz/models/morphobot_airy (drive-mode top of the upper Airy is
0.44 m); change them here if the mechanical team changes the robot.
"""

from __future__ import annotations

import math
import re
import sys
from functools import lru_cache
from pathlib import Path
from urllib.parse import unquote

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import make_world as mw  # noqa: E402

from common import DATA, load_truth  # noqa: E402

STEP_MAX, CROUCH_CLEAR, DRIVE_CLEAR = 0.16, 0.40, 0.55
FREE, CROUCH, BLOCKED, DROP, IGNORE = 0, 1, 2, 3, 255
CLASSES = ["free", "crouch", "blocked", "drop"]
RES = 0.05
MARGIN = 4.5                       # raster extends this far outside the building (street, LiDAR range)


def rot(roll, pitch, yaw) -> np.ndarray:
    return np.asarray(mw.rpy_matrix(roll, pitch, yaw), float)


@lru_cache(maxsize=8)
def world_boxes(seed: int) -> tuple:
    """((centre[3], half_size[3], R[3,3], name), ...) for every solid the robot or LiDAR can hit."""
    rec = []
    orig = mw.box

    def spy(name, x, y, z, sx, sy, sz, rgb, roll=0.0, pitch=0.0, yaw=0.0, collide=True, tex=None):
        # the floor tile (no collision, 1 cm) is the floor itself; covers on survivors are solid to the robot
        if name != "floor0":
            rec.append((np.array([x, y, z]), np.array([sx, sy, sz]) / 2, rot(roll, pitch, yaw), name))
        return orig(name, x, y, z, sx, sy, sz, rgb, roll, pitch, yaw, collide, tex)

    mw.box = spy
    try:
        models, _, truth = mw.build(seed)
    finally:
        mw.box = orig
    # only boxes that are in the world (a test site replaces some of its building's walls; for a generated
    # building every box made is in it)
    names = {n for m in models for n in re.findall(r"<model name='([^']+)'", m)}
    rec = [r for r in rec if r[3] in names]
    for m in models:
        if not m.startswith("<include>"):
            continue
        model = unquote(re.search(r"/models/([^<]+)</uri>", m).group(1))
        pose = [float(v) for v in re.search(r"<pose>([^<]+)</pose>", m).group(1).split()]
        x0, x1, y0, y1, z0, z1 = mw.PEOPLE[model]
        R = rot(*pose[3:])
        c_local = np.array([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2])
        rec.append((np.array(pose[:3]) + R @ c_local, np.array([x1 - x0, y1 - y0, z1 - z0]) / 2, R, "person"))
    return tuple(rec), truth


def column_intervals(xy: np.ndarray, box) -> tuple[np.ndarray, np.ndarray]:
    """For vertical lines at xy [N,2], the z interval [lo, hi] inside an oriented box (lo > hi: no hit)."""
    c, h, R, _ = box
    a = (np.c_[xy, np.zeros(len(xy))] - c) @ R          # line origin in box coordinates
    b = R[2]                                              # R^T e_z: line direction in box coordinates
    lo = np.full(len(xy), -np.inf)
    hi = np.full(len(xy), np.inf)
    for k in range(3):
        if abs(b[k]) < 1e-9:
            out = np.abs(a[:, k]) > h[k]
            lo[out], hi[out] = np.inf, -np.inf
        else:
            t0, t1 = (-h[k] - a[:, k]) / b[k], (h[k] - a[:, k]) / b[k]
            lo = np.maximum(lo, np.minimum(t0, t1))
            hi = np.minimum(hi, np.maximum(t0, t1))
    return lo, hi


class BuildingLabels:
    """Per-floor class rasters of one building (cached on disk in data/sim_gz/trav_cache/)."""

    def __init__(self, seed: int, cache: bool = True):
        self.seed = seed
        boxes, gen_truth = world_boxes(seed)
        try:
            truth = load_truth(seed)
        except FileNotFoundError:          # a building that was never captured (search benchmark): generate it
            truth = gen_truth
        self.truth = truth
        m = truth.get("margin", MARGIN)    # test sites (make_world.py SITES): a wider yard around the building
        self.x0, self.y0 = truth["interior"][0] - m, truth["interior"][2] - m
        self.nx = int(round((truth["interior"][1] - truth["interior"][0] + 2 * m) / RES))
        self.ny = int(round((truth["interior"][3] - truth["interior"][2] + 2 * m) / RES))
        path = DATA / "trav_cache" / f"labels_s{seed}.npz"
        if cache and path.exists():
            self.raster = np.load(path)["raster"]
            return
        # the generator must reproduce the captured building exactly
        for a, b in zip(gen_truth["people"], truth["people"]):
            assert abs(a["x"] - b["x"]) < 1e-3 and abs(a["y"] - b["y"]) < 1e-3, f"s{seed}: make_world.py changed since capture"
        xs = self.x0 + (np.arange(self.nx) + 0.5) * RES
        ys = self.y0 + (np.arange(self.ny) + 0.5) * RES
        gx, gy = np.meshgrid(xs, ys, indexing="ij")
        xy = np.c_[gx.ravel(), gy.ravel()]
        fh = mw.FLOOR_H + mw.SLAB_T
        self.raster = np.zeros((2, self.nx, self.ny), np.uint8)
        for f in (0, 1):
            zf = f * fh
            low = np.zeros(len(xy), bool)       # something in [STEP_MAX, CROUCH_CLEAR)
            mid = np.zeros(len(xy), bool)       # something in [CROUCH_CLEAR, DRIVE_CLEAR)
            for bx in boxes:
                if bx[0][2] + np.abs(bx[2]).dot(bx[1])[2] < zf + STEP_MAX or bx[0][2] - np.abs(bx[2]).dot(bx[1])[2] > zf + DRIVE_CLEAR:
                    continue                    # box entirely below the step height or above the robot
                lo, hi = column_intervals(xy, bx)
                lo, hi = lo - zf, hi - zf
                hit = lo <= hi
                low |= hit & (hi > STEP_MAX) & (lo < CROUCH_CLEAR)
                mid |= hit & (hi > CROUCH_CLEAR) & (lo < DRIVE_CLEAR)
            cls = np.where(low, BLOCKED, np.where(mid, CROUCH, FREE)).astype(np.uint8)
            if f == 1:
                ix0, ix1, iy0, iy1 = truth["interior"]
                inside = (xy[:, 0] > ix0 - mw.WALL_T) & (xy[:, 0] < ix1 + mw.WALL_T) & \
                         (xy[:, 1] > iy0 - mw.WALL_T) & (xy[:, 1] < iy1 + mw.WALL_T)
                h = truth["hole"]
                hole = (xy[:, 0] > h["x0"]) & (xy[:, 0] < h["x1"]) & (xy[:, 1] > h["y0"]) & (xy[:, 1] < h["y1"])
                cls[~inside | hole] = DROP
            self.raster[f] = cls.reshape(self.nx, self.ny)
        if cache:
            path.parent.mkdir(parents=True, exist_ok=True)
            np.savez_compressed(path, raster=self.raster)

    def lookup(self, xy_world: np.ndarray, floor: int) -> np.ndarray:
        """Class at world points (outside the raster: IGNORE)."""
        ix = np.floor((xy_world[..., 0] - self.x0) / RES).astype(int)
        iy = np.floor((xy_world[..., 1] - self.y0) / RES).astype(int)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        out = np.full(ix.shape, IGNORE, np.uint8)
        out[ok] = self.raster[floor][ix[ok], iy[ok]]
        return out


def worst(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Most dangerous of two labels (DROP > BLOCKED > CROUCH > FREE; IGNORE only if both are)."""
    a16, b16 = a.astype(np.int16), b.astype(np.int16)
    a16[a == IGNORE], b16[b == IGNORE] = -1, -1
    m = np.maximum(a16, b16)
    return np.where(m < 0, IGNORE, m).astype(np.uint8)


if __name__ == "__main__":
    import time

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap

    seed = int(sys.argv[1]) if len(sys.argv) > 1 else 100
    t0 = time.time()
    L = BuildingLabels(seed, cache=False)
    print(f"s{seed}: rasters {L.raster.shape} in {time.time() - t0:.1f}s; class shares floor 0/1:",
          [np.bincount(L.raster[f].ravel(), minlength=4).round(-1).tolist() for f in (0, 1)])
    fig, ax = plt.subplots(2, 1, figsize=(10, 7))
    cmap = ListedColormap(["#e9efe6", "#f2c14e", "#555555", "#d1495b"])
    for f in (0, 1):
        ax[f].imshow(L.raster[f].T, origin="lower", cmap=cmap, vmin=0, vmax=3,
                     extent=[L.x0, L.x0 + L.nx * RES, L.y0, L.y0 + L.ny * RES])
        for q in load_truth(seed)["people"]:
            if q["floor"] == f:
                ax[f].plot(q["x"], q["y"], "c*", ms=12)
        ax[f].set_title(f"s{seed} floor {f}: free / crouch (yellow) / blocked (grey) / drop (red); survivors *")
    out = DATA / "trav_cache" / f"labels_s{seed}.png"
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=110, bbox_inches="tight")
    print("->", out)
