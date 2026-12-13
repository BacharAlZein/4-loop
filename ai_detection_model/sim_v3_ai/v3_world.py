"""The v3 simulator's building (morphobot-v3.1/building.js) as oriented boxes, in the Gazebo AI stack's frame.

A line-by-line Python port of building.js (same seeded random streams, same boxes), so the Gazebo AI code
(geometry.column_intervals, TravNet BEV, ceiling map, search brain) can run on the v3 scenario without the browser.
`python sim_v3_ai/v3_world.py` checks the port (box count, bounds) and draws the per-floor traversability labels.

Frames
    three.js (building.js): x along the route, y up, z across (+z = camera side)
    here (sim_gz world):    X = x, Y = -z, Z = y      (right-handed, z up, like Gazebo)

Boxes: (centre[3], half[3], R[3,3], kind) with R's columns = the box's local axes in the world, as in
sim_gz/ai/geometry.py world_boxes(). Kinds from building.js: wall, floor, slab, column, rubble, victim.
"""

from __future__ import annotations

import math
import os
from functools import lru_cache

import numpy as np

import common_v3  # noqa: F401  (paths)
from geometry import BLOCKED, CROUCH, DRIVE_CLEAR, DROP, FREE, IGNORE, STEP_MAX, CROUCH_CLEAR, column_intervals

FLOOR_H, SLAB_T, CLEAR = 3.0, 0.2, 2.8
STOREYS = 5
SCN = dict(start=-9.6, door=-7.5, end=9.0, half=1.3)
BEAM = dict(x0=-5.6, x1=-5.0, under=0.48)
HOLE_A = dict(x0=-1.9, x1=-0.3, z0=-0.7, z1=0.7)
HOLE_B = dict(x0=3.9, x1=5.3, z0=-0.7, z1=0.7)
WALL = dict(x=6.6, t=0.2, h=0.55)
SAG_OVER = 0.45
WINDOW = dict(z0=-0.75, z1=0.75, sill=0.9, top=2.4)
CLOSET = dict(floor=3, doorX=6.9, gapW=1.4, gapH=0.55)
STAIRS = dict(x0=-4.8, x1=-3.2, z0=-4.3, z1=-1.5)
FIRE_CORRIDOR = dict(x0=0.5, x1=3.5)
BLOCKS_X0 = -3.2
VICTIMS = [dict(id="V1", floor=0, base=0.0, x=-1.5, z=0.08), dict(id="V2", floor=2, base=6.0, x=7.7, z=0.08),
           dict(id="V3", floor=3, base=9.0, x=8.6, z=0.1)]
PIECES = [dict(x=-3.1, d=0.2, h=0.1, zh=0.3, yaw=2, roll=1.5), dict(x=-2.875, d=0.19, h=0.105, zh=0.28, yaw=-2, roll=-1.5),
          dict(x=-2.655, d=0.2, h=0.096, zh=0.29, yaw=1.5, roll=1), dict(x=-2.43, d=0.2, h=0.102, zh=0.27, yaw=-1.5, roll=-1)]

M = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])     # three.js -> z-up world

# The simulator cuts the near wall away (jagged 5-25 cm remnants) so the viewer can see in. To the LiDAR that is a
# 9 m-long open edge on every storey. V3_NEAR_WALL=1 adds a full-height near wall for the sensors only (not drawn).
NEAR_WALL = os.environ.get("V3_NEAR_WALL", "0") == "1"


def rng(seed: int):
    """mulberry32, bit-exact with building.js rng()."""
    s = [seed & 0xFFFFFFFF]

    def imul(a, b):
        return (a * b) & 0xFFFFFFFF

    def r():
        s[0] = (s[0] + 0x6D2B79F5) & 0xFFFFFFFF
        t = s[0]
        t = imul(t ^ (t >> 15), 1 | t)
        t = ((t + imul(t ^ (t >> 7), 61 | t)) & 0xFFFFFFFF) ^ t
        return ((t ^ (t >> 14)) & 0xFFFFFFFF) / 4294967296.0

    return r


def rot_xyz(rx, ry, rz) -> np.ndarray:
    """three.js Euler 'XYZ' (R = Rx Ry Rz); columns = local axes in the world."""
    a, b, c = math.cos(rx), math.cos(ry), math.cos(rz)
    d, e, f = math.sin(rx), math.sin(ry), math.sin(rz)
    return np.array([[b * c, -b * f, e], [a * f + d * e * c, a * c - d * e * f, -d * b], [d * f - a * e * c, d * c + a * e * f, a * b]])


class _Box:
    __slots__ = ("c", "h", "R", "rot", "kind", "mat", "min", "max")

    def __init__(self, c, h, rot=(0.0, 0.0, 0.0), kind="rubble", mat=None):
        self.c, self.h, self.rot, self.kind, self.mat = np.asarray(c, float), np.asarray(h, float), tuple(rot), kind, mat or kind
        self.R = rot_xyz(*rot)
        ext = np.abs(self.R) @ self.h
        self.min, self.max = self.c - ext, self.c + ext


def _aab(x0, x1, y0, y1, z0, z1, kind, mat=None):
    return _Box([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2], [(x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2], (0, 0, 0), kind, mat)


def _tilted(xa, ya, xb, yb, t, z0, z1, kind, mat=None):
    ang = math.atan2(yb - ya, xb - xa)
    ln = math.hypot(xb - xa, yb - ya)
    nx, ny = -math.sin(ang), math.cos(ang)
    return _Box([(xa + xb) / 2 + nx * t / 2, (ya + yb) / 2 + ny * t / 2, (z0 + z1) / 2], [ln / 2, t / 2, (z1 - z0) / 2], (0, 0, ang), kind, mat)


@lru_cache(maxsize=1)
def three_boxes() -> tuple:
    """BOXES of building.js in its own (three.js) frame, in the same order."""
    out = []
    B = out.append
    door, end, half = SCN["door"], SCN["end"], SCN["half"]
    WT = 0.2
    Z0, Z1 = -half - WT, half + WT
    r = rng(5)
    W = WINDOW

    def victim_boxes(v):
        B(_aab(v["x"] - 0.08, v["x"] + 0.16, v["base"], v["base"] + 0.56, v["z"] - 0.2, v["z"] + 0.2, "victim"))
        B(_aab(v["x"] - 0.02, v["x"] + 0.18, v["base"] + 0.56, v["base"] + 0.76, v["z"] - 0.09, v["z"] + 0.09, "victim"))
        B(_aab(v["x"] - 0.62, v["x"] - 0.08, v["base"], v["base"] + 0.15, v["z"] - 0.2, v["z"] + 0.2, "victim"))

    def pin_chunk(v):
        B(_Box([v["x"] - 0.42, v["base"] + 0.19, v["z"] - 0.05], [0.16, 0.05, 0.3], (0.1, 0.2, 0.12), "slab", "concrete"))
        B(_aab(v["x"] - 0.6, v["x"] - 0.3, v["base"], v["base"] + 0.13, -half, -0.45, "rubble", "debris"))

    # façade
    B(_aab(door - WT, door, 0, CLEAR, Z0, -0.7, "wall"))
    B(_aab(door - WT, door, 0, 1.1, 0.7, Z1, "wall"))
    B(_aab(door - WT, door, 2.2, CLEAR, -0.7, 0.7, "wall"))
    for k in range(1, 5):
        y = k * FLOOR_H
        top = y + CLEAR * 0.8 if k == 4 else y + CLEAR
        B(_aab(door - WT, door, y, top, Z0, W["z0"], "wall"))
        B(_aab(door - WT, door, y, y + 1.2 if k == 4 else top, W["z1"], Z1, "wall"))
        B(_aab(door - WT, door, y, y + W["sill"], W["z0"], W["z1"], "wall"))
        if k < 4:
            B(_aab(door - WT, door, y + W["top"], top, W["z0"], W["z1"], "wall"))
    st = STAIRS
    for k in range(5):
        y = k * FLOOR_H
        segs = [[door, st["x0"]], [st["x1"], end]] if k == 0 else [[door, end]]
        for sx0, sx1 in segs:
            x = sx0
            while x < sx1 - 1e-6:
                x1 = min(sx1, x + 1.25)
                B(_aab(x, x1, y, y + (CLEAR * (0.55 + 0.4 * r()) if k == 4 else CLEAR), Z0, -half, "wall"))
                x += 1.25
        x = door
        while x < end - 1e-6:
            x1 = min(end, x + 0.62)
            B(_aab(x, x1, y, y + 0.05 + 0.2 * r(), half, half + WT, "wall", "blocks"))
            x += 0.62
        for cx in (door + 0.15, -3.5, 0.5, 4.5, end - 0.15):
            for s in (-1, 1):
                zc = s * (half - 0.15)
                hgt = 0.12 + 0.2 * r() if s > 0 else (1.9 if k == 4 else CLEAR)
                B(_aab(cx - 0.15, cx + 0.15, y, y + hgt, zc - 0.15, zc + 0.15, "column", "concrete"))
        if k == 2:
            a, b = HOLE_A, HOLE_B
            B(_aab(door - WT, a["x0"], y + CLEAR, y + FLOOR_H, Z0, Z1, "floor", "tiles"))
            B(_aab(a["x1"], b["x0"], y + CLEAR, y + FLOOR_H, Z0, Z1, "floor", "tiles"))
            B(_aab(b["x1"], end, y + CLEAR, y + FLOOR_H, Z0, Z1, "floor", "tiles"))
            for o in (a, b):
                B(_aab(o["x0"], o["x1"], y + CLEAR, y + FLOOR_H, Z0, o["z0"], "floor", "tiles"))
                B(_aab(o["x0"], o["x1"], y + CLEAR, y + FLOOR_H, o["z1"], Z1, "floor", "tiles"))
        elif k == 4:
            B(_aab(door - WT, 2.4, y + CLEAR, y + FLOOR_H, Z0, Z1, "slab", "concrete"))
            B(_tilted(2.4, y + CLEAR, 5.2, y + CLEAR - 0.9, 0.2, Z0, Z1, "slab", "concrete"))
        else:
            B(_aab(door - WT, end, y + CLEAR, y + FLOOR_H, Z0, Z1, "floor", "tiles"))
        if k == 0:
            B(_aab(st["x0"] - 0.1, st["x1"] + 0.1, CLEAR, FLOOR_H, Z0 - 3, Z0, "floor", "tiles"))

    # floor 0: beam, stairwell, debris heap, V1
    be = BEAM
    bx = (be["x0"] + be["x1"]) / 2
    B(_Box([bx, be["under"] + 0.225, 0], [0.15, 0.225, half], (0.0174533, 0, 0), "slab", "concrete"))
    B(_aab(be["x0"], be["x1"], 0, be["under"] - 0.02, -half, -0.78, "rubble", "debris"))
    B(_aab(be["x0"] + 0.05, be["x1"] - 0.05, 0, be["under"] - 0.04, 0.82, half, "rubble", "debris"))
    B(_Box([bx + 0.42, 0.42, -1.0], [0.42, 0.06, 0.28], (0, 0, -0.75), "slab", "concrete"))
    B(_aab(st["x0"] - 0.2, st["x0"], 0, CLEAR, st["z0"], Z0, "wall"))
    B(_aab(st["x1"], st["x1"] + 0.2, 0, CLEAR, st["z0"], Z0, "wall"))
    B(_aab(st["x0"] - 0.2, st["x1"] + 0.2, 0, CLEAR, st["z0"] - 0.2, st["z0"], "wall"))
    B(_aab(st["x0"], st["x1"], 0, 1.0, st["z0"], Z0 - 0.15, "rubble", "debris"))
    B(_aab(st["x0"] + 0.1, st["x1"] - 0.1, 1.0, 1.9, st["z0"], Z0 - 0.7, "rubble", "debris"))
    B(_tilted(st["x0"] + 0.1, 1.9, st["x1"] - 0.1, 2.5, 0.16, st["z0"] + 0.1, Z0 - 1.0, "slab", "concrete"))
    rs = rng(29)
    for _ in range(9):
        c = [st["x0"] + 0.2 + rs() * (st["x1"] - st["x0"] - 0.4), 1.0 + rs() * 1.2, Z0 - 0.3 - rs() * 1.7]
        h = [0.1 + rs() * 0.12, 0.08 + rs() * 0.08, 0.1 + rs() * 0.15]
        rot = (rs(), rs(), rs())
        B(_Box(c, h, rot, "rubble", "blocks" if rs() < 0.5 else "debris"))
    d0, d1 = -1.0, end
    B(_aab(d0 + 0.3, d1, 0, 1.0, -half, half, "rubble", "debris"))
    B(_aab(d0 + 0.65, d1, 1.0, 2.0, -half, half, "rubble", "debris"))
    B(_aab(d0 + 1.05, d1, 2.0, CLEAR, -half, half, "rubble", "debris"))
    B(_tilted(d0 + 0.18, 0, d0 + 1.05, CLEAR - 0.02, 0.18, -0.95, 0.75, "slab", "concrete"))
    rd = rng(23)
    for _ in range(24):
        yy = 0.15 + rd() * 2.45
        z = -half + 0.2 + rd() * (2 * half - 0.4)
        h = [0.1 + rd() * 0.16, 0.06 + rd() * 0.1, 0.1 + rd() * 0.22]
        rot = (rd() * 0.6, rd() * 0.8, rd() * 0.7)
        mat = "blocks" if rd() < 0.45 else "debris"
        b = _Box([0, yy, z], h, rot, "rubble", mat)
        xmin = max(d0 + 0.02, d0 + 0.01 + (yy / (CLEAR - 0.02)) * 0.87 - 0.12)
        B(_Box([xmin - b.min[0], yy, z], h, rot, "rubble", mat))
    v1 = VICTIMS[0]
    B(_aab(v1["x"] + 0.18, d0 + 0.3, 0, 0.75, -half, half, "rubble", "debris"))
    victim_boxes(v1)
    pin_chunk(v1)

    # floor 1: pancaked
    y = FLOOR_H
    rp = rng(31)
    B(_aab(-6.7, end, y, y + 1.2, -half, half, "rubble", "debris"))
    B(_aab(-6.5, end, y + 1.2, y + 2.3, -half, half, "rubble", "debris"))
    B(_aab(-6.3, end, y + 2.3, y + CLEAR, -half, half, "rubble", "debris"))
    for _ in range(18):
        xx = -6.9 + rp() * 0.5
        yy = y + 0.2 + rp() * 2.4
        c = [xx, yy, -1.1 + rp() * 2.2]
        h = [0.1 + rp() * 0.14, 0.06 + rp() * 0.1, 0.1 + rp() * 0.2]
        rot = (rp(), rp(), rp())
        B(_Box(c, h, rot, "rubble", "blocks" if rp() < 0.5 else "debris"))

    # floor 2: block field, fallen wall, V2
    y = 2 * FLOOR_H
    for p in PIECES:
        B(_Box([p["x"], y + p["h"] / 2, 0], [p["d"] / 2, p["h"] / 2, p["zh"]], (p["roll"] * math.pi / 180, p["yaw"] * math.pi / 180, 0), "rubble", "blocks"))
    rc = rng(17)
    for _ in range(14):
        s = -1 if rc() < 0.5 else 1
        x = BLOCKS_X0 - 0.3 + rc() * 1.5
        hh = 0.03 + 0.05 * rc()
        c = [x, y + hh, s * (0.5 + 0.45 * rc())]
        h = [0.06 + 0.08 * rc(), hh, 0.04 + 0.08 * rc()]
        rot = (0, rc() * 3, 0.1 * (rc() - 0.5))
        B(_Box(c, h, rot, "rubble", "blocks" if rc() < 0.5 else "debris"))
    w = WALL
    wx = w["x"] + w["t"] / 2
    B(_aab(w["x"], w["x"] + w["t"], y, y + w["h"], -half, half, "wall", "blocks"))
    y_under = y + w["h"] + SAG_OVER
    B(_tilted(HOLE_B["x1"], y + CLEAR, wx, y_under, 0.2, Z0, Z1, "slab", "concrete"))
    B(_tilted(wx, y_under, 8.1, y_under - 0.15, 0.2, Z0, Z1, "slab", "concrete"))
    B(_aab(7.1, 7.35, y, y_under - 0.03, -half, -half + 0.3, "column", "concrete"))
    B(_aab(8.1, end, y, y_under - 0.15, -half, half, "rubble", "debris"))
    victim_boxes(VICTIMS[1])
    pin_chunk(VICTIMS[1])

    # floor 3: fire corridor, closet, V3
    y = 3 * FLOOR_H
    fc = FIRE_CORRIDOR
    rf = rng(43)
    for i in range(9):
        s = -1 if i % 2 else 1
        xx = fc["x0"] + 0.2 + (i / 8) * (fc["x1"] - fc["x0"] - 0.4)
        c = [xx, y + 0.18 + 0.1 * rf(), s * (0.95 + 0.15 * rf())]
        h = [0.2 + 0.15 * rf(), 0.15 + 0.1 * rf(), 0.12 + 0.1 * rf()]
        B(_Box(c, h, (rf() * 0.4, rf() * 3, rf() * 0.3), "rubble", "char"))
    c = CLOSET
    hg = c["gapW"] / 2
    B(_aab(c["doorX"], c["doorX"] + 0.2, y, y + CLEAR, -half, -hg, "wall"))
    B(_aab(c["doorX"], c["doorX"] + 0.2, y, y + CLEAR, hg, half, "wall"))
    B(_aab(c["doorX"], c["doorX"] + 0.2, y + c["gapH"], y + CLEAR, -hg, hg, "wall"))
    B(_Box([c["doorX"] - 0.25, y + 0.45, 1.05], [0.04, 0.9, 0.35], (0.2, 0.1, -0.55), "slab", "plaster"))
    v3 = VICTIMS[2]
    victim_boxes(v3)
    B(_aab(v3["x"] - 0.5, v3["x"] - 0.2, y, y + 0.12, 0.35, half, "rubble", "debris"))

    # street kerb
    B(_aab(-10.3, -10.1, 0, 0.12, -3, 3, "rubble", "concrete"))
    if NEAR_WALL:                                   # sensor-only near wall (see NEAR_WALL above)
        for k in range(STOREYS):
            B(_aab(door, end, k * FLOOR_H, k * FLOOR_H + CLEAR, half, half + WT, "wall", "sensor_only"))
    return tuple(out)


@lru_cache(maxsize=1)
def world_boxes() -> tuple:
    """((centre, half, R, kind), ...) in the z-up world, the format of sim_gz/ai/geometry.world_boxes."""
    return tuple((M @ b.c, b.h.copy(), M @ b.R, b.kind) for b in three_boxes())


def to_world(x, y3, z3):
    """three.js point -> z-up world."""
    return np.array([x, -z3, y3])


# ------------------------------------------------------------------------------------- ground truth labels
RES = 0.05
X0, X1 = -12.0, 10.0          # street (start -9.6) to the end wall (9.0)
Y0, Y1 = -3.0, 6.0            # the stairwell (three.js z -4.3..-1.5) is at world Y +1.5..+4.3


def interior_mask(xy: np.ndarray, floor: int) -> np.ndarray:
    """Inside the building's walls on this floor (street and outside air are not)."""
    door, end, half = SCN["door"], SCN["end"], SCN["half"]
    inside = (xy[:, 0] > door) & (xy[:, 0] < end) & (np.abs(xy[:, 1]) < half)
    if floor == 0:      # the stairwell behind the far-wall breach (world Y = -z)
        st = STAIRS
        inside |= (xy[:, 0] > st["x0"]) & (xy[:, 0] < st["x1"]) & (xy[:, 1] > -st["z1"]) & (xy[:, 1] < -st["z0"])
    return inside


def hole_mask(xy: np.ndarray, floor: int) -> np.ndarray:
    """No floor: the slab holes A and B in the floor of storey 3 (the ceiling of storey 2)."""
    m = np.zeros(len(xy), bool)
    if floor == 3:
        for o in (HOLE_A, HOLE_B):
            m |= (xy[:, 0] > o["x0"]) & (xy[:, 0] < o["x1"]) & (xy[:, 1] > -o["z1"]) & (xy[:, 1] < -o["z0"])
    return m


@lru_cache(maxsize=1)
def label_rasters() -> np.ndarray:
    """(5, nx, ny) FREE / CROUCH / BLOCKED / DROP per 5 cm cell and storey, with the Gazebo robot's heights
    (geometry.py: STEP_MAX 0.16, CROUCH_CLEAR 0.40, DRIVE_CLEAR 0.55). Floors above ground: outside the walls
    and the slab holes are DROP; floor 0 outside is the street (FREE)."""
    nx, ny = int(round((X1 - X0) / RES)), int(round((Y1 - Y0) / RES))
    xs = X0 + (np.arange(nx) + 0.5) * RES
    ys = Y0 + (np.arange(ny) + 0.5) * RES
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    xy = np.c_[gx.ravel(), gy.ravel()]
    out = np.zeros((STOREYS, nx, ny), np.uint8)
    boxes = world_boxes()
    for f in range(STOREYS):
        zf = f * FLOOR_H
        low = np.zeros(len(xy), bool)
        mid = np.zeros(len(xy), bool)
        for bx in boxes:
            ext = np.abs(bx[2]).dot(bx[1])[2]
            if bx[0][2] + ext < zf + STEP_MAX or bx[0][2] - ext > zf + DRIVE_CLEAR:
                continue
            lo, hi = column_intervals(xy, bx)
            lo, hi = lo - zf, hi - zf
            hit = lo <= hi
            low |= hit & (hi > STEP_MAX) & (lo < CROUCH_CLEAR)
            mid |= hit & (hi > CROUCH_CLEAR) & (lo < DRIVE_CLEAR)
        cls = np.where(low, BLOCKED, np.where(mid, CROUCH, FREE)).astype(np.uint8)
        if f > 0:
            cls[~interior_mask(xy, f) | hole_mask(xy, f)] = DROP
        out[f] = cls.reshape(nx, ny)
    return out


def lookup(xy_world: np.ndarray, floor: int) -> np.ndarray:
    r = label_rasters()
    ix = np.floor((xy_world[..., 0] - X0) / RES).astype(int)
    iy = np.floor((xy_world[..., 1] - Y0) / RES).astype(int)
    ok = (ix >= 0) & (ix < r.shape[1]) & (iy >= 0) & (iy < r.shape[2])
    out = np.full(ix.shape, IGNORE, np.uint8)
    out[ok] = r[floor][ix[ok], iy[ok]]
    return out


if __name__ == "__main__":
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap

    from common_v3 import OUT

    bx = three_boxes()
    print(f"{len(bx)} boxes; x {min(b.min[0] for b in bx):.2f}..{max(b.max[0] for b in bx):.2f}, "
          f"y {min(b.min[1] for b in bx):.2f}..{max(b.max[1] for b in bx):.2f}")
    print("first rng(5) draws:", [round(v, 6) for v in (lambda r: [r(), r(), r()])(rng(5))])
    lab = label_rasters()
    fig, ax = plt.subplots(STOREYS, 1, figsize=(11, 13))
    cmap = ListedColormap(["#e9efe6", "#f2c14e", "#555555", "#d1495b"])
    for f in range(STOREYS):
        ax[f].imshow(lab[f].T, origin="lower", cmap=cmap, vmin=0, vmax=3, extent=[X0, X1, Y0, Y1])
        for v in VICTIMS:
            if v["floor"] == f:
                ax[f].plot(v["x"], -v["z"], "c*", ms=12)
        ax[f].set_title(f"v3 building, storey {f}: free / crouch (yellow) / blocked (grey) / drop (red); survivor *", fontsize=9)
    OUT.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(OUT / "v3_labels.png", dpi=100)
    print("->", OUT / "v3_labels.png")
