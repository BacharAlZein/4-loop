"""Ceiling map from the upper Airy: where the building is, and where the openings between floors are.

The upper Airy looks up (0-90 deg, 360 deg around). Every return it gets above the robot says one of three
things about the 10 cm cell it falls in (or, for a beam that went through an opening, the cell where it
crossed the ceiling height):

    CEIL   a ceiling is overhead         -> the cell is inside the building: part of the search area
    OPEN   the beam went up past the ceiling height and hit something higher (the slab above, the roof)
           -> a hole in the ceiling
    WALL   a vertical surface above head height (> 1.95 m) below the ceiling -> not a place a survivor can be

Outdoors, beams going up return nothing, so the street never becomes search area. From these the robot
derives, with no building plan:

    indoor     cells under a seen ceiling (+ detected openings): the area to search, growing as it explores
    openings   a patch of OPEN cells at least robot-sized and enclosed by ceiling / walls (seen from below),
               or an enclosed patch of DROP cells in its traversability map (seen from above)

The live mission feeds real point clouds (ceiling_obs_from_cloud); the fast benchmark simulates the same
observation from the building geometry (CeilingSim).
"""

from __future__ import annotations

import math

import numpy as np
from scipy import ndimage

C_CEIL, C_OPEN, C_WALL = 0, 1, 2
UNSEEN = -1
CEIL_H = 3.0                 # expected ceiling height above the floor (used until it is measured)
MIN_SIDE = 1.1               # an opening the robot can fly through: both sides >= its length + margin (m)
MAX_AREA = 25.0              # bigger "openings" are outdoors / collapsed roof, not a hole to fly through (m^2)
RING_KNOWN = 0.75            # share of an opening's border that must be seen as ceiling / wall (enclosed)
CLOSE = np.ones((5, 5), bool)          # fills the gaps between LiDAR rings (0.5 m)
WALL_Z = 1.95                # walls: structure above a standing person's head, below door lintels (2.1-2.2 m)


class CeilingMap:
    """Per-floor counts of CEIL / OPEN / WALL observations on the search grid."""

    def __init__(self, nx, ny, x0, y0, res):
        self.n = np.zeros((2, 3, nx, ny), np.int32)
        self.nx, self.ny, self.x0, self.y0, self.res = nx, ny, x0, y0, res
        self.height = [None, None]           # measured ceiling height above each floor

    def add(self, f, xy, kind):
        i = ((xy[:, 0] - self.x0) / self.res).astype(int)
        j = ((xy[:, 1] - self.y0) / self.res).astype(int)
        ok = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        kind = np.broadcast_to(np.asarray(kind, int), (len(xy),))
        np.add.at(self.n[f], (kind[ok], i[ok], j[ok]), 1)

    def add_cells(self, f, i, j, kind):
        np.add.at(self.n[f], (kind, i, j), 1)

    def label(self, f):
        c = self.n[f]
        lab = c.argmax(0).astype(np.int8)
        lab[c.sum(0) == 0] = UNSEEN
        return lab

    def indoor(self, f, openings=()):
        """Cells under a seen ceiling (gaps between LiDAR rings closed), plus the openings on this floor's
        ceiling (the floor under a hole is searchable too)."""
        lab = self.label(f)
        ceil = lab == C_CEIL
        m = ndimage.binary_closing(ceil, CLOSE) & (lab != C_WALL) | ceil
        for o in openings:
            if o["floor"] == f:
                m |= o["mask"]
        return m


def _components(mask, res, known_border, min_side=MIN_SIDE, max_area=MAX_AREA, ring_known=RING_KNOWN):
    """Connected patches of `mask` that a robot fits through and whose border is (mostly) seen and not open."""
    lab, n = ndimage.label(mask)
    out = []
    for k, sl in enumerate(ndimage.find_objects(lab), 1):
        if sl is None:
            continue
        w, h = (sl[0].stop - sl[0].start) * res, (sl[1].stop - sl[1].start) * res
        comp = lab == k
        area = comp.sum() * res * res
        if min(w, h) < min_side or area > max_area:
            continue
        ring = ndimage.binary_dilation(comp, np.ones((3, 3), bool)) & ~comp
        if ring.sum() == 0 or known_border[ring].mean() < ring_known:
            continue
        out.append((comp, sl))
    return out


def find_openings(cmap: CeilingMap, known1, f, unknown=-1, drop=3):
    """Openings detected on floor f's data. From below (f = 0): an enclosed patch of OPEN ceiling cells.
    From above (f = 1): an enclosed patch of DROP cells in the robot's own traversability map."""
    res = cmap.res
    if f == 0:
        lab = cmap.label(0)
        open_ = ndimage.binary_closing(lab == C_OPEN, CLOSE) & (lab != C_CEIL) & (lab != C_WALL)
        border = (lab == C_CEIL) | (lab == C_WALL)
        comps = _components(open_, res, border)
    else:
        comps = _components(known1 == drop, res, (known1 != unknown) & (known1 != drop))
    out = []
    for comp, sl in comps:
        x0, x1 = cmap.x0 + sl[0].start * res, cmap.x0 + sl[0].stop * res
        y0, y1 = cmap.y0 + sl[1].start * res, cmap.y0 + sl[1].stop * res
        out.append({"x0": x0, "x1": x1, "y0": y0, "y1": y1, "cx": (x0 + x1) / 2, "cy": (y0 + y1) / 2,
                    "floor": 0, "seen_from": f, "mask": comp})
    return out


def edge_dist(o, xs, ys):
    """Distance from points to an opening's rectangle (0 inside it)."""
    return np.hypot(np.maximum.reduce([o["x0"] - xs, xs - o["x1"], np.zeros_like(xs)]),
                    np.maximum.reduce([o["y0"] - ys, ys - o["y1"], np.zeros_like(ys)]))


# ---------------------------------------------------------------------------------------- live point clouds
def ceiling_obs_from_cloud(top_world, sensor_world, floor_z, height=None):
    """Classify the upper Airy's returns (world frame). Returns (xy, kind, measured ceiling height)."""
    zr = top_world[:, 2] - floor_z
    up = zr > WALL_Z                 # above any person (a standing survivor is not a wall)
    if height is None:
        cand = zr[(zr > 2.0) & (zr < 6.0)]
        if len(cand) > 50:
            hist, edges = np.histogram(cand, bins=np.arange(2.0, 6.0, 0.05))
            k = int(hist.argmax())
            height = float(edges[k] + 0.025) if hist[k] >= 30 else None
    hc = CEIL_H if height is None else height
    p = top_world[up]
    z = zr[up]
    ceil = np.abs(z - hc) < 0.12
    open_ = z > hc + 0.3
    wall = z < hc - 0.12
    # a beam that went through an opening: where it crossed the ceiling height
    o = np.asarray(sensor_world, float)
    oz = o[2] - floor_z
    t = (hc - oz) / np.maximum(z[open_] - oz, 1e-6)
    cross = o[:2] + t[:, None] * (p[open_, :2] - o[:2])
    xy = np.concatenate([p[ceil, :2], cross, p[wall, :2]])
    kind = np.concatenate([np.full(ceil.sum(), C_CEIL), np.full(open_.sum(), C_OPEN), np.full(wall.sum(), C_WALL)])
    return xy, kind, height


# ------------------------------------------------------------------------------- simulated (fast benchmark)
class CeilingSim:
    """What the upper Airy would report, from the exact building geometry (for the fast benchmark)."""

    def __init__(self, seed, x0, y0, nx, ny, res):
        from geometry import column_intervals, world_boxes
        import make_world as mw

        boxes, _ = world_boxes(seed)
        xs = x0 + (np.arange(nx) + 0.5) * res
        ys = y0 + (np.arange(ny) + 0.5) * res
        gx, gy = np.meshgrid(xs, ys, indexing="ij")
        xy = np.c_[gx.ravel(), gy.ravel()]
        fh = mw.FLOOR_H + mw.SLAB_T
        self.ceil = np.zeros((2, nx, ny), bool)     # a surface at ceiling height overhead
        self.above = np.zeros((2, nx, ny), bool)    # something higher (seen through an opening)
        self.tall = np.zeros((2, nx, ny), bool)     # walls: block the upper Airy's view across the room
        for f in (0, 1):
            zf = f * fh
            c, a, t = (np.zeros(len(xy), bool) for _ in range(3))
            for bx in boxes:
                ext = np.abs(bx[2]).dot(bx[1])[2]
                if bx[0][2] + ext < zf + WALL_Z:
                    continue
                lo, hi = column_intervals(xy, bx)
                lo, hi = lo - zf, hi - zf
                hit = lo <= hi
                t |= hit & (hi > WALL_Z) & (lo < 2.05)
                c |= hit & (hi > mw.FLOOR_H - 0.1) & (lo < mw.FLOOR_H + 0.25)
                a |= hit & (lo >= mw.FLOOR_H + 0.25) & (lo < 30.0)
            self.ceil[f], self.above[f], self.tall[f] = (v.reshape(nx, ny) for v in (c, a, t))
        self._setup(x0, y0, nx, ny, res)

    def _setup(self, x0, y0, nx, ny, res):
        self.x0, self.y0, self.nx, self.ny, self.res = x0, y0, nx, ny, res
        self._dirs = np.linspace(-math.pi, math.pi, 720, endpoint=False)

    @classmethod
    def cached(cls, seed, x0, y0, nx, ny, res):
        from common import DATA

        path = DATA / "trav_cache" / f"ceiling_s{seed}.npz"
        if path.exists():
            z = np.load(path)
            if z["ceil"].shape[1:] == (nx, ny):
                self = cls.__new__(cls)
                self.ceil, self.above, self.tall = z["ceil"], z["above"], z["tall"]
                self._setup(x0, y0, nx, ny, res)
                return self
        self = cls(seed, x0, y0, nx, ny, res)
        path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(path, ceil=self.ceil, above=self.above, tall=self.tall)
        return self

    def observe(self, f, x, y, rmax=12.0):
        """Cells the upper Airy sees from (x, y) (line of sight past walls only) and their kind."""
        d = np.arange(0.05, rmax, 0.05)
        px = x + np.cos(self._dirs)[:, None] * d
        py = y + np.sin(self._dirs)[:, None] * d
        i = ((px - self.x0) / self.res).astype(int)
        j = ((py - self.y0) / self.res).astype(int)
        ok = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        ic, jc = np.clip(i, 0, self.nx - 1), np.clip(j, 0, self.ny - 1)
        stop = self.tall[f][ic, jc] | ~ok
        first = np.where(stop.any(1), stop.argmax(1), stop.shape[1] - 1)
        vis = (np.arange(len(d))[None, :] <= first[:, None]) & ok
        i, j = ic[vis], jc[vis]
        key = np.unique(i * self.ny + j)
        i, j = key // self.ny, key % self.ny
        kind = np.where(self.tall[f][i, j], C_WALL,
                        np.where(self.ceil[f][i, j], C_CEIL, np.where(self.above[f][i, j], C_OPEN, -1)))
        m = kind >= 0                                   # nothing overhead at all (outdoors): no return
        return i[m], j[m], kind[m]
