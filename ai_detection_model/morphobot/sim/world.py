"""Collapsed-building world, exported verbatim from morphobot-sim-v2.0.html.

The HTML sim builds its scene from 151 oriented boxes (`po` array, built by
`Be()/Gi()/mp()` with a seeded PRNG for the rubble) plus an infinite ground
plane.  `assets/collapsed_building.json` is that array dumped with Node, so this
Python world is geometrically identical to the one the HTML sim's LiDARs see.

Ray casting reproduces the sim's `rg()` / `lo()`:
  * slab test against each oriented box, entry distance t > 0 only
    (a ray starting inside a box ignores it, as in the sim)
  * surface-normal class  +1 = up-facing (floor-like), -1 = down-facing
    (ceiling-like), 0 = side (wall-like)
  * the ground plane z = 0 is a "floor" hit.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from morphobot.geometry import THREE_TO_ROS

ASSET = Path(__file__).resolve().parent / "assets" / "collapsed_building.json"

KINDS = ["floor", "wall", "rubble", "column", "slab", "victim", "ground"]
KIND_ID = {k: i for i, k in enumerate(KINDS)}


@dataclass
class RayHits:
    t: np.ndarray        # (N,) distance, inf when nothing hit within range
    normal_z: np.ndarray  # (N,) +1 up-facing / -1 down-facing / 0 side
    kind: np.ndarray     # (N,) int index into KINDS, -1 when no hit

    @property
    def hit(self):
        return np.isfinite(self.t)


class World:
    def __init__(self, boxes_c, boxes_h, boxes_axes, kinds, meta=None, ground_plane=True):
        self.c = np.asarray(boxes_c, float)          # (M,3) centres
        self.h = np.asarray(boxes_h, float)          # (M,3) half extents
        self.A = np.asarray(boxes_axes, float)       # (M,3,3) columns = box axes in world
        self.kind = np.asarray(kinds, int)           # (M,)
        self.meta = meta or {}
        self.ground_plane = ground_plane
        # world-aligned bounding boxes for broad-phase culling
        ext = np.einsum("mij,mj->mi", np.abs(self.A), self.h)
        self.aabb_min = self.c - ext
        self.aabb_max = self.c + ext

    # ------------------------------------------------------------------ loading
    @classmethod
    def collapsed_building(cls, path: Path = ASSET) -> "World":
        d = json.loads(Path(path).read_text())
        cs, hs, axes, kinds = [], [], [], []
        for b in d["boxes"]:
            R = np.array(b["R"], float)
            three_axes = np.stack([R[0:3], R[3:6], R[6:9]], axis=1)   # columns = axes (three frame)
            axes.append(THREE_TO_ROS @ three_axes)
            cs.append(THREE_TO_ROS @ np.array(b["c"], float))
            hs.append(b["h"])
            kinds.append(KIND_ID[b["kind"]])
        victim = np.array(d["victimPoints"], float) @ THREE_TO_ROS.T
        meta = {k: d[k] for k in ("scenario", "levels", "robot", "thresholds", "heights",
                                  "footprint", "lidar", "modes", "stages")}
        meta["victim_points"] = victim
        return cls(cs, hs, axes, kinds, meta)

    # ------------------------------------------------------------------ queries
    def raycast(self, origins: np.ndarray, dirs: np.ndarray, max_range: float,
                ignore_kind: str | None = None) -> RayHits:
        """Cast N rays.  origins (N,3) or (3,), dirs (N,3) unit vectors."""
        dirs = np.asarray(dirs, float)
        n = len(dirs)
        o = np.broadcast_to(np.asarray(origins, float), (n, 3))
        best_t = np.full(n, np.inf)
        best_nz = np.zeros(n)
        best_kind = np.full(n, -1)

        if self.ground_plane:
            down = dirs[:, 2] < -1e-9
            tg = np.where(down, -o[:, 2] / np.where(down, dirs[:, 2], -1), np.inf)
            ok = (tg > 0) & (tg < max_range)
            best_t[ok] = tg[ok]
            best_nz[ok] = 1
            best_kind[ok] = KIND_ID["ground"]

        # broad phase: boxes whose AABB intersects the AABB of all ray segments
        seg_min = np.minimum(o, o + dirs * max_range).min(0)
        seg_max = np.maximum(o, o + dirs * max_range).max(0)
        cand = np.where(np.all(self.aabb_max >= seg_min, 1) & np.all(self.aabb_min <= seg_max, 1))[0]
        if ignore_kind is not None:
            cand = cand[self.kind[cand] != KIND_ID[ignore_kind]]
        if len(cand) == 0:
            return RayHits(np.where(best_t < max_range, best_t, np.inf), best_nz, best_kind)

        A = self.A[cand]                                   # (M,3,3)
        rel = o[:, None, :] - self.c[cand][None]           # (N,M,3)
        lo = np.einsum("nmi,mij->nmj", rel, A)             # local origin
        ld = np.einsum("ni,mij->nmj", dirs, A)             # local direction
        h = self.h[cand][None]
        with np.errstate(divide="ignore", invalid="ignore"):
            inv = 1.0 / ld
            t1 = (-h - lo) * inv
            t2 = (h - lo) * inv
        parallel = np.abs(ld) < 1e-12
        outside = parallel & ((lo < -h) | (lo > h))
        t_near = np.where(parallel, -np.inf, np.minimum(t1, t2))
        t_far = np.where(parallel, np.inf, np.maximum(t1, t2))
        tmin = t_near.max(-1)
        tmax = t_far.min(-1)
        valid = (tmin > 0) & (tmin <= tmax) & ~outside.any(-1) & (tmin < max_range)
        tmin = np.where(valid, tmin, np.inf)
        j = tmin.argmin(1)
        tj = tmin[np.arange(n), j]
        better = tj < best_t
        if better.any():
            idx = np.where(better)[0]
            jj = j[idx]
            face = t_near[idx, jj].argmax(-1)                       # entering slab axis
            sgn = -np.sign(ld[idx, jj, face])
            axis = A[jj, :, face]                                   # (k,3)
            nz = sgn * axis[:, 2]
            best_t[idx] = tj[idx]
            best_nz[idx] = np.where(nz > 0.7, 1, np.where(nz < -0.3, -1, 0))
            best_kind[idx] = self.kind[cand[jj]]
        best_t[best_t >= max_range] = np.inf
        return RayHits(best_t, best_nz, best_kind)

    def occupied(self, pts: np.ndarray) -> np.ndarray:
        """Point-in-any-box test (used for ground truth / tests)."""
        pts = np.atleast_2d(pts)
        inside = np.zeros(len(pts), bool)
        for c, h, A in zip(self.c, self.h, self.A):
            loc = (pts - c) @ A
            inside |= np.all(np.abs(loc) <= h, 1)
        return inside | (pts[:, 2] < 0)

    def column_profile(self, x: float, y: float, z_max: float = 6.5, dz: float = 0.01):
        """Ground-truth occupancy along a vertical line (for validation plots)."""
        zs = np.arange(0, z_max, dz)
        pts = np.stack([np.full_like(zs, x), np.full_like(zs, y), zs], 1)
        return zs, self.occupied(pts)
