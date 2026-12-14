"""Where am I? LiDAR scan matching against the robot's own wall map (2-D, per floor).

The robot's odometry (wheel / motor counts, or the commanded motion) drifts: a few % of the distance and a
degree or two per metre. Every time it senses, the vertical surfaces in both Airy clouds (walls, piles,
door frames: 0.05-2.3 m above the chassis) are fitted to the map of those surfaces built from earlier scans:

    map      5 cm grid of wall points seen so far -> "how far is the nearest wall" (distance transform)
    match    try poses around the odometry guess (+-0.4 m, +-6 deg, then finer) and keep the one where the
             scan's points land closest to the mapped walls (correlative scan matching)
    accept   if enough points fit, the fit is at least as good as at the odometry guess, and the best pose is not
             at the edge of the search window (a fit there is almost always a wrong wall: between two scans 0.5 m
             apart odometry drifts ~7 cm, v3.1 values); otherwise keep the odometry pose (e.g. featureless space).
             Just after a flight (no wheel odometry) the window is +-1 m.
    add      the scan is added to the map at the matched pose (not when the fit was at the window's edge: its pose
             is not trusted, and its walls would be drawn a second time, offset)

No ground truth and no GPS: the first scan of the mission defines the map frame; the first scan on the other
floor takes its heading from the outer walls already mapped on the floor below (same on every storey).
"""

from __future__ import annotations

import math

import numpy as np
from scipy import ndimage

RES = 0.05
SIGMA = 0.08              # m: how close a point must be to a mapped wall to count as fitting
Z_BAND = (0.05, 2.3)      # m above the chassis centre: vertical structure, not the floor or the ceiling


def wall_points(cloud_base, max_pts=1500, rng=None):
    """Points of vertical structure in a base-frame cloud, thinned to <= max_pts (x, y only)."""
    p = cloud_base[(cloud_base[:, 2] > Z_BAND[0]) & (cloud_base[:, 2] < Z_BAND[1])]
    r = np.hypot(p[:, 0], p[:, 1])
    p = p[(r > 0.6) & (r < 15.0)]
    if len(p) > max_pts:
        rng = rng or np.random.default_rng(0)
        p = p[rng.choice(len(p), max_pts, replace=False)]
    return p[:, :2].astype(np.float64)


def _transform(pts, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.c_[x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]]


class FloorMap:
    def __init__(self, x0, y0, w, h):
        self.x0, self.y0 = x0, y0
        self.nx, self.ny = int(w / RES), int(h / RES)
        self.occ = np.zeros((self.nx, self.ny), np.uint16)
        self.like = None
        self.n_scans = 0

    def add(self, pts_world):
        i = ((pts_world[:, 0] - self.x0) / RES).astype(int)
        j = ((pts_world[:, 1] - self.y0) / RES).astype(int)
        ok = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        np.add.at(self.occ, (i[ok], j[ok]), 1)
        d = ndimage.distance_transform_edt(self.occ == 0) * RES
        self.like = np.exp(-0.5 * (d / SIGMA) ** 2)
        self.n_scans += 1

    def score(self, pts_world_batch):
        """pts_world_batch: [..., N, 2] -> mean fit in [0, 1] per pose."""
        i = ((pts_world_batch[..., 0] - self.x0) / RES).astype(int)
        j = ((pts_world_batch[..., 1] - self.y0) / RES).astype(int)
        ok = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        v = np.where(ok, self.like[np.clip(i, 0, self.nx - 1), np.clip(j, 0, self.ny - 1)], 0.0)
        return v.mean(-1)


class ScanMatcher:
    """One wall map per floor; match(), then add()."""

    def __init__(self, x0, y0, w, h):
        self.maps = [FloorMap(x0, y0, w, h), FloorMap(x0, y0, w, h)]
        self.rng = np.random.default_rng(0)
        self.last = {}

    def _search(self, m, pts, prior, dxy, nxy, dyaw, nyaw):
        x0, y0, a0 = prior
        offs = (np.arange(nxy) - nxy // 2) * dxy
        best = (-1.0, prior)
        for da in (np.arange(nyaw) - nyaw // 2) * dyaw:
            a = a0 + da
            c, s = math.cos(a), math.sin(a)
            rot = np.c_[c * pts[:, 0] - s * pts[:, 1], s * pts[:, 0] + c * pts[:, 1]]      # [N, 2]
            gx, gy = np.meshgrid(x0 + offs, y0 + offs, indexing="ij")
            cand = rot[None, None] + np.stack([gx, gy], -1)[:, :, None, :]              # [nx, ny, N, 2]
            sc = m.score(cand)
            k = np.unravel_index(int(sc.argmax()), sc.shape)
            if sc[k] > best[0]:
                best = (float(sc[k]), (float(gx[k]), float(gy[k]), a))
        return best

    def match(self, floor, cloud_base, prior, wide=False):
        """Best pose (x, y, yaw) for this scan near the odometry prior; returns (pose, info).
        wide: just after a flight (no wheel odometry, drift up to ~1 m): search +-1 m instead of +-0.4 m."""
        m = self.maps[floor]
        pts = wall_points(cloud_base, 800, self.rng)
        if len(pts) < 50:
            self.last = {"used": False, "why": "too few points"}
            return prior, self.last
        if m.n_scans == 0:
            # first scan on a new floor (just flew in): the outer walls are the same on every storey, so the
            # other floor's wall map fixes the HEADING (within 0.6 deg in the test buildings). Its position fit
            # is ambiguous (inner walls differ per floor), so x, y stay the flight estimate (~0.15 m).
            other = self.maps[1 - floor]
            if other.n_scans == 0:
                self.last = {"used": False, "why": "first scan of the mission"}
                return prior, self.last
            sc, pose = self._search(other, pts, prior, 0.05, 21, math.radians(1.0), 17)       # +-0.5 m, +-8 deg
            sc, pose = self._search(other, pts, pose, 0.01, 11, math.radians(0.2), 11)
            ok = sc >= 0.3
            self.last = {"used": bool(ok), "fit": sc, "why": "heading from the other floor's outer walls",
                         "turn": math.degrees(pose[2] - prior[2])}
            return ((prior[0], prior[1], pose[2]) if ok else prior), self.last
        s0 = float(m.score(_transform(pts, prior)[None])[0])
        n, lim = (41, 0.95) if wide else (17, 0.35)
        sc, pose = self._search(m, pts, prior, 0.05, n, math.radians(1.0), 13)           # +-0.4 m (wide: +-1 m), +-6 deg
        sc, pose = self._search(m, pts, pose, 0.01, 11, math.radians(0.2), 11)           # +-5 cm, +-1 deg
        edge = max(abs(pose[0] - prior[0]), abs(pose[1] - prior[1])) > lim or abs(pose[2] - prior[2]) > math.radians(5.0)
        ok = sc >= 0.35 and sc >= s0 and not edge   # a fit at least as good as the odometry guess: small
                                                     # corrections matter, or drift accumulates between them
        self.last = {"used": bool(ok), "fit": sc, "fit_prior": s0, "at_edge": bool(edge),
                     "shift": math.hypot(pose[0] - prior[0], pose[1] - prior[1]), "turn": math.degrees(pose[2] - prior[2])}
        return (pose if ok else prior), self.last

    def add(self, floor, cloud_base, pose):
        # a scan whose best fit was at the edge of the search window is not trusted where it stands: adding it would
        # draw its walls a second time, offset (a "ghost" wall that later scans then match to)
        if self.last.get("at_edge"):
            return
        self.maps[floor].add(_transform(wall_points(cloud_base, 3000, self.rng), pose))
