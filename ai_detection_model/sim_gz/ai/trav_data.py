"""Traversability data: both Airy clouds -> bird's-eye-view (BEV) tensor, plus per-cell ground truth.

Input (robot frame, 8 x 8 m around the robot, 10 cm cells -> 80 x 80, 12 channels):
    0-7   log(1 + point count) in height bands above the robot's floor:
          below -0.25 (hole / stairs down), floor, 5-16 cm (rubble), 16-40 cm, 40-55 cm (crouch zone),
          0.55-1 m, 1-2 m, above 2 m (ceiling)
    8     highest point below 2 m in the cell (normalised), 0 if none
    9     lowest point above the step height in the cell (overhang clearance, normalised), 0 if none
    10    distance from the robot (normalised): tells the network how sparse the cloud should be there
    11    seen: log(1 + number of beams that passed over the cell before hitting something), i.e. free space
          between the sparse rings (32 rings in simulation, 96 on the real Airy)
Labels: FREE / CROUCH / BLOCKED / DROP from the exact building geometry (geometry.py); cells that no beam
reached or passed over are IGNORE (the network is not asked to guess what nobody could see).
"""

from __future__ import annotations

import math
import random

import numpy as np

from common import BASE_Z, ROOT, load_lidar
from geometry import CROUCH, DROP, FREE, BLOCKED, IGNORE, STEP_MAX, BuildingLabels, worst

N, CELL = 80, 0.10
HALF = N * CELL / 2
BANDS = [-np.inf, -0.25, 0.05, STEP_MAX, 0.40, 0.55, 1.0, 2.0, np.inf]
C_IN, C_OUT = 12, 4
RAY_STEPS = np.arange(0.05, HALF * 1.42, CELL)   # sample points along each beam, up to the grid corner

_ii, _jj = np.meshgrid(np.arange(N), np.arange(N), indexing="ij")
CELL_X = (_ii + 0.5) * CELL - HALF         # row i: x (forward), column j: y (left)
CELL_Y = (_jj + 0.5) * CELL - HALF
RANGE = np.hypot(CELL_X, CELL_Y)


def bev_features(pts: np.ndarray, carve: np.ndarray | None = None) -> np.ndarray:
    """pts [N,3] both clouds, base frame -> [12, 80, 80] float32.
    carve: the LOWER Airy's points, used for free space. Its beams travel at most 0.19 m above the floor, so a
    beam crossing a cell proves nothing taller than a step stands there. (The upper Airy's beams leave at
    0.41 m and rise: they pass over low debris and prove nothing about it.)"""
    zr = pts[:, 2] + BASE_Z
    i = np.floor((pts[:, 0] + HALF) / CELL).astype(int)
    j = np.floor((pts[:, 1] + HALF) / CELL).astype(int)
    ok = (i >= 0) & (i < N) & (j >= 0) & (j < N)
    i, j, zr = i[ok], j[ok], zr[ok]
    flat = i * N + j
    band = np.digitize(zr, BANDS[1:-1])
    X = np.zeros((C_IN, N, N), np.float32)
    cnt = np.zeros((8, N * N), np.float32)
    np.add.at(cnt, (band, flat), 1)
    X[:8] = np.log1p(cnt).reshape(8, N, N)
    below2 = zr < 2.0
    hmax = np.full(N * N, -np.inf, np.float32)
    np.maximum.at(hmax, flat[below2], zr[below2])
    X[8] = np.where(np.isfinite(hmax), np.clip(hmax + 0.5, 0, 2.5) / 2.5, 0).reshape(N, N)
    over = zr > STEP_MAX
    hmin = np.full(N * N, np.inf, np.float32)
    np.minimum.at(hmin, flat[over], zr[over])
    X[9] = np.where(np.isfinite(hmin), 1.0 - np.clip(hmin, 0, 3.0) / 3.0, 0).reshape(N, N)
    X[10] = RANGE / HALF
    # free space: walk each lower-Airy beam from the robot to its return, in 2D
    p = carve if carve is not None else pts[pts[:, 2] < -0.05]
    r = np.hypot(p[:, 0], p[:, 1])
    keep = r > 0.3
    p, r = p[keep], r[keep]
    if len(p) > 6000:                                  # every other beam is plenty for coverage
        p, r = p[::2], r[::2]
    u = p[:, :2] / r[:, None]
    d = RAY_STEPS[None, :]
    m = d < r[:, None] - CELL
    sx = (u[:, None, 0] * d)[m]
    sy = (u[:, None, 1] * d)[m]
    si = np.floor((sx + HALF) / CELL).astype(int)
    sj = np.floor((sy + HALF) / CELL).astype(int)
    ok = (si >= 0) & (si < N) & (sj >= 0) & (sj < N)
    seen = np.bincount(si[ok] * N + sj[ok], minlength=N * N).astype(np.float32)
    X[11] = np.log1p(seen).reshape(N, N)
    return X


def evidence(X: np.ndarray) -> np.ndarray:
    """Cells with a LiDAR return below 2 m, or that a beam passed over (the back of a wall is not observed)."""
    return (X[:7].sum(0) > 0) | (X[11] > 0)


def labels_for(L: BuildingLabels, pose, floor: int) -> np.ndarray:
    """[80, 80] classes in the robot-frame grid (worst of 4 sub-samples per cell, conservative)."""
    x, y, _, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    out = None
    for dx in (-0.025, 0.025):
        for dy in (-0.025, 0.025):
            bx, by = CELL_X + dx, CELL_Y + dy
            w = np.stack([x + c * bx - s * by, y + s * bx + c * by], -1)
            lab = L.lookup(w, floor)
            out = lab if out is None else worst(out, lab)
    return out


def rule_baseline(X: np.ndarray) -> np.ndarray:
    """Hand-written rule on the same bands (the non-learned reference):
    anything 16-40 cm -> BLOCKED; else anything 40-55 cm -> CROUCH; else below-floor returns and no floor -> DROP."""
    cnt = np.expm1(X[:8])
    pred = np.full((N, N), FREE, np.uint8)
    pred[(cnt[0] > 0) & (cnt[1] == 0)] = DROP
    pred[cnt[4] > 0] = CROUCH
    pred[cnt[3] > 0] = BLOCKED
    return pred


class TravDataset:
    """Index records -> (X [12,80,80], Y [80,80]). Training adds rotation, mirror and LiDAR dropout."""

    def __init__(self, recs: list[dict], train: bool):
        self.recs, self.train = recs, train
        self._labels: dict[int, BuildingLabels] = {}

    def building(self, seed):
        if seed not in self._labels:
            self._labels[seed] = BuildingLabels(seed)
        return self._labels[seed]

    def __len__(self):
        return len(self.recs)

    def __getitem__(self, k):
        r = self.recs[k]
        top, bot = load_lidar(ROOT / r["lidar"], ("top",)), load_lidar(ROOT / r["lidar"], ("bottom",))
        x, y, z, yaw = r["pose"]
        flip = False
        if self.train:
            rng = random.Random()
            d = rng.uniform(-math.pi, math.pi)            # spin the cloud; the robot "faces" yaw - d
            c, s = math.cos(d), math.sin(d)
            drop = rng.uniform(0.0, 0.35)

            def aug(p):
                p = np.c_[c * p[:, 0] - s * p[:, 1], s * p[:, 0] + c * p[:, 1], p[:, 2]]
                keep = np.random.random(len(p)) > drop
                return (p[keep] + np.random.normal(0, 0.01, (keep.sum(), 3))).astype(np.float32)

            top, bot = aug(top), aug(bot)
            yaw -= d
            flip = rng.random() < 0.5
        X = bev_features(np.concatenate([top, bot]), bot)
        Y = labels_for(self.building(r["seed"]), (x, y, z, yaw), r["floor"])
        Y[~evidence(X)] = IGNORE
        if flip:                                          # mirror left/right: cloud and labels together
            X, Y = X[:, :, ::-1].copy(), Y[:, ::-1].copy()
        return X, Y.astype(np.int64)
