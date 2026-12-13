"""Two simulated RoboSense Airy domes in the v3 building (pure NumPy ray casting against v3_world boxes).

Same sensor as the Gazebo model (sim_gz/models/morphobot_airy/model.sdf): 32 rings over 0..90 deg x 450 steps,
0.1..30 m, Gaussian range noise 1 cm; top dome 0.1065 m above the chassis centre (dome up), bottom dome 0.1065 m
below it (rolled 180 deg, dome down); chassis centre 0.30 m above the floor. Clouds come back in the robot (base)
frame, the format TravNet, fusion and the ceiling map were trained / written for (sim_gz/ai/common.py).
"""

from __future__ import annotations

import math

import numpy as np

import common_v3  # noqa: F401
from common import BASE_Z, LIDAR_Z, clean_cloud  # sim_gz/ai
from v3_world import FLOOR_H, world_boxes

RINGS, STEPS, R_MIN, R_MAX, SIGMA = 32, 450, 0.10, 30.0, 0.01
_el = np.linspace(0.0, math.pi / 2, RINGS)
_az = np.linspace(-math.pi, math.pi, STEPS)
_E, _A = np.meshgrid(_el, _az, indexing="ij")
DIRS_UP = np.stack([np.cos(_E) * np.cos(_A), np.cos(_E) * np.sin(_A), np.sin(_E)], -1).reshape(-1, 3)


def _boxes_arrays():
    bx = world_boxes()
    C = np.array([b[0] for b in bx])
    H = np.array([b[1] for b in bx])
    R = np.array([b[2] for b in bx])           # columns = local axes
    return C, H, R


_C, _H, _R = _boxes_arrays()


def cast(o: np.ndarray, d: np.ndarray, rmax: float = R_MAX) -> np.ndarray:
    """Distance along unit rays d [N,3] from point o [3] to the first box or the ground plane z = 0 (inf: none)."""
    best = np.full(len(d), np.inf)
    gz = d[:, 2] < -1e-9
    t = np.where(gz, -o[2] / np.where(gz, d[:, 2], -1), np.inf)
    best = np.where((t > 0) & (t < best), t, best)
    # Exact culling, per 10 deg azimuth sector of the rays: in plan view a ray only travels along its own azimuth,
    # so it can hit a box only if the box's bounding circle lies within that direction; rays going up (down) can
    # only hit boxes reaching above (below) the sensor.
    ext = (np.abs(_R) @ _H[..., None])[..., 0]
    v = _C[:, :2] - o[:2]
    dist = np.hypot(v[:, 0], v[:, 1])
    rb = np.hypot(ext[:, 0], ext[:, 1])
    az_c = np.arctan2(v[:, 1], v[:, 0])
    half = np.where(dist > rb, np.arcsin(np.clip(rb / np.maximum(dist, 1e-9), 0, 1)), np.pi)
    reach = dist - rb < rmax
    zmax, zmin = _C[:, 2] + ext[:, 2], _C[:, 2] - ext[:, 2]
    az = np.arctan2(d[:, 1], d[:, 0])
    sec = np.floor((az + np.pi) / (2 * np.pi) * 36).astype(int) % 36
    d32 = d.astype(np.float32)
    for k in range(36):
        rays = np.nonzero(sec == k)[0]
        if not len(rays):
            continue
        a_mid = -np.pi + (k + 0.5) * 2 * np.pi / 36
        dif = np.abs((az_c - a_mid + np.pi) % (2 * np.pi) - np.pi)
        sel = reach & (dif <= np.pi / 36 + half + 1e-6)
        dz = d[rays, 2]
        if (dz >= 0).all():
            sel &= zmax >= o[2]
        elif (dz <= 0).all():
            sel &= zmin <= o[2]
        idx = np.nonzero(sel)[0]
        dr = d32[rays]
        for j in range(0, len(idx), 96):
            b = idx[j:j + 96]
            h, r = _H[b].astype(np.float32), _R[b].astype(np.float32)
            lo = np.einsum("bk,bka->ba", (o - _C[b]).astype(np.float32), r)   # ray origin in box coordinates [B,3]
            ld = np.matmul(dr[None], r)                     # ray directions in box coordinates [B,N,3]
            ld[np.abs(ld) < 1e-9] = 1e-9                    # parallel to a face: a huge t, same answer as the exact test
            inv = 1.0 / ld
            t0 = (-h[:, None, :] - lo[:, None, :]) * inv
            t1 = (h[:, None, :] - lo[:, None, :]) * inv
            tn = np.minimum(t0, t1).max(2)
            tf = np.maximum(t0, t1).min(2)
            hit = (tn <= tf) & (tn > 1e-6)                   # rays starting inside a box ignore it (as terrain.js)
            best[rays] = np.minimum(best[rays], np.where(hit, tn, np.inf).min(0))
    best[best > rmax] = np.inf
    return best


def scan(x: float, y: float, floor: int, yaw: float, rng: np.random.Generator | None = None,
         sigma: float = SIGMA, drop: float = 0.0):
    """Both Airy clouds at the robot pose (chassis centre at floor height + 0.30 m). Returns (top, bottom) [N,3]
    float32 in the base frame, already cleaned like every live cloud (common.clean_cloud)."""
    rng = rng or np.random.default_rng(0)
    c, s = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    zc = floor * FLOOR_H + BASE_Z
    out = []
    for sign in (1, -1):
        d_base = DIRS_UP * np.array([1, 1, sign])           # bottom dome: elevations 0..-90 deg
        o = np.array([x, y, zc + sign * LIDAR_Z])
        t = cast(o, d_base @ Rz.T)
        ok = np.isfinite(t) & (t >= R_MIN)
        if drop > 0:
            ok &= rng.random(len(t)) > drop
        t = t[ok] + rng.normal(0, sigma, ok.sum())
        p = d_base[ok] * t[:, None] + np.array([0, 0, sign * LIDAR_Z])
        out.append(clean_cloud(p.astype(np.float32)))
    return out[0], out[1]


def pose_world(x: float, y: float, floor: int, yaw: float):
    """[x, y, z, yaw] of the chassis centre, the pose format of sim_gz/ai/common.py."""
    return [x, y, floor * FLOOR_H + BASE_Z, yaw]


if __name__ == "__main__":
    import time

    t0 = time.perf_counter()
    top, bot = scan(-6.5, 0.0, 0, 0.0)
    print(f"one scan in {time.perf_counter() - t0:.2f} s: top {len(top)} pts, bottom {len(bot)} pts; "
          f"top z {top[:, 2].min():.2f}..{top[:, 2].max():.2f}, bottom z {bot[:, 2].min():.2f}..{bot[:, 2].max():.2f}")
