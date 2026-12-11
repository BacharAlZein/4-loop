"""Front-LiDAR side-profile analysis (port of the HTML sim's `Kp()`, `Nk()`, `gg()`).

The FRONT LiDAR spins in the robot's vertical x-z plane, so one scan is a
360-degree side profile: floor ahead and behind, obstacle faces, the ceiling
and any opening in it.  From one profile we extract

    obstacle   -- nearest thing standing on the floor ahead: height, start, end
    gap        -- lowest overhead structure ahead (beam, sagging slab)
    low_over   -- overhead structure lower than the driving height right above us
    flat       -- the floor under/around the robot is flat (landing check)
    opening    -- longest hole in the ceiling ahead (FLY UP candidate)
    clear_above-- free height above the obstacle (FLY OVER candidate)

Difference from the sim: the sim reads surface normals and object "kinds"
straight out of the scene graph.  A real LiDAR gives only ranges, so normals
are *estimated* here from neighbouring returns (`estimate_normal_class`) and
"is this the floor" is decided geometrically (height relative to the support
plane) instead of by object kind.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class Obstacle:
    height: float
    d0: float
    d1: float


@dataclass
class Opening:
    d0: float
    d1: float

    @property
    def length(self):
        return self.d1 - self.d0


@dataclass
class ProfileFeatures:
    obstacle: Obstacle | None
    obstacle_dist: float
    gap: float | None
    gap_dist: float
    low_over: bool
    flat: bool
    opening: Opening | None
    clear_above: float

    @property
    def h_obs(self):
        return self.obstacle.height if self.obstacle else 0.0


@dataclass
class ProfileScan:
    """One vertical scan expressed in the robot's heading / gravity frame."""
    dx: np.ndarray      # forward distance from the sensor, along the heading
    y: np.ndarray       # height above the reference floor
    dir_x: np.ndarray   # ray direction, forward component (gravity frame)
    dir_y: np.ndarray   # ray direction, up component
    hit: np.ndarray     # bool
    ncls: np.ndarray    # +1 up-facing, -1 down-facing, 0 side
    sensor_h: float     # sensor height above the reference floor


def estimate_normal_class(dx, y, hit, max_gap=0.30):
    """Normal class from the local tangent of consecutive returns (scan is ordered by angle).

    max_gap is generous because at grazing incidence (a beam 3 cm above the
    sensor, the floor 2 m ahead) consecutive 1-degree returns are >10 cm apart.
    """
    n = len(dx)
    cls = np.zeros(n, int)
    for i in range(n):
        if not hit[i]:
            continue
        a, b = (i - 1) % n, (i + 1) % n
        pa = (dx[a], y[a]) if hit[a] and np.hypot(dx[a] - dx[i], y[a] - y[i]) < max_gap else None
        pb = (dx[b], y[b]) if hit[b] and np.hypot(dx[b] - dx[i], y[b] - y[i]) < max_gap else None
        if pa is None and pb is None:
            continue
        p0 = pa if pa is not None else (dx[i], y[i])
        p1 = pb if pb is not None else (dx[i], y[i])
        tx, ty = p1[0] - p0[0], p1[1] - p0[1]
        norm = np.hypot(tx, ty)
        if norm < 1e-6:
            continue
        nx_, ny_ = -ty / norm, tx / norm
        # orient the normal towards the sensor (origin of dx / y_rel frame is the sensor)
        if nx_ * (0 - dx[i]) + ny_ * (0 - y[i]) < 0:
            nx_, ny_ = -nx_, -ny_
        cls[i] = 1 if ny_ > 0.7 else (-1 if ny_ < -0.3 else 0)
    return cls


def profile_from_scan(scan, T_map_sensor, heading_yaw, floor_z, use_gt_normals=False):
    """Build a ProfileScan from a FRONT LaserScan and the sensor pose estimate."""
    ok = np.isfinite(scan.ranges)
    r = np.where(ok, scan.ranges, 0.0)
    a = scan.angles
    pts_s = np.stack([r * np.cos(a), r * np.sin(a), np.zeros_like(r)], 1)
    dirs_s = np.stack([np.cos(a), np.sin(a), np.zeros_like(a)], 1)
    R, t = T_map_sensor[:3, :3], T_map_sensor[:3, 3]
    pts = pts_s @ R.T + t
    dirs = dirs_s @ R.T
    h = np.array([np.cos(heading_yaw), np.sin(heading_yaw), 0.0])
    dx = (pts - t) @ h
    y = pts[:, 2] - floor_z
    sensor_h = t[2] - floor_z
    if use_gt_normals and scan.gt_normal_z is not None:
        ncls = scan.gt_normal_z.astype(int)
    else:
        ncls = estimate_normal_class(dx, y - sensor_h, ok)
    return ProfileScan(dx, y, dirs @ h, dirs[:, 2], ok, ncls, sensor_h)


def analyse_profile(ps: ProfileScan, dcfg, robot, support_h=0.0, ceiling_h=2.8) -> ProfileFeatures:
    """Port of Kp(n, floorY, support).  support_h = height of the robot's support above floor."""
    a = ps.sensor_h
    o = support_h
    look = dcfg.look_ahead
    step = dcfg.step_max
    hit, dx, y, ncls = ps.hit, ps.dx, ps.y, ps.ncls

    # --- obstacle standing on the floor ahead
    cand = hit & (dx > 0.05) & (dx < look) & (y <= a + 0.005) & (ncls != -1) & (y - o > step)
    obstacle = None
    if cand.any():
        order = np.argsort(dx[cand])
        cdx, cy = dx[cand][order], y[cand][order]
        d0 = d1 = cdx[0]
        hmax = 0.0
        for xx, yy in zip(cdx, cy):
            if xx - d1 > 0.3:
                break
            d1 = xx
            hmax = max(hmax, yy - o)
        # extend upwards with faces above the sensor plane (tall walls / debris)
        ext = hit & (ncls != -1) & (dx >= d0 - 0.05) & (dx <= d1 + 0.15) & (y - o > hmax)
        if ext.any():
            hmax = max(hmax, (y[ext] - o).max())
        obstacle = Obstacle(float(hmax), float(d0), float(d1))

    def in_obstacle(xx):
        return obstacle is not None and (xx >= obstacle.d0 - 0.15) & (xx <= obstacle.d1 + 0.15)

    # --- lowest overhead ahead (gap)
    # FIX vs sim: Kp() takes dGap = min dx over *all* overhead returns, which
    # indoors is always the ceiling straight above (dx ~ 0.06 m), so the robot
    # crouched as soon as a low beam entered the 2 m look-ahead.  Here gap_dist
    # is the distance to the nearest return that is actually below driving height.
    gap, gap_at, low_dist = np.inf, np.inf, np.inf
    h_low = robot.height_drive + dcfg.height_margin
    over = hit & (dx > 0.05) & (dx < look) & (y > a + 0.005)
    for xx, yy in zip(dx[over], y[over]):
        if in_obstacle(xx):
            continue
        if yy < gap:
            gap, gap_at = yy, xx
        if yy < h_low:
            low_dist = min(low_dist, xx)
    gap_dist = low_dist if np.isfinite(low_dist) else gap_at

    low_over = bool(np.any(hit & (dx > -0.95) & (dx < 0.55) & (ncls == -1)
                           & (y < robot.height_drive + dcfg.height_margin)))

    # --- flat floor around the robot (rays pointing down)
    down = (dx > -0.95) & (dx < 0.95) & (ps.dir_y < -0.05)
    not_flat = down & (~hit | (y < -0.05) | ((ncls != -1) & (a - y > 0.05) & (y > 0.035)))
    flat = not bool(not_flat.any())

    # --- free space above the obstacle
    clear_above = np.inf
    if obstacle is not None:
        m = hit & (ncls == -1) & (dx >= obstacle.d0 - 0.05) & (dx <= obstacle.d0 + 0.25)
        if m.any():
            clear_above = float((y[m] - obstacle.height).min())

    obstacle_dist = obstacle.d0 if obstacle else np.inf
    if not np.isfinite(gap) or gap_dist > obstacle_dist - 0.05:
        gap, gap_dist = None, np.inf

    # --- opening in the ceiling: project upward rays onto the ceiling height
    up = ps.dir_y > 0.25
    xs = (ceiling_h - a) * (ps.dir_x[up] / ps.dir_y[up])
    is_open = ~hit[up] | (y[up] > ceiling_h + 0.4)
    order = np.argsort(xs)
    xs, is_open = xs[order], is_open[order]
    best = None
    i = 0
    while i < len(xs):
        if not is_open[i]:
            i += 1
            continue
        j = i
        while j + 1 < len(xs) and is_open[j + 1]:
            j += 1
        s0 = (xs[i - 1] + xs[i]) / 2 if i > 0 else xs[i]
        s1 = (xs[j] + xs[j + 1]) / 2 if j < len(xs) - 1 else xs[j]
        if best is None or s1 - s0 > best.length:
            best = Opening(float(s0), float(s1))
        i = j + 1
    if best is not None and best.length < 0.3:
        best = None

    return ProfileFeatures(obstacle, obstacle_dist, None if gap is None else float(gap), gap_dist,
                           low_over, flat, best, clear_above)


def _robust_flat(hs, floor_z, tol, abs_tol, inlier_frac=0.9):
    """>= 90 % of the heights within tol of their median, median within abs_tol of the floor.

    The sim tests every sample against +-1.5 cm on noise-free geometry; real
    estimates spread +-2-3 cm (1 cm range noise, 0.2 deg attitude noise), so a
    robust inlier fraction replaces the all-samples test.
    """
    med = float(np.median(hs))
    return bool(np.mean(np.abs(hs - med) <= tol) >= inlier_frac and abs(med - floor_z) <= abs_tol)


class FloorProfile:
    """Port of Nk()/Np(): 1-cm bins of floor height seen by the front LiDAR (crawl footholds)."""

    def __init__(self):
        self.bins: dict[int, float] = {}
        self.level_floor = None

    def update(self, pts_map: np.ndarray, ncls: np.ndarray, floor_z: float, heading_axis=0):
        if self.level_floor is None or abs(self.level_floor - floor_z) > 0.5:
            self.bins.clear()
            self.level_floor = floor_z
        m = (ncls == 1) & (pts_map[:, 2] > floor_z - 0.5) & (pts_map[:, 2] < floor_z + 0.4)
        for p in pts_map[m]:
            self.bins[int(round(p[heading_axis] * 100))] = float(p[2])

    def height_at(self, x: float):
        k = int(round(x * 100))
        for d in (0, 1, -1):
            if k + d in self.bins:
                return self.bins[k + d]
        return None

    def landing_flat(self, x: float, floor_z: float, run=0.6, tol=0.015, abs_tol=0.04) -> bool:
        """Port of gg(): >= 60 % of the next `run` metres observed and flat.

        The sim compares each height with the exact floor height (+-1.5 cm).  On
        the robot heights carry pose-estimate error, so flatness is tested
        relative to the median of the strip (+-tol) and the strip itself must sit
        within abs_tol of the floor.
        """
        hs, total = [], 0
        for s in np.arange(x + 0.3, x + 0.3 + run + 1e-9, 0.02):
            total += 1
            h = self.height_at(float(s))
            if h is not None:
                hs.append(h)
        if total == 0 or len(hs) < 0.6 * total:
            return False
        return _robust_flat(np.array(hs), floor_z, tol, abs_tol)

    def strip_flat(self, x0: float, x1: float, floor_z: float, tol=0.015, abs_tol=0.04, min_seen=0.5) -> bool:
        """Flat floor between x0 and x1 (e.g. under the rear wheels)."""
        xs = np.arange(x0, x1 + 1e-9, 0.02)
        hs = [h for h in (self.height_at(float(s)) for s in xs) if h is not None]
        if len(hs) < min_seen * len(xs):
            return False
        return _robust_flat(np.array(hs), floor_z, tol, abs_tol)
