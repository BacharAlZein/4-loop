"""Realism numbers shared with the team's v3.1 simulator (morphobot-v3.1/realism.js), and the helpers that use them.

Every value is the one in v3.1's REAL table, with the same tag: [A] assumption (to be replaced by a measurement or a
datasheet), [S] from a source. Change a value here, not in the code that uses it.

    LiDAR:      range noise sigma 2 cm [A] (arXiv 2303.01899) + beam dropout 1 % in clear air [A], + 0.6 per unit
                smoke density [A] (shape from arXiv 2105.04193). Gazebo already adds 1 cm (model.sdf), so the live
                mission adds the rest: sqrt(0.02^2 - 0.01^2) = 1.7 cm along each beam.
    Odometry:   wheel-odometry random walk, sigma = 0.1 m * sqrt(distance in m) along the track [A]
    Heading:    gyro random walk, sigma = 0.5 deg * sqrt(time in s) [A] (no compass indoors: steel and rebar)
    Flight:     no wheel odometry: position sigma grows 0.04 m * sqrt(flight time in s) per axis [A]
    Reporting:  results as a success rate with its Wilson 95 % score interval over 100 trials [A]
"""

from __future__ import annotations

import math

import numpy as np

LIDAR_SIGMA = 0.02          # m, total LiDAR range noise sigma [A]
GAZEBO_LIDAR_SIGMA = 0.01   # m, already applied by the Airy sensors in sim_gz/models/morphobot_airy/model.sdf
LIDAR_DROP0 = 0.01          # beam dropout in clear air [A]
LIDAR_DROPK = 0.6           # extra dropout per unit smoke density: p = p0 + k * smoke [A]
ODO_WALK = 0.1              # m / sqrt(m) [A]
GYRO_WALK = 0.5             # deg / sqrt(s) [A]
FLIGHT_DRIFT = 0.04         # m / sqrt(s) per axis [A]
TRIALS = 100                # trials per benchmark batch [A]


def lidar_noise(pts: np.ndarray, origin, rng: np.random.Generator, sigma: float, smoke: float = 0.0) -> np.ndarray:
    """Add range noise along each beam (from the sensor at `origin`, same frame as pts) and drop beams.
    sigma: the extra noise to add (the live mission passes the part Gazebo does not already add)."""
    if len(pts) == 0:
        return pts
    keep = rng.random(len(pts)) >= min(0.95, LIDAR_DROP0 + LIDAR_DROPK * smoke)
    p = pts[keep].astype(np.float64)
    o = np.asarray(origin, np.float64)
    v = p - o
    r = np.linalg.norm(v, axis=1, keepdims=True)
    p = o + v * (1.0 + rng.normal(0.0, sigma, (len(p), 1)) / np.maximum(r, 1e-6))
    return p.astype(np.float32)


def extra_lidar_sigma() -> float:
    """The part of LIDAR_SIGMA Gazebo does not add already."""
    return math.sqrt(max(LIDAR_SIGMA ** 2 - GAZEBO_LIDAR_SIGMA ** 2, 0.0))


def wilson(k: int, n: int, z: float = 1.96) -> tuple[float, float]:
    """Wilson score interval for k successes in n trials (95 % for z = 1.96): (lower, upper)."""
    if n <= 0:
        return 0.0, 1.0
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)
