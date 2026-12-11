"""Sensor models for the Python simulator.

* Lidar2D        -- YDLIDAR T-mini Plus: 360 rays / rev, 12 m, 10 Hz, 1 cm noise.
                    Two instances: TOP (horizontal plane) and FRONT (vertical
                    plane), mounted exactly where the HTML sim mounts them.
* Proprioception -- wheel / leg odometry with slip, IMU attitude + gyro drift,
                    barometer, GNSS that drops out after the doorway.
* ModelledNets   -- the HTML sim's stand-ins for the two neural nets
                    ("MODELLED OUTPUTS · STAND-IN FOR THE NETS"): P(impassable)
                    from the obstacle ahead (port of `Dk`) and P(person) from
                    how much of the victim the camera can see (port of `Yk`).
                    On the robot these are replaced by TerrainNet / the person
                    detector running on real frames (morphobot.perception).
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from morphobot.geometry import rpy_to_matrix, tf_from_xyz_rpy, transform_points
from morphobot.sim.world import KIND_ID, World


@dataclass
class LaserScan:
    """Equivalent of sensor_msgs/LaserScan (+ ground-truth extras for debugging)."""
    stamp: float
    frame: str
    angles: np.ndarray          # (N,) rad, in the sensor's own x-y plane
    ranges: np.ndarray          # (N,) m, inf = no return
    T_map_sensor: np.ndarray = None   # ground-truth pose at capture (sim only)
    gt_normal_z: np.ndarray = None    # sim only -- never used by the mapping stack
    gt_kind: np.ndarray = None

    def points_sensor(self) -> np.ndarray:
        ok = np.isfinite(self.ranges)
        r = self.ranges[ok]
        a = self.angles[ok]
        return np.stack([r * np.cos(a), r * np.sin(a), np.zeros_like(r)], 1)


class Lidar2D:
    def __init__(self, name: str, xyz, rpy, rays=360, range_max=12.0, range_min=0.05,
                 noise_std=0.01, seed=0):
        self.name = name
        self.T_base_sensor = tf_from_xyz_rpy(xyz, rpy)
        self.angles = np.arange(rays) * 2 * np.pi / rays
        self.dirs_sensor = np.stack([np.cos(self.angles), np.sin(self.angles), np.zeros(rays)], 1)
        self.range_max, self.range_min = range_max, range_min
        self.noise_std = noise_std
        self.rng = np.random.default_rng(seed)

    def scan(self, world: World, T_map_base: np.ndarray, stamp: float, noise=True) -> LaserScan:
        T = T_map_base @ self.T_base_sensor
        dirs = self.dirs_sensor @ T[:3, :3].T
        hits = world.raycast(T[:3, 3], dirs, self.range_max)
        r = hits.t.copy()
        if noise:
            fin = np.isfinite(r)
            r[fin] += self.rng.normal(0, self.noise_std, fin.sum())
        r[r < self.range_min] = np.inf
        return LaserScan(stamp, self.name, self.angles.copy(), r, T, hits.normal_z, hits.kind)


@dataclass
class OdomReading:
    stamp: float
    d_forward: float        # m travelled since last reading (wheel or leg odometry)
    d_yaw: float            # rad, gyro-integrated
    roll: float
    pitch: float
    source: str             # "wheels" / "legs" / "none" (flight)


class Proprioception:
    """Noisy odometry / IMU / baro / GNSS generated from the true trajectory."""

    def __init__(self, cfg, seed=1):
        self.rng = np.random.default_rng(seed)
        self.cfg = cfg
        self.prev = None
        self.wheel_scale = 1.0 + self.rng.normal(0, 0.02)   # unknown tyre-radius error
        self.gyro_bias = self.rng.normal(0, np.deg2rad(0.3)) / 60.0  # rad/s (~0.3 deg/min)

    def odom(self, stamp, pose, mode, flying) -> OdomReading:
        x, y, z, roll, pitch, yaw = pose
        roll += self.rng.normal(0, np.deg2rad(0.2))     # flight-controller attitude estimate
        pitch += self.rng.normal(0, np.deg2rad(0.2))
        if self.prev is None:
            self.prev = (stamp, x, y, yaw)
            return OdomReading(stamp, 0.0, 0.0, roll, pitch, "none")
        t0, x0, y0, yaw0 = self.prev
        dt = stamp - t0
        self.prev = (stamp, x, y, yaw)
        ds = np.cos(yaw0) * (x - x0) + np.sin(yaw0) * (y - y0)
        dyaw = (yaw - yaw0) + self.gyro_bias * dt + self.rng.normal(0, 2e-4)
        if flying:
            return OdomReading(stamp, 0.0, dyaw, roll, pitch, "none")
        if mode == "crawl":   # wheels locked -> leg kinematics, noisier
            ds = ds * (1 + self.rng.normal(0, 0.05)) + self.rng.normal(0, 1e-3)
            return OdomReading(stamp, ds, dyaw, roll, pitch, "legs")
        ds = ds * self.wheel_scale * (1 + self.rng.normal(0, 0.01))
        return OdomReading(stamp, ds, dyaw, roll, pitch, "wheels")

    def baro(self, z_base: float) -> float:
        return z_base + self.rng.normal(0, self.cfg.sensors.baro_noise_m)

    def gnss(self, x: float, y: float, door_x: float):
        if x + 0.2 >= door_x:      # sim: GNSS only while n.x + 0.2 < door
            return None
        return np.array([x, y]) + self.rng.normal(0, self.cfg.sensors.gnss_noise_m * 0.3, 2)


# ----------------------------------------------------------------------------- modelled nets
def _smoothstep(x):
    t = np.clip(x, 0.0, 1.0)
    return t * t * (3 - 2 * t)


def _wobble(t):  # sim wk(): deterministic "noise" on the modelled outputs
    return 0.018 * np.sin(5.3 * t) + 0.011 * np.sin(11.7 * t)


@dataclass
class ModelledNets:
    """Port of the HTML sim's Dk()/Yk() -- used only when no camera frames exist."""
    world: World
    fov_y_deg: float = 64.0
    aspect: float = 4 / 3
    victim_points: np.ndarray = field(default=None)

    def __post_init__(self):
        if self.victim_points is None:
            self.victim_points = self.world.meta["victim_points"]

    def p_impassable(self, profile, t: float, paused: bool):
        """profile: ProfileFeatures (decision.profile) computed on ground-truth geometry."""
        if paused:
            return None
        s = 0.04
        if profile.obstacle is not None:
            s = 0.04 + 0.92 * _smoothstep((profile.obstacle.height - 0.08) / 0.3) * \
                _smoothstep((2.1 - profile.obstacle.d0) / 1.2)
        elif profile.gap is not None:
            s = 0.04 + 0.56 * _smoothstep((2 - profile.gap_dist) / 1.2)
        return float(np.clip(s + _wobble(t), 0, 0.995))

    def p_person(self, cam_pos, cam_fwd, cam_up, t: float):
        f = cam_fwd / np.linalg.norm(cam_fwd)
        r = np.cross(f, cam_up)
        r /= np.linalg.norm(r)
        u = np.cross(r, f)
        tan_half = np.tan(np.deg2rad(self.fov_y_deg / 2))
        rel = self.victim_points - cam_pos
        depth = rel @ f
        visible = 0
        dirs, dists, idx = [], [], []
        for i, (d, v) in enumerate(zip(depth, rel)):
            if d <= 0.05:
                continue
            q = (v @ r) / (d * tan_half * self.aspect)
            o = (v @ u) / (d * tan_half)
            if abs(q) > 1 or abs(o) > 1:
                continue
            n = np.linalg.norm(v)
            dirs.append(v / n)
            dists.append(n)
            idx.append(i)
        if dirs:
            hits = self.world.raycast(cam_pos, np.array(dirs), 12.0, ignore_kind="victim")
            visible = int(np.sum(~(hits.t < np.array(dists) - 0.03)))
        frac = visible / len(self.victim_points)
        dist = float(np.linalg.norm(self.victim_points.mean(0) - cam_pos))
        conf = 0.03 + 0.95 * _smoothstep((frac - 0.05) / 0.25) * _smoothstep((3.2 - dist) / 1.6) + 0.6 * _wobble(t)
        return float(np.clip(conf, 0, 0.99)), frac, dist


def camera_pose(cfg, T_map_base):
    cam = cfg.sensors.camera
    p = transform_points(T_map_base, np.array([cam.xyz]))[0]
    R = T_map_base[:3, :3] @ rpy_to_matrix(0, np.deg2rad(cam.pitch_down_deg), 0)
    return p, R[:, 0], R[:, 2]


def ground_kind_ids():
    return {KIND_ID["ground"], KIND_ID["floor"]}
