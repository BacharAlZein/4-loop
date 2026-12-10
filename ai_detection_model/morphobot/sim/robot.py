"""Kinematic morphobot for the Python simulator.

Not a physics engine (the HTML sim already solves leg statics and wheel
contact); this model only needs to place the two LiDARs and the camera
correctly in 3-D for every mode, because that is what the mapping and
decision layers consume:

  * ground modes ride on the true terrain: four downward probes under the
    wheels give support height, pitch and roll (so crawling over the 10 cm
    blocks tilts the sensors exactly as it would on the robot)
  * crouch lowers base_link by 9.2 cm (0.535 -> 0.443 m overall height)
  * wheelie pitches the nose 30 deg up on the rear wheels
  * fly adds altitude; forward flight tilts the nose down 10 deg at 0.6 m/s
  * mode changes take the configured servo time, with speed forced to 0
  * scan manoeuvres: body nod (hip-pitch servos tilt the chassis 0..10 deg)
    and in-place yaw spins
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from morphobot.geometry import make_tf, rpy_to_matrix, wrap_angle

GROUND_MODES = ("drive", "crouch", "crawl", "wheelie")


@dataclass
class BodyState:
    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float

    def as_tuple(self):
        return (self.x, self.y, self.z, self.roll, self.pitch, self.yaw)

    def T(self):
        return make_tf(rpy_to_matrix(self.roll, self.pitch, self.yaw), [self.x, self.y, self.z])


class SimRobot:
    def __init__(self, cfg, world, x, y, yaw=0.0):
        self.cfg, self.world = cfg, world
        self.x, self.y, self.yaw = x, y, yaw
        self.mode = "drive"
        self.target_mode = "drive"
        self.transition_left = 0.0
        self.transition_total = 0.0
        self.prev_mode = "drive"
        self.v = 0.0
        self.z_fly = None         # absolute base_link height while in fly mode
        self.z_target = 0.0
        self.landing = False
        self.floor_z = 0.0
        self.yaw_rate = 0.0
        self.nod_enabled = False
        self.nod_amp = np.deg2rad(10.0)
        self.nod_period = 4.0
        self.t = 0.0
        self.body = BodyState(x, y, 0.454, 0.0, 0.0, yaw)
        self.body = self._compute_body()

    # ---------------------------------------------------------------- commands
    def command(self, mode: str, v: float, z_target: float | None = None, yaw_rate: float = 0.0):
        """mode: drive/crouch/crawl/wheelie/fly.  z_target: absolute base_link height in flight."""
        if mode != self.target_mode and self.transition_left <= 0 and not self.landing:
            self.prev_mode, self.target_mode = self.mode, mode
            if self.mode == "fly" and self.airborne:
                self.landing = True                # descend first, transform after touchdown
            elif mode != self.mode:
                self.transition_total = self.transition_left = self._switch_time(self.mode, mode)
        self.v_cmd = v
        if z_target is not None:
            self.z_target = z_target
        self.yaw_rate = yaw_rate

    def _switch_time(self, a, b):
        st = self.cfg.planning.switch_time_s
        if a == b:
            return 0.0
        key = f"{a}>{b}"
        if key in st:
            return float(st[key])
        if "wheelie" in (a, b):
            return 6.0
        return float(st.get(f"{a}>drive", 1.0)) + float(st.get(f"drive>{b}", 1.0))

    @property
    def settled(self):
        return self.transition_left <= 0 and self.mode == self.target_mode and not self.landing

    @property
    def airborne(self):
        return self.mode == "fly" and self.z_fly is not None and self.z_fly > self._ground_below() + self._bh("drive") + 0.02

    @property
    def flying(self):
        return self.airborne

    def _bh(self, mode):
        bh = vars(self.cfg.robot.base_height)
        return bh.get(mode, bh["drive"])

    def _ground_below(self):
        z0 = (self.z_fly if self.z_fly is not None else self.floor_z + 0.5)
        h = self.world.raycast(np.array([self.x, self.y, z0 - 0.3]), np.array([[0, 0, -1.0]]), 8.0)
        return float(z0 - 0.3 - h.t[0]) if np.isfinite(h.t[0]) else 0.0

    # ---------------------------------------------------------------- dynamics
    def step(self, dt: float):
        self.t += dt
        v_cmd = getattr(self, "v_cmd", 0.0)
        if self.transition_left > 0:
            self.transition_left -= dt
            v_cmd = 0.0
            if self.transition_left <= 0:
                if self.target_mode == "fly":
                    self.z_fly = self.body.z            # props at hover, still on the ground
                if self.mode == "fly" and self.target_mode != "fly":
                    self.z_fly = None
                self.mode = self.target_mode
        if self.mode == "fly" and self.transition_left <= 0 and self.z_fly is not None:
            if self.landing:
                v_cmd = 0.0
                g = self._ground_below()
                self.z_fly = max(self.z_fly - 0.3 * dt, g + self._bh("drive"))
                if self.z_fly <= g + self._bh("drive") + 1e-3 and abs(self.v) < 0.02:
                    self.floor_z = round(g / self.cfg.building.floor_height) * self.cfg.building.floor_height
                    self.landing = False
                    self.transition_total = self.transition_left = self._switch_time("fly", self.target_mode)
            else:
                err = self.z_target - self.z_fly
                self.z_fly += float(np.clip(err * 1.2, -0.45, 0.5)) * dt
        dv = np.clip(v_cmd - self.v, -0.8 * dt, 0.8 * dt)
        self.v += dv
        self.yaw = float(wrap_angle(self.yaw + self.yaw_rate * dt))
        self.x += self.v * np.cos(self.yaw) * dt
        self.y += self.v * np.sin(self.yaw) * dt
        self.body = self._compute_body()
        return self.body

    def _support(self):
        """Terrain height under the 4 wheels from downward probes into the true world."""
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        pts = []
        for fx in (0.3, -0.3):
            for fy in (0.28, -0.28):
                pts.append([self.x + c * fx - s * fy, self.y + s * fx + c * fy, self.floor_z + 0.30])
        pts = np.array(pts)
        hits = self.world.raycast(pts, np.tile([0, 0, -1.0], (4, 1)), 1.0)
        z = np.where(np.isfinite(hits.t), pts[:, 2] - hits.t, self.floor_z)
        z = np.maximum(z, self.floor_z - 0.05)
        front, rear = z[:2].mean(), z[2:].mean()
        left, right = z[[0, 2]].mean(), z[[1, 3]].mean()
        pitch = np.arctan2(rear - front, 0.6)          # REP-103: nose down positive
        roll = np.arctan2(left - right, 0.56)
        return z.mean(), pitch, roll

    def _compute_body(self):
        mode_now = self.mode
        h_now = self._bh(mode_now)
        if self.transition_left > 0 and self.target_mode != "fly":
            k = 1 - self.transition_left / max(self.transition_total, 1e-6)
            h_now = (1 - k) * self._bh(self.mode) + k * self._bh(self.target_mode)
        if self.mode == "fly" and self.z_fly is not None and self.airborne:
            pitch = np.deg2rad(10.0) * np.clip(self.v / 0.6, -1, 1)
            return BodyState(self.x, self.y, float(self.z_fly), 0.0, float(pitch), self.yaw)
        sup, pitch, roll = self._support()
        z = sup + h_now
        if self.mode == "fly" and self.z_fly is not None:
            z = max(z, self.z_fly)
        if self.mode == "wheelie" or (self.target_mode == "wheelie" and self.transition_left > 0):
            k = 1.0 if self.mode == "wheelie" else 1 - self.transition_left / max(self.transition_total, 1e-6)
            pitch = -np.deg2rad(self.cfg.robot.wheelie_pitch_deg) * k
        if self.nod_enabled and self.mode == "drive" and self.settled:
            pitch += self.nod_amp * 0.5 * (1 - np.cos(2 * np.pi * self.t / self.nod_period))
        return BodyState(self.x, self.y, float(z), float(roll), float(pitch), self.yaw)
