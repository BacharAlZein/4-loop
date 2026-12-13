"""Kinematics and mode transitions of the REAL robot (v1.6 kneel & flip), for showing it in Gazebo.

Geometry: models/morphobot_v16 (tools/export_v16.py, straight from morphobot-v3.1/robot.js). Joints and mode tree:
morphobot-v3.1/sim.js NODES, unchanged:

    drive (J1 0, J2 90) ── kneel (J1 = fx 90, J2 90) ── flipped (fx 90, 0) ── flat (0, 0) ── spun (props up) ── air
      ├── crouch (J1 = fx 60, J2 90)
      └── gait / crawl (creep gait: stance splay fx 24, roll 60; one foot up at a time, gait.js CRAWL)

J1 = hip pitch (fore/aft swing), J2 = roll (90 = wheel, 0 = thruster). Servos move at P.servoRate = 120 deg/s [A];
thrust ramps at 0.6 / s to the hover throttle 0.55 [A]; flight altitude ramps as in sim.js. The body height is set
so the lowest support (a tyre or one of the 4 landing feet) touches the floor, as v3.1 does.

The real robot's pose is a pure function of (base x, y, floor z, yaw) + (joints, altitude): part_poses() returns
the Gazebo world pose of every part. Nothing here feeds the AI: the parts are invisible to the robot's own camera
and LiDARs (visibility flags, tools/make_demo_world.py).
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

MODEL = Path(__file__).resolve().parents[1] / "models" / "morphobot_v16"
META = json.loads((MODEL / "parts.json").read_text()) if (MODEL / "parts.json").exists() else None
P = META["P"] if META else {"ax": 0.215, "zy": 0.07, "zr": 0.03, "L": 0.235, "wheelR": 0.2, "wheelMid": 0.031,
                            "propR": 0.1778, "servoRate": 120}
LEGS = META["legs"] if META else [{"name": n, "fx": fx, "side": s} for n, fx, s in
                                  (("FL", 1, 1), ("FR", 1, -1), ("RL", -1, 1), ("RR", -1, -1))]
FOOT = [(x, -0.22, z) for x in (-0.12, 0.12) for z in (-0.07, 0.07)]      # robot.js PAD: landing feet
HOVER, THR_RATE = 0.55, 0.6                                               # morph.js P.hover [A], sim.js
K = 90.0                                                                  # kneel swing (sim.js)
CRAWL = {"splay": 24, "amp": 12, "roll0": 60, "lift": 35, "duty": 0.85, "cycle": 3.5}
GAIT_OFFSET = [0.25, 0.75, 0.0, 0.5]                                      # FL, FR, RL, RR

NODES = {
    "drive": (None, lambda i: (0.0, 90.0), 0.0),
    "crouch": ("drive", lambda i: (LEGS[i]["fx"] * 60.0, 90.0), 0.0),
    "gait": ("drive", lambda i: (LEGS[i]["fx"] * CRAWL["splay"], CRAWL["roll0"]), 0.0),
    "kneel": ("drive", lambda i: (LEGS[i]["fx"] * K, 90.0), 0.0),
    "flipped": ("kneel", lambda i: (LEGS[i]["fx"] * K, 0.0), 0.0),
    "flat": ("flipped", lambda i: (0.0, 0.0), 0.0),
    "spun": ("flat", lambda i: (0.0, 0.0), HOVER),
    "air": ("spun", lambda i: (0.0, 0.0), HOVER),
}
STEP_MSG = {   # sim.js STEP_MSG
    ("drive", "kneel"): "KNEELING: WHEELS ROLL OUT, BODY ONTO ITS FEET",
    ("kneel", "drive"): "STANDING UP: WHEELS ROLL IN",
    ("kneel", "flipped"): "FLIPPING ARMS: WHEELS IN THE AIR",
    ("flipped", "kneel"): "FLIPPING ARMS BACK TO WHEELS",
    ("flipped", "flat"): "SWINGING ARMS LEVEL: PROPS FLAT",
    ("flat", "flipped"): "SWINGING ARMS DOWN",
    ("flat", "spun"): "SPINNING UP ON ITS FEET",
    ("spun", "flat"): "SPINNING DOWN",
    ("spun", "air"): "TAKING OFF",
    ("air", "spun"): "LANDING ON ITS FEET",
    ("drive", "crouch"): "CROUCHING: WHEELS ROLL OUT, BODY DROPS",
    ("crouch", "drive"): "STANDING UP: WHEELS ROLL IN",
    ("drive", "gait"): "LOCKING WHEELS: LEGS TO THE CRAWL STANCE",
    ("gait", "drive"): "LEGS BACK: WHEELS FREE",
}


def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1.0]])


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])


def _t(x, y, z):
    m = np.eye(4)
    m[:3, 3] = (x, y, z)
    return m


C = _rx(math.pi / 2)              # three.js robot frame (x fwd, y up, z side) -> Gazebo (x fwd, y left, z up)


class State:
    def __init__(self):
        self.node = "drive"
        self.j1 = [0.0] * 4
        self.j2 = [90.0] * 4
        self.thr = 0.0
        self.alt = 0.0            # m above the take-off floor (flight)
        self.phi = 0.0            # crawl gait phase
        self.msg = "DRIVE"

    def copy(self):
        s = State()
        s.__dict__.update({k: (list(v) if isinstance(v, list) else v) for k, v in self.__dict__.items()})
        return s


def leg_frames(st: State):
    """Per leg, the roll-part frame (three.js robot frame) and the yaw-part frame."""
    out = []
    for i, lg in enumerate(LEGS):
        fx, side = lg["fx"], lg["side"]
        yaw = _t(fx * P["ax"], 0, side * P["zy"]) @ _rz(math.radians(st.j1[i]))
        roll = yaw @ _t(0, 0, side * P["zr"]) @ _rx(side * math.radians(st.j2[i]))
        out.append((yaw, roll))
    return out


def ground_height(st: State):
    """Height of the robot frame above the floor so that its lowest support touches it."""
    low = min(f[1] for f in FOOT)
    for lg, (yaw, roll) in zip(LEGS, leg_frames(st)):
        a = roll[:3, 1]                                  # wheel axis
        for s in (0.002, 0.06):                          # the two edges of the tread
            c = (roll @ np.array([0, s, lg["side"] * P["L"], 1.0]))[:3]
            low = min(low, c[1] - P["wheelR"] * math.sqrt(max(0.0, 1 - a[1] ** 2)))
    return -low


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1.0]])


def part_mats(st: State, x, y, z_floor, yaw, pitch=0.0, roll=0.0, lift=None):
    """{part: 4x4 world matrix} (Gazebo frame). pitch / roll: body tilt over uneven ground (Gazebo y / x axes,
    after yaw). lift: robot-frame height above z_floor (default: lowest support on a flat floor + altitude)."""
    h = ground_height(st) + st.alt if lift is None else lift
    base = _t(x, y, z_floor) @ _rz_gz(yaw) @ _ry(pitch) @ _rx(roll) @ C @ _t(0, h, 0)
    out = {"body": base}
    for lg, (yf, rf) in zip(LEGS, leg_frames(st)):
        out["yaw_" + lg["name"]] = base @ yf
        out["roll_" + lg["name"]] = base @ rf
        # prop plane, coaxial with this leg's wheel: the left/right mirror of robot.js is baked into the exported
        # vertices, so the hub is at z = side * L in the roll part's own frame (FR / RR: -L)
        out["disc_" + lg["name"]] = base @ rf @ _t(0, 0.05, lg["side"] * P["L"]) @ _rx(-math.pi / 2)
    return out


def part_poses(st: State, x, y, z_floor, yaw, pitch=0.0, roll=0.0, lift=None, mats=None):
    """{part: (x, y, z, qw, qx, qy, qz)} in Gazebo world coordinates; prop discs only while thrusting."""
    mats = mats or part_mats(st, x, y, z_floor, yaw, pitch, roll, lift)
    poses = {}
    for k, m in mats.items():
        poses[k] = _pose(m) if not k.startswith("disc_") or st.thr > 0.05 else (x, y, -50.0, 1.0, 0, 0, 0)
    return poses


def _rz_gz(a):
    return _rz(a)                                         # yaw about Gazebo z (the matrix form is the same)


def _pose(m):
    R = m[:3, :3]
    qw = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    if qw > 1e-6:
        qx, qy, qz = (R[2, 1] - R[1, 2]) / (4 * qw), (R[0, 2] - R[2, 0]) / (4 * qw), (R[1, 0] - R[0, 1]) / (4 * qw)
    else:                                                 # 180 deg rotations
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        r = math.sqrt(max(0.0, 1 + R[i, i] - R[j, j] - R[k, k]))
        q = [0.0, 0.0, 0.0]
        q[i] = r / 2
        q[j] = (R[j, i] + R[i, j]) / (2 * r)
        q[k] = (R[k, i] + R[i, k]) / (2 * r)
        qw = (R[k, j] - R[j, k]) / (2 * r)
        qx, qy, qz = q
    return (float(m[0, 3]), float(m[1, 3]), float(m[2, 3]), float(qw), float(qx), float(qy), float(qz))


# ------------------------------------------------------------------------------------------------ mode changes
def _ancestors(n):
    a = []
    while n:
        a.append(n)
        n = NODES[n][0]
    return a


def _next(cur, goal):
    if cur == goal:
        return None
    if cur in _ancestors(goal):
        n = goal
        while NODES[n][0] != cur:
            n = NODES[n][0]
        return n
    return NODES[cur][0]


def _approach(v, t, rate, dt):
    return v + max(-rate * dt, min(rate * dt, t - v))


def transition(st: State, goal: str, dt=0.05, alt=0.6, max_s=30.0):
    """Walk the mode tree from st.node to goal at the real servo rate: a list of (State, message) frames, dt apart.
    alt: flight altitude when the goal is 'air' (m above the take-off floor)."""
    frames = []
    st = st.copy()
    t = 0.0
    while st.node != goal and t < max_s:
        nxt = _next(st.node, goal)
        _, pose, thr_t = NODES[nxt]
        alt_t = alt if nxt == "air" else 0.0
        msg = STEP_MSG.get((st.node, nxt), nxt.upper())
        while t < max_s:
            done = True
            for i in range(4):
                k, r = pose(i)
                st.j1[i] = _approach(st.j1[i], k, P["servoRate"], dt)
                st.j2[i] = _approach(st.j2[i], r, P["servoRate"], dt)
                done &= abs(st.j1[i] - k) < 0.3 and abs(st.j2[i] - r) < 0.3
            st.thr = _approach(st.thr, thr_t, THR_RATE, dt)
            done &= abs(st.thr - thr_t) < 0.03
            if st.thr > 0.9 * HOVER or alt_t == 0.0:
                st.alt = max(0.0, _approach(st.alt, alt_t, 0.06 + 0.5 * min(1.0, abs(alt_t - st.alt) / 0.3), dt))
            done &= abs(st.alt - alt_t) < 0.01
            st.msg = msg
            frames.append(st.copy())
            t += dt
            if done:
                break
        st.node = nxt
    st.msg = {"drive": "DRIVE", "crouch": "CROUCH", "gait": "CRAWL", "air": "FLYING"}.get(st.node, st.node.upper())
    return frames, st


def crawl_step(st: State, dt):
    """Advance the creep gait (gait.js, simplified): stance legs sweep back, one leg at a time swings forward with
    its foot lifted (outward roll), order RL -> FL -> RR -> FR."""
    st = st.copy()
    st.phi = (st.phi + dt / CRAWL["cycle"]) % 1.0
    for i, lg in enumerate(LEGS):
        u = (st.phi - GAIT_OFFSET[i]) % 1.0
        base = lg["fx"] * CRAWL["splay"]
        if u < CRAWL["duty"]:                                  # stance: sweep back
            st.j1[i] = base + CRAWL["amp"] * (1 - 2 * u / CRAWL["duty"])
            st.j2[i] = CRAWL["roll0"]
        else:                                                  # swing: lift and bring forward
            w = (u - CRAWL["duty"]) / (1 - CRAWL["duty"])
            st.j1[i] = base + CRAWL["amp"] * (-1 + 2 * w)
            st.j2[i] = CRAWL["roll0"] - CRAWL["lift"] * math.sin(math.pi * w)
    st.msg = "CRAWL: ONE FOOT UP, WHEELS LOCKED"
    return st
