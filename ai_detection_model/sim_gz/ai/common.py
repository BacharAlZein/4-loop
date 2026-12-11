"""Shared definitions for the new-design AI (Gazebo dataset, 2x Airy LiDAR + front RGB camera).

Everything that more than one script needs lives here: paths, the building-level train/val/test split,
the camera model (to project LiDAR points and survivors into the image) and LiDAR loading.

Frames
    world  Gazebo world frame (x east along the building, z up)
    base   robot frame: x forward, y left, z up, origin at the chassis centre (0.30 m above the floor
           in ground configuration); the captured LiDAR clouds are already in this frame
    cam    camera frame (Gazebo convention): x along the optical axis, y left, z up
"""

from __future__ import annotations

import json
import math
from functools import lru_cache
from pathlib import Path

import numpy as np

SIM_GZ = Path(__file__).resolve().parents[1]           # .../ai_detection_model/sim_gz
ROOT = SIM_GZ.parent                                    # .../ai_detection_model
DATA = ROOT / "data" / "sim_gz"                         # s<seed>/{images,labels,lidar}, building_s<seed>.json
INDEX = DATA / "index"
OUT = ROOT / "outputs"

# Buildings, not frames, are split: a test building is never seen in training (capture_all.sh).
VAL_SEEDS = set(range(132, 136))
TEST_SEEDS = set(range(136, 140))


def split_of(seed: int) -> str:
    if seed in TEST_SEEDS:
        return "test"
    if seed in VAL_SEEDS:
        return "val"
    return "train"


# --- robot geometry (sim_gz/models/morphobot_airy/model.sdf) ---------------------------------------------------
BASE_Z = 0.30                     # chassis centre above the floor
LIDAR_Z = 0.1065
CAM_T = np.array([0.21, 0.0, 0.02])
CAM_PITCH = 0.1187                # nose down
W, H, HFOV = 640, 360, 1.68
FX = FY = (W / 2) / math.tan(HFOV / 2)
CX, CY = W / 2, H / 2
SLAB = 3.2                        # floor-1 surface height (make_world.py: FLOOR_H + SLAB_T)
# The LiDARs see the robot's own wheels and arms; drop returns inside this box (base frame).
SELF_BOX = (-0.52, 0.52, -0.34, 0.34, -0.40, 0.16)

_cp, _sp = math.cos(CAM_PITCH), math.sin(CAM_PITCH)
R_BASE_CAM = np.array([[_cp, 0, _sp], [0, 1, 0], [-_sp, 0, _cp]])   # camera axes expressed in the base frame


def base_to_cam(p: np.ndarray) -> np.ndarray:
    return (np.asarray(p, np.float64).reshape(-1, 3) - CAM_T) @ R_BASE_CAM


def project(p_base: np.ndarray):
    """Base-frame points [N,3] -> pixel u, v and depth along the optical axis (depth <= 0: behind the camera)."""
    c = base_to_cam(p_base)
    d = c[:, 0]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = CX - FX * c[:, 1] / d
        v = CY - FY * c[:, 2] / d
    return u, v, d


def pixel_ray_base(u: float, v: float) -> np.ndarray:
    """Unit ray (base frame) through pixel (u, v), starting at the camera."""
    r = np.array([1.0, -(u - CX) / FX, -(v - CY) / FY])
    r = R_BASE_CAM @ r
    return r / np.linalg.norm(r)


def world_to_base(p_world: np.ndarray, pose) -> np.ndarray:
    """pose = [x, y, z, yaw] of the chassis centre (robot level: roll = pitch = 0 in ground mode)."""
    x, y, z, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    d = np.asarray(p_world, np.float64).reshape(-1, 3) - (x, y, z)
    return np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], d[:, 2]], 1)


def base_to_world(p_base: np.ndarray, pose) -> np.ndarray:
    x, y, z, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    p = np.asarray(p_base, np.float64).reshape(-1, 3)
    return np.stack([x + c * p[:, 0] - s * p[:, 1], y + s * p[:, 0] + c * p[:, 1], z + p[:, 2]], 1)


def load_lidar(path, which=("top", "bottom"), self_filter=True) -> np.ndarray:
    """Merged cloud [N,3] float32 in the base frame (both Airy units by default)."""
    z = np.load(path)
    pts = np.concatenate([z[k][:, :3].astype(np.float32) for k in which])
    return clean_cloud(pts, self_filter)


def clean_cloud(pts: np.ndarray, self_filter=True) -> np.ndarray:
    """Drop non-finite returns and the robot's own body (SELF_BOX). Every live cloud must go through this too:
    the networks were trained on clouds without the robot's wheels and arms in them."""
    pts = pts[np.isfinite(pts).all(1)]
    if self_filter:
        x0, x1, y0, y1, z0, z1 = SELF_BOX
        inside = (pts[:, 0] > x0) & (pts[:, 0] < x1) & (pts[:, 1] > y0) & (pts[:, 1] < y1) & (pts[:, 2] > z0) & (pts[:, 2] < z1)
        pts = pts[~inside]
    return pts


@lru_cache(maxsize=64)
def load_truth(seed: int) -> dict:
    p = DATA / f"building_s{seed}.json"
    if not p.exists():
        p = SIM_GZ / "worlds" / f"building_s{seed}.json"
    return json.loads(p.read_text())


def person_centre(q: dict) -> np.ndarray:
    """World position of a survivor's body centre (x, y from the ground truth; z half way up the body)."""
    return np.array([q["x"], q["y"], q["z"] + 0.5 * q["height_above_floor"]])


def load_index(split: str) -> list[dict]:
    p = INDEX / f"{split}.json"
    if not p.exists():
        raise FileNotFoundError(f"{p} missing: run  python sim_gz/ai/build_index.py")
    return json.loads(p.read_text())


def seed_everything(seed: int = 0):
    import random

    random.seed(seed)
    np.random.seed(seed)
    try:
        import torch

        torch.manual_seed(seed)
    except ImportError:
        pass
