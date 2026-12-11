"""Small rigid-body helpers (REP-103 frames, ZYX Euler = yaw-pitch-roll)."""

from __future__ import annotations

import numpy as np


def rot_x(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """R = Rz(yaw) Ry(pitch) Rx(roll).  Positive pitch = nose DOWN (REP-103)."""
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def make_tf(R: np.ndarray, t) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def tf_from_xyz_rpy(xyz, rpy) -> np.ndarray:
    return make_tf(rpy_to_matrix(*rpy), xyz)


def transform_points(T: np.ndarray, pts: np.ndarray) -> np.ndarray:
    return pts @ T[:3, :3].T + T[:3, 3]


def wrap_angle(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def se2_compose(a, b):
    """a (+) b for (x, y, theta) tuples."""
    x, y, t = a
    c, s = np.cos(t), np.sin(t)
    return np.array([x + c * b[0] - s * b[1], y + s * b[0] + c * b[1], wrap_angle(t + b[2])])


def se2_inverse(a):
    x, y, t = a
    c, s = np.cos(t), np.sin(t)
    return np.array([-c * x - s * y, s * x - c * y, -t])


def se2_between(a, b):
    """Relative motion from pose a to pose b, expressed in a's frame."""
    return se2_compose(se2_inverse(a), b)


THREE_TO_ROS = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])
"""Rotation taking a three.js (x right/forward, y up, z toward viewer) vector into REP-103."""
