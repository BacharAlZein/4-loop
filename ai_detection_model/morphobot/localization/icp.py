"""2-D point-to-line ICP for the TOP (horizontal) LiDAR.

Indoors the GNSS fix is lost after the doorway (sim: "ENTER · GNSS LOST ->
odometry + LiDAR + IMU").  The TOP LiDAR sees the walls and columns in a
horizontal slice, so consecutive scans can be registered to recover
(dx, dy, dyaw) -- the same idea as slam_toolbox / Cartographer 2-D, reduced to
scan-to-keyframe matching.

Point-to-line error (Censi, "An ICP variant using a point-to-line metric",
ICRA 2008), linearised around the current estimate (dx, dy, dth):

    e_i = n_i . (R(dth) p_i + t - q_i)
    J_i = [ n_x, n_y, n_i . (dR/dth p_i) ]
    delta = -(J^T J)^-1 J^T e

The returned covariance sigma^2 (J^T J)^-1 is large along directions the scene
does not constrain -- e.g. along a featureless corridor -- so the EKF then
trusts wheel odometry for that axis instead of the scan matcher.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree


def level_scan_points(scan, roll, pitch, band=0.15):
    """Project a TOP scan into the gravity-levelled plane and keep only wall-height returns.

    While the body nods (or crawls / kneels) the horizontal LiDAR plane tilts and
    starts hitting the floor and ceiling; those returns would corrupt a 2-D
    match, so points more than `band` above/below the sensor height are dropped.
    """
    from morphobot.geometry import rpy_to_matrix
    pts = scan.points_sensor()
    if len(pts) == 0:
        return pts[:, :2]
    R = rpy_to_matrix(roll, pitch, 0.0)
    lev = pts @ R.T
    keep = np.abs(lev[:, 2]) < band
    return lev[keep, :2]


def _normals(pts, k=5):
    tree = cKDTree(pts)
    _, idx = tree.query(pts, k=min(k, len(pts)))
    nrm = np.zeros_like(pts)
    for i, nb in enumerate(idx):
        q = pts[nb] - pts[nb].mean(0)
        _, _, vt = np.linalg.svd(q, full_matrices=False)
        nrm[i] = vt[-1]
    return tree, nrm


@dataclass
class IcpResult:
    pose: np.ndarray       # (dx, dy, dth) of source in reference frame
    cov: np.ndarray        # 3x3
    inlier_ratio: float
    rmse: float
    converged: bool


class PointToLineICP:
    def __init__(self, max_iter=25, max_corr=0.4, sigma=0.02, min_points=40):
        self.max_iter, self.max_corr, self.sigma, self.min_points = max_iter, max_corr, sigma, min_points
        self._ref = None

    def set_reference(self, ref_pts: np.ndarray):
        self._ref = ref_pts
        self._tree, self._nrm = _normals(ref_pts) if len(ref_pts) >= self.min_points else (None, None)

    def match(self, src: np.ndarray, guess=(0.0, 0.0, 0.0)) -> IcpResult | None:
        if self._tree is None or len(src) < self.min_points:
            return None
        x = np.array(guess, float)
        max_corr = self.max_corr
        for it in range(self.max_iter):
            c, s = np.cos(x[2]), np.sin(x[2])
            R = np.array([[c, -s], [s, c]])
            p = src @ R.T + x[:2]
            d, j = self._tree.query(p, distance_upper_bound=max_corr)
            ok = np.isfinite(d)
            if ok.sum() < self.min_points // 2:
                return None
            q, n, ps, srcs = self._ref[j[ok]], self._nrm[j[ok]], p[ok], src[ok]
            e = np.einsum("ij,ij->i", n, ps - q)
            dRp = np.stack([-s * srcs[:, 0] - c * srcs[:, 1], c * srcs[:, 0] - s * srcs[:, 1]], 1)
            J = np.stack([n[:, 0], n[:, 1], np.einsum("ij,ij->i", n, dRp)], 1)
            # robust (Huber) weights
            w = np.where(np.abs(e) < 0.05, 1.0, 0.05 / np.maximum(np.abs(e), 1e-9))
            H = J.T @ (J * w[:, None]) + 1e-6 * np.eye(3)
            delta = -np.linalg.solve(H, J.T @ (w * e))
            x += delta
            max_corr = max(0.1, max_corr * 0.85)
            if np.linalg.norm(delta[:2]) < 1e-4 and abs(delta[2]) < 1e-5:
                break
        rmse = float(np.sqrt(np.mean(e ** 2)))
        cov = self.sigma ** 2 * np.linalg.inv(H)
        return IcpResult(x, cov, float(ok.mean()), rmse, True)
