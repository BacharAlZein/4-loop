"""Planar EKF + altitude filter (report IV.2.1 "Unified state estimation").

State x = [x, y, yaw]  (map frame, REP-103), covariance P.

  predict  : wheel / leg odometry (d_forward, d_yaw)        x' = x (+) (ds, 0, dyaw)
  update   : ICP scan-to-keyframe pose        z = keyframe (+) icp    H = I
  update   : GNSS (outdoors only, projected to ENU, Eqs. 10-11)        H = [I2 0]

Altitude is filtered separately (it is observed by different sensors):
  ground   : z = floor_k + base_height(mode)         (wheel / leg kinematics)
  flight   : barometer (5 cm noise) fused with the FRONT LiDAR's straight-down
             ray, which is a 1 cm altimeter over a known floor
  floor    : k = round((z_baro - z_start) / 3.0)     (sim: "barometer +3 m")
Roll and pitch come straight from the flight controller's IMU attitude.
"""

from __future__ import annotations

import numpy as np

from morphobot.geometry import se2_compose, wrap_angle


class PlanarEKF:
    def __init__(self, x0, P0=None, q_forward=0.02, q_yaw=np.deg2rad(0.5)):
        self.x = np.array(x0, float)
        self.P = np.diag([0.05, 0.05, np.deg2rad(2)]) ** 2 if P0 is None else P0
        self.q_forward, self.q_yaw = q_forward, q_yaw

    def predict(self, ds: float, dyaw: float, extra_q: float = 0.0):
        th = self.x[2]
        self.x = se2_compose(self.x, (ds, 0.0, dyaw))
        F = np.array([[1, 0, -ds * np.sin(th)], [0, 1, ds * np.cos(th)], [0, 0, 1]])
        G = np.array([[np.cos(th), 0], [np.sin(th), 0], [0, 1]])
        Q = np.diag([(self.q_forward * abs(ds) + 1e-4 + extra_q) ** 2, (self.q_yaw * abs(dyaw) + 1e-4) ** 2])
        self.P = F @ self.P @ F.T + G @ Q @ G.T

    def update_pose(self, z, R):
        y = np.asarray(z, float) - self.x
        y[2] = wrap_angle(y[2])
        S = self.P + R
        K = self.P @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.x[2] = wrap_angle(self.x[2])
        self.P = (np.eye(3) - K) @ self.P
        return float(y @ np.linalg.solve(S, y))   # Mahalanobis distance^2 (for gating)

    def update_xy(self, z, sigma):
        H = np.array([[1, 0, 0], [0, 1, 0]], float)
        y = np.asarray(z, float) - self.x[:2]
        S = H @ self.P @ H.T + np.eye(2) * sigma ** 2
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(3) - K @ H) @ self.P


class AltitudeFilter:
    """1-D Kalman filter on the base_link height (map frame)."""

    def __init__(self, z0, floor_height=3.0):
        self.z, self.var = z0, 0.01 ** 2
        self.z_ground0 = None
        self.floor_height = floor_height

    def predict(self, dz=0.0, q=0.02):
        self.z += dz
        self.var += q ** 2

    def update(self, z_meas, sigma):
        k = self.var / (self.var + sigma ** 2)
        self.z += k * (z_meas - self.z)
        self.var *= (1 - k)

    def set(self, z, sigma=0.01):
        self.z, self.var = z, sigma ** 2

    def floor_index(self, z_baro_ground: float) -> int:
        return int(round(z_baro_ground / self.floor_height))
