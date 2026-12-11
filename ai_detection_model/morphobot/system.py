"""MorphobotStack: one 10 Hz tick of the full autonomy pipeline.

    LiDAR TOP  ─┐                      ┌─> voxel map ─> multi-level map ─> heatmaps ─> planner
    LiDAR FRONT ┼─> localisation ─> poses
    odom / IMU ─┤   (ICP + EKF,        └─> FRONT profile ─┐
    baro / GNSS ┘    altitude filter)                     ├─> decide() ─> MissionFSM ─> Command
    camera ─> TerrainNet P(imp) ─> TemporalGate ──────────┤
    camera ─> person detector P(person) ─> TemporalGate ──┘

Framework-agnostic: the Python simulator calls `step()` directly; the ROS 2
nodes in ros2_ws/ call the same objects from their subscription callbacks.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from morphobot.decision.mission import MissionFSM
from morphobot.decision.profile import FloorProfile, analyse_profile, profile_from_scan
from morphobot.decision.rules import decide
from morphobot.decision.safety import SafetySupervisor
from morphobot.decision.temporal import TemporalGate
from morphobot.geometry import make_tf, rpy_to_matrix, se2_between, se2_compose
from morphobot.localization.ekf import AltitudeFilter, PlanarEKF
from morphobot.localization.icp import PointToLineICP, level_scan_points
from morphobot.mapping.multilevel import MultiLevelMap
from morphobot.mapping.voxel_map import VoxelMap
from morphobot.planning.planner import MultiModalPlanner
from morphobot.sim.sensors import Lidar2D


@dataclass
class Telemetry:
    t: float
    pose: tuple            # x, y, yaw, z (estimate)
    roll: float
    pitch: float
    floor: int
    state: str
    stage: int
    action: str
    p_imp_raw: float | None
    p_imp: float | None
    p_person_raw: float
    p_person: float
    h_obs: float
    gap: float | None
    opening: float | None
    icp_used: bool
    gnss_used: bool
    cmd_mode: str
    cmd_v: float


class MorphobotStack:
    def __init__(self, cfg, x0, y0, yaw0=0.0):
        self.cfg = cfg
        L = cfg.sensors.lidar
        # mount transforms only (no ray casting happens here)
        self.T_base_top = Lidar2D("top", L.top.xyz, L.top.rpy).T_base_sensor
        self.T_base_front = Lidar2D("front", L.front.xyz, L.front.rpy).T_base_sensor
        self.ekf = PlanarEKF([x0, y0, yaw0])
        self.alt = AltitudeFilter(cfg.robot.base_height.drive, cfg.building.floor_height)
        self.icp = PointToLineICP()
        self.kf_pose = None
        self.kf_z = None
        self.vm = VoxelMap(cfg.mapping)
        self.floor_profile = FloorProfile()
        d = cfg.decision
        self.imp_gate = TemporalGate(d.impassable_gate, d.ema_alpha, d.confirm_frames, d.release_hysteresis)
        self.person_gate = TemporalGate(d.person_gate, d.ema_alpha, d.confirm_frames, d.release_hysteresis)
        self.safety = SafetySupervisor(cfg)
        self.fsm = MissionFSM(cfg, start_x=x0, door_x=cfg.mission.door_x)
        self.last_cmd_v = 0.0
        self.roll = self.pitch = 0.0
        self.mlm = None
        self.plans = []
        self.pf = None

    # ------------------------------------------------------------------ helpers
    @property
    def pose(self):
        x, y, yaw = self.ekf.x
        return float(x), float(y), float(yaw), float(self.alt.z)

    def T_map_base(self):
        x, y, yaw, z = self.pose
        return make_tf(rpy_to_matrix(self.roll, self.pitch, yaw), [x, y, z])

    def _support_z(self, x):
        hs = [self.floor_profile.height_at(x + dx) for dx in (0.3, -0.3)]
        hs = [h for h in hs if h is not None and abs(h - self.fsm.floor_ref) < 0.4]
        return float(np.mean(hs)) if hs else self.fsm.floor_ref

    # ------------------------------------------------------------------ localisation
    def _localise(self, dt, odom, top_scan, front_scan, baro, gnss, robot_mode, flying, speed=0.0):
        self.roll, self.pitch = odom.roll, odom.pitch
        if odom.source == "none":       # flight: no wheels -> flight-controller velocity estimate
            self.ekf.predict(speed * dt, odom.d_yaw, extra_q=0.02 * abs(speed) * dt + 0.001)
        else:
            self.ekf.predict(odom.d_forward, odom.d_yaw, extra_q=0.01 * abs(odom.d_forward) if odom.source == "legs" else 0.0)

        gnss_used = False
        if gnss is not None:
            self.ekf.update_xy(gnss, self.cfg.sensors.gnss_noise_m * 0.3)
            gnss_used = True

        icp_used = False
        pts = level_scan_points(top_scan, self.roll, self.pitch)
        pose_now = self.ekf.x.copy()
        # While climbing or descending the horizontal slice moves through sloped
        # rubble whose faces sit at different x at different heights; matching
        # such slices biases x.  Skip ICP during vertical motion and re-key after.
        vertical = flying and self.fsm.cfg_mode == "fly" and abs((self.fsm.fly_z or self.alt.z) - self.alt.z) > 0.05
        vertical = vertical or (self.fsm.state == "land")
        if vertical:
            self.kf_pose = None
        elif self.kf_pose is None:
            self.icp.set_reference(pts)
            self.kf_pose, self.kf_z = pose_now.copy(), self.alt.z
        else:
            guess = se2_between(self.kf_pose, pose_now)
            res = self.icp.match(pts, guess)
            if res is not None and res.inlier_ratio > 0.5 and res.rmse < 0.05:
                z = se2_compose(self.kf_pose, res.pose)
                c, s = np.cos(self.kf_pose[2]), np.sin(self.kf_pose[2])
                Rk = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
                R = Rk @ res.cov @ Rk.T + np.diag([0.01, 0.01, np.deg2rad(0.5)]) ** 2
                if self.ekf.update_pose(z, R) < 16.0:
                    icp_used = True
            moved = np.hypot(*(self.ekf.x[:2] - self.kf_pose[:2]))
            turned = abs(np.arctan2(np.sin(self.ekf.x[2] - self.kf_pose[2]), np.cos(self.ekf.x[2] - self.kf_pose[2])))
            if moved > 0.4 or turned > 0.3 or abs(self.alt.z - self.kf_z) > 0.25 or res is None or res.inlier_ratio < 0.6:
                self.icp.set_reference(pts)
                self.kf_pose, self.kf_z = self.ekf.x.copy(), self.alt.z

        # altitude
        if not flying:
            # Non-recursive ground altimeter: in the current FRONT scan the lowest
            # up-facing returns within 1.5 m are the floor, whose height is the
            # known floor_ref.  (Estimating z from the accumulated floor profile
            # instead feeds the estimate back into itself and drifts upward
            # while crawling over blocks.)
            z_meas = self._ground_altimeter(front_scan)
            if z_meas is None:
                bh = vars(self.cfg.robot.base_height).get(robot_mode, self.cfg.robot.base_height.drive)
                z_meas = self.fsm.floor_ref + bh
            self.alt.set(z_meas, 0.01)
        else:
            self.alt.predict(0.0, q=0.08)
            self.alt.update(baro, self.cfg.sensors.baro_noise_m)
            down = int(round(3 * np.pi / 2 / (2 * np.pi / len(front_scan.angles))))
            r = front_scan.ranges[down]
            if np.isfinite(r):
                fh = self.cfg.building.floor_height
                cands = [g + r * np.cos(self.pitch) for g in (self.fsm.floor_ref, self.fsm.floor_ref + fh,
                                                              self.fsm.floor_ref - fh)]
                zl = min(cands, key=lambda c: abs(c - self.alt.z))
                if abs(zl - self.alt.z) < 0.3:       # reject returns from rubble below
                    self.alt.update(zl, 0.015)
        return icp_used, gnss_used

    def _ground_altimeter(self, front_scan):
        from morphobot.decision.profile import estimate_normal_class
        R = rpy_to_matrix(self.roll, self.pitch, 0.0)          # gravity-aligned, heading frame
        pts = front_scan.points_sensor()
        if len(pts) < 10:
            return None
        Rm = R @ self.T_base_front[:3, :3]
        rel = pts @ Rm.T                                       # sensor -> point, levelled
        ok = np.ones(len(rel), bool)
        cls = estimate_normal_class(rel[:, 0], rel[:, 2], ok)
        m = (cls == 1) & (np.abs(rel[:, 0]) < 1.5) & (rel[:, 2] < -0.2)
        if m.sum() < 5:
            return None
        floor_rel = np.percentile(rel[m, 2], 10)              # sensor height above the floor (negative)
        sensor_offset_z = (R @ self.T_base_front[:3, 3])[2]
        return self.fsm.floor_ref - floor_rel - sensor_offset_z

    # ------------------------------------------------------------------ tick
    def step(self, t, dt, *, top_scan, front_scan, odom, baro, gnss, p_imp_raw, p_person_raw,
             robot_mode, settled, flying, battery_frac, speed):
        icp_used, gnss_used = self._localise(dt, odom, top_scan, front_scan, baro, gnss, robot_mode, flying, speed)

        Tb = self.T_map_base()
        T_top, T_front = Tb @ self.T_base_top, Tb @ self.T_base_front
        self.vm.insert_scan(top_scan, T_top)
        self.vm.insert_scan(front_scan, T_front)

        x, y, yaw, z = self.pose
        fref = self.fsm.floor_ref
        ps = profile_from_scan(front_scan, T_front, yaw, fref)
        pts_abs = np.stack([x + 0.2 * np.cos(yaw) + ps.dx * np.cos(yaw), np.zeros_like(ps.dx), ps.y + fref], 1)
        self.floor_profile.update(pts_abs[ps.hit], ps.ncls[ps.hit], fref, heading_axis=0)
        bh = vars(self.cfg.robot.base_height).get(robot_mode, self.cfg.robot.base_height.drive)
        support = max(0.0, z - fref - bh) if not flying else 0.0
        pf = analyse_profile(ps, self.cfg.decision, self.cfg.robot, support_h=support,
                             ceiling_h=self.cfg.building.ceiling_clear)
        upper = None
        if flying:
            ps_up = profile_from_scan(front_scan, T_front, yaw, fref + self.cfg.building.floor_height)
            upper = analyse_profile(ps_up, self.cfg.decision, self.cfg.robot, 0.0, self.cfg.building.ceiling_clear)
        self.pf = pf

        p_imp = self.imp_gate.update(p_imp_raw)
        p_person = self.person_gate.update(p_person_raw)
        dec = decide(pf, p_imp, p_person, self.cfg.decision, self.cfg.robot)

        need_open = self.cfg.robot.footprint_len + 2 * self.cfg.decision.open_margin
        safety_inputs = dict(
            speed=speed, tilt_deg=float(np.degrees(max(abs(self.roll), abs(self.pitch)))),
            battery_frac=battery_frac, top_ranges=top_scan.ranges,
            opening_ok=self._opening_ok(need_open),
            p_imp_latched=self.imp_gate.latched or (p_imp is not None and p_imp >= self.cfg.decision.impassable_gate),
            lidar_h=pf.h_obs if pf.obstacle else self._last_h, flight_energy_wh=self._flight_energy_wh())
        if pf.obstacle:
            self._last_h = pf.h_obs
        cmd = self.fsm.step(t, dt, pose=(x, y, yaw, z), v=speed, settled=settled, flying=flying, pf=pf,
                            upper_pf=upper, decision=dec, floor_profile=self.floor_profile,
                            safety_inputs=safety_inputs, safety=self.safety)
        self.last_cmd_v = cmd.v
        tel = Telemetry(t, (x, y, yaw, z), self.roll, self.pitch, int(round(fref / self.cfg.building.floor_height)),
                        self.fsm.state, self.fsm.stage, dec.action, p_imp_raw, p_imp, p_person_raw, p_person,
                        pf.h_obs, pf.gap, pf.opening.length if pf.opening else None, icp_used, gnss_used,
                        cmd.mode, cmd.v)
        return cmd, tel, dec

    _last_h = 0.0
    _opening_seen = False

    def _opening_ok(self, need):
        pf = self.pf
        if pf is not None and pf.opening is not None and pf.opening.length >= need:
            self._opening_seen = True
        return self._opening_seen

    def _flight_energy_wh(self):
        p = self.cfg.planning
        fh = self.cfg.building.floor_height
        t = 2 * p.switch_time_s["drive>fly"] + (fh + 0.7) / 0.4 + 4.0 / p.speed_m_s.fly + 8.0 + 1.2 / 0.3
        return t * p.power_w.fly / 3600.0

    # ------------------------------------------------------------------ global map / plan
    def build_map(self, levels=(0, 1)):
        self.mlm = MultiLevelMap(self.vm, self.cfg, levels)
        return self.mlm

    def plan_to(self, goal_xy, goal_level, **kw):
        if self.mlm is None:
            self.build_map()
        x, y, _, _ = self.pose
        planner = MultiModalPlanner(self.mlm, self.cfg, roi=self.cfg.mission.roi)
        fh = self.cfg.building.floor_height
        flying = self.fsm.cfg_mode == "fly"
        # in the air, plan from the level the robot is currently above
        level = int(np.clip(np.floor((self.alt.z - 0.2) / fh), 0, len(self.mlm.levels) - 1)) if flying             else int(round(self.fsm.floor_ref / fh))
        kw.setdefault("start_mode", "fly" if flying else "drive")
        return planner.plan((x, y), level, goal_xy, goal_level, **kw), planner
