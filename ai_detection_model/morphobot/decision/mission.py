"""Rescue-mission state machine (port of the HTML sim's `Rg()` + FYP2 additions).

Stages are the sim's twelve, so logs line up with the HTML timeline:

   0 STREET · GNSS FIX            6 AI >= 85 % · OPENING ABOVE
   1 ENTER · GNSS LOST            7 TRANSFORM · FLY UP
   2 LIDAR: LOW BEAM -> CROUCH    8 LIDAR: FLAT FLOOR · LAND
   3 STAND UP · DRIVE ON          9 WALL + LOW CEILING -> SCOUT
   4 LIDAR: ROUGH -> CRAWL       10 PERSON DETECTED >= 80 %
   5 BACK TO WHEELS              11 REPORT TO BASE

Additions over the sim (all FYP1-report requirements):
  * scan3d   -- at every stop before a mode change the robot sweeps its FRONT
               (vertical) LiDAR +-40 deg in yaw, turning it into a 3-D scanner
               for the obstacle ahead; at the top of the climb it spins 360 deg
  * safety   -- the take-off only proceeds when every SafetySupervisor check
               passes (stationary, tilt, battery, prop clearance, opening,
               latched P(imp), LiDAR-confirmed height); otherwise it holds
  * the decision uses the temporally gated P(imp) / P(person), not raw frames
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from morphobot.geometry import wrap_angle

STAGE = {"street": 0, "enter": 1, "overhang": 2, "crouch": 2, "stand": 3, "rough": 4, "crawl": 4,
         "wheels": 5, "blocked": 6, "align": 6, "preflight": 6, "lift": 7, "spin_top": 7, "cross": 7,
         "land": 8, "search": 8, "scout0": 9, "scout": 9, "found": 10, "report": 11}
STAGE_LABELS = ["STREET · GNSS FIX", "ENTER · GNSS LOST", "LIDAR: LOW BEAM -> CROUCH", "STAND UP · DRIVE ON",
                "LIDAR: ROUGH -> CRAWL", "BACK TO WHEELS", "AI >= 85 % · OPENING ABOVE", "TRANSFORM · FLY UP",
                "LIDAR: FLAT FLOOR · LAND", "WALL + LOW CEILING -> SCOUT", "PERSON DETECTED >= 80 %",
                "REPORT TO BASE"]


@dataclass
class Command:
    mode: str
    v: float
    z_target: float | None = None
    yaw_rate: float = 0.0
    nod: bool = False


@dataclass
class MissionFSM:
    cfg: object
    start_x: float
    door_x: float
    state: str = "street"
    t_state: float = 0.0
    cfg_mode: str = "drive"
    floor_ref: float = 0.0
    stage: int = 0
    under: bool = False
    align_x: float = 0.0
    land_x: float = 0.0
    sweep: list = field(default_factory=list)
    sweep_after: str | None = None
    events: list = field(default_factory=list)
    report: dict = field(default_factory=dict)
    last_checks: list = field(default_factory=list)

    def _go(self, s, t, msg=""):
        self.events.append((round(t, 2), self.state, s, msg))
        self.state, self.t_state = s, 0.0
        self.stage = max(self.stage, STAGE.get(s, self.stage))

    def _start_sweep(self, yaw, then, t, amp_deg=40.0, full=False):
        a = np.deg2rad(amp_deg)
        self.sweep = ["full"] if full else [yaw + a, yaw - a, yaw]
        self.sweep_after = then
        self.sweep_acc = 0.0
        self._go("scan3d", t, f"3-D scan: {'360' if full else '+-%d' % amp_deg} deg yaw sweep")

    def step(self, t, dt, *, pose, v, settled, flying, pf, upper_pf, decision, floor_profile,
             safety_inputs=None, safety=None) -> Command:
        d = self.cfg.decision
        x, yaw = pose[0], pose[2]
        self.t_state += dt
        a = 0.0
        stopped = abs(v) < 0.01

        def cruise():
            """sim c(): pick the next transition or a cruise speed."""
            if not settled:
                return 0.0
            act = decision.action
            if act == "CROUCH UNDER" and decision.near:
                self._go("overhang", t, f"gap {pf.gap:.3f} m")
            elif act == "CRAWL" and decision.near:
                self._go("rough", t, f"obstacle {pf.h_obs:.3f} m")
            elif act == "FLY UP" and decision.near:
                self._go("blocked", t, f"P(imp) gate passed, opening {pf.opening.length:.2f} m")
            elif act == "SCOUT" and decision.near:
                self._go("scout0", t, "tall obstacle, no opening, low ceiling")
            elif act == "STOP · VICTIM":
                self._go("found", t, "person detector >= 80 %")
            elif act in ("EVALUATING", "BLOCKED") and decision.near:
                # Report Figure 6: halt the drive motors and wait for the camera (or the LiDAR picture) to change.
                # The HTML sim kept cruising here, which only worked because its stand-in P(imp) always passed;
                # with the real network in the loop (scripts/sim_ai_server.py) it drove into the wall.
                return 0.0
            else:
                return 0.3 if min(pf.obstacle_dist, pf.gap_dist) < 1.6 else (0.25 if self.floor_ref > 0 else 0.5)
            return 0.0

        s = self.state
        if s == "scan3d":
            target = self.sweep[0]
            if target == "full":
                # 360 deg spin: integrate commanded rotation
                self.sweep_acc += np.deg2rad(45) * dt
                if self.sweep_acc >= 2 * np.pi:
                    self.sweep = []
                yr = np.deg2rad(45)
            else:
                err = wrap_angle(target - yaw)
                yr = float(np.clip(2.0 * err, -np.deg2rad(45), np.deg2rad(45)))
                if abs(err) < np.deg2rad(1.0):
                    self.sweep.pop(0)
                    yr = 0.0
            if not self.sweep:
                self._go(self.sweep_after, t, "3-D scan done")
                yr = 0.0
            return Command(self.cfg_mode, 0.0, self._z_target(), yaw_rate=yr)

        if s == "street":
            a = 0.5 if settled and self.t_state > 0.3 else 0.0
            if x + 0.2 > self.door_x:
                self._go("enter", t, "doorway: GNSS lost, ODOMETRY + LIDAR")
        elif s in ("enter", "stand", "wheels", "search"):
            if s == "enter" or settled:
                a = cruise()
        elif s == "overhang":
            if stopped:
                self._start_sweep(yaw, "overhang_go", t)
        elif s == "overhang_go":
            self.cfg_mode, self.under = "crouch", False
            self._go("crouch", t, "CROUCH: body -10 cm")
        elif s == "crouch":
            a = 0.4 if settled else 0.0
            if pf.low_over:
                self.under = True
                self.clear_for = 0.0
            else:
                self.clear_for = getattr(self, "clear_for", 0.0) + dt
            # debounce (new): a grazing underside can drop out of one scan, so the
            # overhead must read clear for 1 s before standing up
            if self.under and self.clear_for > 1.0 and self.t_state > 1:
                self.cfg_mode = "drive"
                self._go("stand", t, "overhead clear: stand up")
        elif s == "rough":
            if stopped:
                self._start_sweep(yaw, "rough_go", t)
        elif s == "rough_go":
            self.cfg_mode = "crawl"
            self._go("crawl", t, "CRAWL: wheels locked, creep gait")
        elif s == "crawl":
            a = 0.03 if settled else 0.0
            # sim gg(): flat strip ahead.  Added: the rear wheels must be off the rubble
            # too, and no obstacle may remain ahead, before the wheels are unlocked.
            crawl_obstacle_close = d.step_max < pf.h_obs <= d.crawl_max and pf.obstacle_dist < 0.6
            if (settled and self.t_state > 3 and not crawl_obstacle_close
                    and floor_profile.landing_flat(x, self.floor_ref, d.flat_run, d.flat_tol)
                    and floor_profile.strip_flat(x - 0.45, x + 0.30, self.floor_ref, d.flat_tol)):
                self.cfg_mode = "drive"
                self._go("wheels", t, "ground flat again: back to wheels")
        elif s == "blocked":
            if stopped and self.t_state > 1.5:
                self._start_sweep(yaw, "align_plan", t)
        elif s == "align_plan":
            op = pf.opening
            front_x = x + 0.2
            target = front_x + (op.d0 + op.d1) / 2 - 0.2 if op else x
            self.align_x = min(target, x + (pf.obstacle_dist - 0.55))
            self._go("align", t, f"align under opening centre x={self.align_x:.2f}")
        elif s == "align":
            err = self.align_x - x
            a = float(np.clip(err * 1.2, -0.15, 0.15))
            if abs(err) < 0.01 and stopped:
                a = 0.0
                self._go("preflight", t, "safety checks before transformation")
        elif s == "preflight":
            checks = safety.check_takeoff(**safety_inputs) if safety else []
            self.last_checks = checks
            if not checks or all(c.ok for c in checks):
                self.cfg_mode = "fly"
                self.fly_z = self.floor_ref + self.cfg.building.floor_height + 0.7 + self.cfg.robot.base_height.drive
                self._go("lift", t, "all safety checks PASS: transform + climb")
            elif self.t_state > 10:
                self.events.append((round(t, 2), "preflight", "preflight",
                                    "HOLD: " + ", ".join(c.name for c in checks if not c.ok)))
                self.t_state = 0.0
        elif s == "lift":
            if settled and flying and self._z_err(pose) < 0.05:
                self._start_sweep(yaw, "cross", t, full=True)
        elif s == "cross":
            a = 0.3
            fh = self.cfg.building.floor_height
            if self.floor_ref < fh - 0.01 and upper_pf is not None and upper_pf.flat and x > self.start_x + 1:
                self.floor_ref += fh
                self.land_x = x + 0.2
                self.events.append((round(t, 2), "cross", "cross", f"floor {int(self.floor_ref / fh)} flat: landing at x={self.land_x:.2f}"))
            if self.floor_ref >= fh - 0.01 and x >= self.land_x:
                a = 0.0
                if stopped:
                    self.cfg_mode = "drive"
                    self._go("land", t, "LAND on floor 1 (barometer +3 m)")
        elif s == "land":
            if settled:
                self._go("search", t, "landed: search floor 1")
        elif s == "scout0":
            if stopped:
                self.cfg_mode = "wheelie"
                self._go("scout", t, "WHEELIE: camera raised to look over")
        elif s == "scout":
            if decision.action == "STOP · VICTIM":
                self._go("found", t, "person detector >= 80 %")
        elif s == "found":
            if self.t_state > 1.5:
                self.report = {"victim_seen_from": [round(float(pose[0]), 2), round(float(pose[1]), 2)],
                               "floor": int(round(self.floor_ref / self.cfg.building.floor_height)), "t": round(t, 1)}
                self._go("report", t, f"REPORT: {self.report}")
        return Command(self.cfg_mode, a, self._z_target(), yaw_rate=self._heading(pose, a),
                       nod=self.cfg_mode == "drive" and self.state in ("street", "enter", "stand", "wheels", "search"))

    path_y: float = 0.0          # mission axis (y of the corridor centre line / planned path)
    path_yaw: float = 0.0

    def _heading(self, pose, v):
        """Report IV.2.3 point-to-point law on a look-ahead point of the path:
        alpha = atan2(y_g - y, x_g - x) - theta,   omega = K_alpha * alpha."""
        x, y, yaw = pose[0], pose[1], pose[2]
        look = 1.0
        xg = x + look * np.cos(self.path_yaw)
        yg = self.path_y + look * np.sin(self.path_yaw)
        alpha = wrap_angle(np.arctan2(yg - y, xg - x) - yaw)
        k = 1.2 if abs(v) > 0.01 or self.cfg_mode == "fly" else 0.8
        return float(np.clip(k * alpha, -np.deg2rad(30), np.deg2rad(30)))

    fly_z: float = 0.0

    def _z_target(self):
        return self.fly_z if self.cfg_mode == "fly" else None

    def _z_err(self, pose):
        zt = self._z_target()
        return abs(pose[3] - zt) if zt is not None else 0.0

    @property
    def done(self):
        return self.state == "report"
