"""Closed-loop AI search mission in Gazebo with the real networks (the end-to-end test of the new design).

The same search brain as the benchmark (policies.py), but every observation is rendered by Gazebo and goes
through the deployed models, exactly as on the robot:

    both Airy clouds -> TravNet (ONNX)          -> the robot's traversability map
    camera frame     -> PersonNet v4 (ONNX)     -> survivor boxes >= gate
    box + clouds     -> fusion.SurvivorLocator  -> survivor position in the world
    detections       -> multi-view confirmation -> "survivor confirmed" reports

In WSL:      bash sim_gz/run_mission_sim.sh 137
On Windows:  python sim_gz/ai/gz_mission.py --seed 137 [--policy ai_search|frontier_scan|frontier]
Writes outputs/search/gz_mission_s<seed>_<policy>.{json,png}. The building's ground truth is used only to
score the mission at the end, and for where the operator puts the robot down (inside the entrance). The building
outline and the opening between the floors come from the upper Airy (ceiling.py); landing spots from a scan
taken while hovering in the opening.

Presentation mode (live dashboard window + MP4 + smooth motion + 3-D follow view):
    WSL:      bash sim_gz/run_mission_sim.sh 137 --demo
    Windows:  python sim_gz/ai/gz_mission.py --seed 137 --demo
    -> also outputs/search/gz_mission_s137_ai_search.mp4 and ..._dashboard.png (final frame)
Smooth motion only animates the planned path between sensing points (playback --speed x real speed); the
sensing, the decisions and the score are the same as without it.
"""

from __future__ import annotations

import argparse
import json
import math
import socket
import sys
import time
from pathlib import Path

import numpy as np
from scipy import ndimage

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1]))
from bench_search import POLICIES, plot  # noqa: E402
from ceiling import ceiling_obs_from_cloud  # noqa: E402
from common import BASE_Z, LIDAR_Z, OUT, SLAB, base_to_world, clean_cloud, load_truth, project  # noqa: E402
from fusion import SurvivorLocator  # noqa: E402
from live_transitions import TransitionMonitor  # noqa: E402
from localize import ScanMatcher  # noqa: E402
from modes import NAMES as MODE_NAMES, TO_MAP, ModeLayer  # noqa: E402
from realism import FLIGHT_DRIFT, GYRO_WALK, ODO_WALK, extra_lidar_sigma, lidar_noise  # noqa: E402
from report import insarag  # noqa: E402
from geometry import BLOCKED, CROUCH, DROP  # noqa: E402
from search_env import BUDGET, RES, UNKNOWN, V_DRIVE, SearchEnv  # noqa: E402
from site_mission import DoorFinder, OutdoorMapper, SiteMission  # noqa: E402
from v16_exec import RealRobot  # noqa: E402
from trav_data import CELL_X, CELL_Y, RANGE, bev_features, evidence  # noqa: E402

ANIM_DT = 0.05            # s between animation poses (wall clock)
# Rubble the real robot must crawl over or hop (> 5 cm, its wheel step) is still "free" for TravNet (<= 16 cm). The
# LiDAR returns 5-16 cm above the floor mark it (>= 1 return in a 10 cm cell, within 4 m, since 14/12; with >= 2, on
# 137's captures: 60 % of 5-12 cm and 87 % of > 12 cm rubble cells per scan, false marks on flat floor 0.15 % away
# from objects; >= 1 also marks the 3-7 cm pieces the real robot cannot drive over).
ROUGH_K = 20.0            # [A] x travel time over rubble: the path goes round it when the detour is short
ROUGH_R = 0.45            # [A] m around rubble that counts (the real robot's 0.32 m track + position error)
LAND_CLEAN_R = 0.5        # [A] m from rubble for the landing spot after a floor change (drive off on wheels)
WALL_RUBBLE_R = 0.7       # [A] m: rubble this close to a wall leaves no room for the crawl stance (0.74 m wide)
WALL_RUBBLE_K = 5.0       # [A] x more for such rubble (the real robot hops it instead of crawling)
HOP_ALT = 0.6             # [A] m: altitude over a low obstacle (modes.py FLY cells): the lower Airy (0.8 m up) sees
                          # the floor behind obstacles up to ~0.7 m, where no scan from the ground reaches (blind band)
MAP_LUT = np.array([TO_MAP[k] for k in range(len(MODE_NAMES))], np.int8)


class GzClient:
    def __init__(self, host="localhost", port=5599, timeout=120.0):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.f = self.sock.makefile("rwb")

    def _read(self, n):
        buf = self.f.read(n)
        if buf is None or len(buf) != n:
            raise ConnectionError("bridge closed the connection")
        return buf

    def ping(self):
        self.f.write(b'{"cmd": "ping"}\n')
        self.f.flush()
        return json.loads(self.f.readline())

    def observe(self, pose):
        self.f.write((json.dumps({"cmd": "observe", "pose": [float(v) for v in pose]}) + "\n").encode())
        self.f.flush()
        head = json.loads(self.f.readline())
        if not head.get("ok"):
            return None
        w, h, nt, nb = head["w"], head["h"], head["n_top"], head["n_bottom"]
        rgb = np.frombuffer(self._read(w * h * 3), np.uint8).reshape(h, w, 3)
        top = np.frombuffer(self._read(nt * 12), np.float32).reshape(nt, 3)
        bot = np.frombuffer(self._read(nb * 12), np.float32).reshape(nb, 3)
        # same cleaning as the training data (common.load_lidar): no robot body, no invalid returns
        return {"rgb": rgb, "top": clean_cloud(top), "bottom": clean_cloud(bot), "pose": head["pose"]}

    def move(self, poses, dt=ANIM_DT, every=2, parts=None):
        """Animate the robot through poses [[x, y, z, yaw], ...]; returns the 3-D follow-camera frames.
        parts: per pose, the real-robot part poses [[name, x, y, z, qw, qx, qy, qz], ...] (demo world)."""
        msg = {"cmd": "move", "poses": [[float(v) for v in p] for p in poses], "dt": dt, "every": every}
        if parts:
            msg["parts"] = parts
        self.f.write((json.dumps(msg) + "\n").encode())
        self.f.flush()
        head = json.loads(self.f.readline())
        n, w, h = head.get("n", 0), head.get("w", 0), head.get("h", 0)
        return [np.frombuffer(self._read(w * h * 3), np.uint8).reshape(h, w, 3) for _ in range(n)]


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


TURN_IN_PLACE = math.radians(35)   # [A] heading changes above this are turned on the spot, smaller ones steered


def _smooth_drive(x0, y0, wps, half=2):
    """Drawn motion only: the planner's 10 cm grid path is a staircase of 45 deg steps; a moving average over
    +-half waypoints (~0.4 m) inside each run of driving waypoints turns it into a smooth line (a few cm off the
    cell centres; the real robot's executor checks every pose against the building anyway). Run ends stay put."""
    out = list(wps)
    k = 0
    while k < len(out):
        if out[k][3] not in ("DRIVE", "CROUCH"):
            k += 1
            continue
        e = k
        while e + 1 < len(out) and out[e + 1][3] == out[k][3]:
            e += 1
        pts = ([(x0, y0)] if k == 0 else [out[k - 1][:2]]) + [w[:2] for w in out[k:e + 1]]
        P = np.array(pts, float)
        if len(P) >= 4:
            Q = P.copy()
            for _ in range(2):                         # twice: no leftover zig-zag of the 45 deg staircase
                R = Q.copy()
                for i in range(1, len(P) - 1):
                    h = min(half, i, len(P) - 1 - i)
                    Q[i] = R[i - h:i + h + 1].mean(0)
            for i in range(k, e + 1):
                out[i] = (float(Q[i - k + 1][0]), float(Q[i - k + 1][1])) + tuple(out[i][2:])
        k = e + 1
    return out


class GzSearchEnv(SearchEnv):
    """SearchEnv whose sensing is real: Gazebo renders, the deployed networks perceive."""
    LAND_SPIN = False        # after a floor change: no 360 deg camera scan (the hover scan + 360 deg LiDAR cover it)

    def __init__(self, seed, client, detector, trav_session, gate, log, ui=None, smooth=False, speed=4.0,
                 fly_anim=False, start="door", noise=1.0, slam=True, real_rules=True):
        # Motion and sensor noise from the team's v3.1 simulator (realism.py), times `noise` (0 = perfect):
        # wheel odometry random walk 0.1 m/sqrt(m), gyro heading walk 0.5 deg/sqrt(s), 0.04 m/sqrt(s) in flight,
        # LiDAR range noise 2 cm in total + 1 % beam dropout. The brain never sees the true pose: it uses
        # odometry, corrected by LiDAR scan matching (localize.py) unless slam is False.
        # (not self.noise: SearchEnv.__init__ below sets that to its own sensor_noise flag)
        self.realism, self.slam = noise, slam
        self._drng = np.random.default_rng(seed)
        self._lrng = np.random.default_rng(seed + 1)
        self._lsig = extra_lidar_sigma() * noise
        self._true = None                          # true (x, y) and heading error: only to move Gazebo + score
        self._hdg = 0.0
        self._t_prev = 0.0
        self._air = False                          # the last scan was taken hovering in the opening
        self._est_prev = None
        self.pose_err = []
        self.pose_trace = []                       # (mission time, floor, position error m): scoring only
        self.matcher = None
        self.unsafe_true = 0
        self.unsafe_log = []                       # (t, floor, true x, y, est x, y, class, what its map said): scoring only
        self.n_match = [0, 0]                      # scans matched / tried
        self.n_edge = 0                            # good fits rejected only by the search-window-edge rule
        # the real robot's mode decisions (v3.1 rules on the Airy clouds), passive: live_transitions.py
        self.tmon = TransitionMonitor() if real_rules else None
        self.true_trail = []                       # (floor, true x, true y, t) where it really drove: scoring only
        # the real robot's v3.1 rules on every cell near the robot (modes.py): where the PLANNER must avoid, may
        # crouch, may fly over
        self.modes = None
        self._lc = None
        self._air_map = None                       # cells mapped from the air (v3.1 column rule, not TravNet)
        self.last_match = None
        self.client, self.det, self.trav, self.gate, self.log = client, detector, trav_session, gate, log
        self.locator = SurvivorLocator()
        self.n_obs, self.t_infer = 0, 0.0
        self.ui, self.smooth, self.speed, self.fly_anim = ui, smooth, speed, fly_anim
        self.loglines = []
        self.last_rgb, self.last_dets, self.last_trav, self.last_pts = None, [], None, None
        self._cmd, self._anim_from, self._spinning = None, 0, False
        # the real robot (v1.6) drawn in the follow view, with its own size and physics (v16_exec.py)
        self.show_v16 = False
        self.real = None
        self._hc = [[], []]                       # measured ceiling heights per floor
        # TravNet was trained only on views inside buildings; on the street outside it calls the ground a drop.
        # Start just inside the doorway (where the search begins anyway) unless start == "spawn".
        self._start_at = None
        # test site (make_world.py SITES): put down at the team's base outside; the yard is mapped by a geometric
        # LiDAR rule, the entrances found by DoorFinder (site_mission.py)
        self.site = load_truth(seed).get("site")
        self.outdoor = self.doorfinder = None
        if self.site:
            start = "spawn"
        if start == "door":
            d = load_truth(seed)["door"]
            self._start_at = (d["x"] + 0.7, 0.5 * (d["y0"] + d["y1"]))
        super().__init__(seed, sensor_noise=False)
        # keep extra distance from hazards for the position uncertainty (scan matching: ~0.17 m in Gazebo)
        self.margin = 0.15 if noise > 0 else 0.0

    def rubble(self, f, r=0.0):
        h = getattr(self, "_rough_hit", None)
        if h is None:
            return None
        m = (h[f] >= 1) & (h[f] >= 0.3 * self._rough_obs[f])
        n = int(round(r / RES))
        if n > 0:
            di, dj = np.mgrid[-n:n + 1, -n:n + 1]
            m = ndimage.binary_dilation(m, di ** 2 + dj ** 2 <= n * n)
        return m

    def rough_cost(self, f):
        m = self.rubble(f, ROUGH_R)
        if m is None:
            return None
        # rubble beside a wall: no room for the 0.74 m crawl stance there, so the real robot must hop it; costs
        # WALL_RUBBLE_K more than rubble in the open (a crawl through a doorway instead of hops along a wall)
        n = int(round(WALL_RUBBLE_R / RES))
        di, dj = np.mgrid[-n:n + 1, -n:n + 1]
        wall = ndimage.binary_dilation(self.known[f] == BLOCKED, di ** 2 + dj ** 2 <= n * n)
        return np.where(m, ROUGH_K, 1.0) * np.where(m & wall, WALL_RUBBLE_K, 1.0)

    def layer(self, f):
        if self.modes is None:
            return None
        key = (f, self.modes.ver, self.n_obs, len(self.tracks), len(self.trail))
        if self._lc is None or self._lc[0] != key:
            self._lc = (key, self.modes.planner(self, f))
        return self._lc[1]

    def landing_clean(self, to, cells):
        m = self.rubble(to, LAND_CLEAN_R)
        return None if m is None else ~m[cells[:, 0], cells[:, 1]]

    @property
    def allowed(self):
        """Where TravNet's map is used: under a ceiling the upper Airy has seen (+ 0.3 m: doorways, wall line).
        The street is outside TravNet's training data, so its map there is not trusted."""
        return self.search_area()

    def score(self):
        s = super().score()
        s["unsafe_steps_map_frame"] = s["unsafe_steps"]     # along its own (estimated) path
        s["unsafe_steps"] = self.unsafe_true                 # where it really drove (truth, scoring only)
        s["scans_matched"] = self.n_match
        s["unsafe_log"] = self.unsafe_log
        s["pose_trace"] = self.pose_trace
        if self.tmon is not None:
            s["real_robot_transitions"] = self.tmon.events
            s["real_robot_check"] = self.tmon.evaluate(self.seed, self.true_trail)
        if self.real is not None:
            s["real_robot_physics"] = self.real.stats()
            from v16_replay import barrier_check       # test sites: each mode change vs the designed barriers
            bc = barrier_check(s["real_robot_physics"].get("transitions", []), load_truth(self.seed))
            if bc is not None:
                s["real_robot_barrier_check"] = bc
        s["hops"] = [{"t": round(e[1], 1), "x": e[2][0], "y": e[2][1]} for e in self.events if e[0] == "hop_up"]
        if self.modes is not None:
            s["mode_layer_cells"] = [{MODE_NAMES[c]: int(self.modes.mask(f, c).sum()) for c in range(len(MODE_NAMES))}
                                     for f in (0, 1)]
        return s

    def _observe(self, yaw):
        z = self.floor * SLAB + BASE_Z + 0.01 + (HOP_ALT if self._hop_air else 0.0)
        if self.matcher is None:
            self.matcher = ScanMatcher(self.x0, self.y0, self.nx * RES, self.ny * RES)
        if self._true is None:                     # where the operator put it down = the map's origin
            self._true = np.array([self.x, self.y])
            self._est_prev = (self.x, self.y, self.floor)
        # --- the robot's real motion: the commanded move, executed with its current heading error + drift
        ex, ey = self.x - self._est_prev[0], self.y - self._est_prev[1]
        d = math.hypot(ex, ey)
        flew = self.floor != self._est_prev[2]
        hover = self._air                              # from the hover in the opening to the landing spot
        air = flew or hover or self._hop_moved         # into the opening / from it to the landing spot / a hop: no wheels
        self._air = bool(self._flying)
        self._hop_moved = self._hop_air
        prev_true = self._true.copy()
        dt, self._t_prev = max(self.t - self._t_prev, 0.0), self.t
        n = self.realism
        self._hdg += self._drng.normal(0, n * math.radians(GYRO_WALK) * math.sqrt(dt))     # gyro walk, all the time
        if d > 1e-6 or flew:
            c, s = math.cos(self._hdg), math.sin(self._hdg)
            k = 1.0 + (self._drng.normal(0, n * ODO_WALK * math.sqrt(d)) / d if d > 1e-6 and not air else 0.0)
            self._true += k * np.array([c * ex - s * ey, s * ex + c * ey])               # heading error -> cross-track
            if air:                                    # no wheel odometry in the air: IMU + LiDAR only
                self._true += self._drng.normal(0, n * FLIGHT_DRIFT * math.sqrt(max(dt, 1.0)), 2)
        if not air:                                # safety is judged where the robot REALLY drove
            n = max(2, int(np.hypot(*(self._true - prev_true)) / 0.05))
            for q in np.linspace(prev_true, self._true, n)[1:]:
                ci, cj = self.cell_of(*q)
                if self.in_grid(ci, cj) and self.T[self.floor][ci, cj] in (BLOCKED, DROP):
                    self.unsafe_true += 1
                    mi, mj = self.cell_of(self.x, self.y)
                    said = int(self.known[self.floor][mi, mj]) if self.in_grid(mi, mj) else -9
                    self.unsafe_log.append((round(self.t, 1), self.floor, round(float(q[0]), 2), round(float(q[1]), 2),
                                            round(self.x, 2), round(self.y, 2), int(self.T[self.floor][ci, cj]), said))
                    break
        true_pose = [float(self._true[0]), float(self._true[1]), z, yaw + self._hdg]
        if not self._flying:                       # hover scans are in the air, not on the path
            self.true_trail.append((self.floor, true_pose[0], true_pose[1], self.t))
        if self.smooth:
            self._from_hover = hover and not flew      # hover in the opening -> landing spot: still flying (a hop
                                                       # over a low obstacle is drawn as "HOP", not as a floor flight)
            self._animate(z, yaw, (true_pose[0] - self.x, true_pose[1] - self.y, self._hdg))
        obs = self.client.observe(true_pose)
        self._cmd = tuple(true_pose)
        self._anim_from = len(self.trail)
        self.n_obs += 1
        if obs is None:
            self.log("observe failed at", round(self.x, 2), round(self.y, 2))
            self._obs_fail = getattr(self, "_obs_fail", 0) + 1
            if self._obs_fail >= 3:                # the simulator is gone (crash / out of memory): no blind mission
                raise RuntimeError("simulator lost: 3 observations in a row failed - restart it (stop_sim.sh)")
            return None
        self._obs_fail = 0
        if self._lsig > 0:                         # LiDAR noise beyond Gazebo's 1 cm, and beam dropout
            obs["top"] = lidar_noise(obs["top"], (0.0, 0.0, LIDAR_Z), self._lrng, self._lsig)
            obs["bottom"] = lidar_noise(obs["bottom"], (0.0, 0.0, -LIDAR_Z), self._lrng, self._lsig)
        # --- where the robot thinks it is: odometry, corrected by scan matching against its own wall map
        est = (self.x, self.y, yaw)
        # (in the air over an obstacle: odometry + IMU only; the scan is 0.6 m higher than the wall map's band)
        if self.slam and not self._hop_air and (d > 0.02 or flew or self.matcher.maps[self.floor].n_scans == 0):
            cloud = np.concatenate([obs["top"], obs["bottom"]])
            est, info = self.matcher.match(self.floor, cloud, est, wide=air)
            self.n_match[0] += bool(info.get("used"))
            if info.get("at_edge") and info.get("fit", 0) >= 0.35 and info.get("fit", 0) >= info.get("fit_prior", 0):
                self.n_edge += 1
            self.last_match = info
            self.n_match[1] += 1
            self.matcher.add(self.floor, cloud, est)
        self._hdg -= est[2] - yaw                  # the heading error the correction removed
        self.x, self.y = est[0], est[1]
        self._est_prev = (self.x, self.y, self.floor)
        obs["true_pose"] = obs["pose"]             # kept only for scoring
        obs["pose"] = [self.x, self.y, z, est[2]]  # everything downstream uses the robot's own estimate
        self.pose_err.append(math.hypot(self._true[0] - self.x, self._true[1] - self.y))
        self.pose_trace.append((round(self.t, 1), self.floor, round(self.pose_err[-1], 3)))
        return obs

    # ------------------------------------------------------------------------------ smooth motion (viewing)
    def _animate(self, z, yaw, off=(0.0, 0.0, 0.0)):
        """Step the robot along the trail it drove since the last sensing point (and through the slab hole when
        it flew), so the Gazebo view shows continuous motion. Purely visual: nothing is sensed on the way."""
        if self._cmd is None:
            return
        x0, y0, z0, yaw0 = self._cmd
        floor_of = lambda zz: int(round((zz - BASE_Z) / SLAB))  # noqa: E731
        wps, prev_f = [], floor_of(z0)
        for ti, (f, x, y, _) in enumerate(self.trail[self._anim_from:], start=self._anim_from):
            zf = f * SLAB + BASE_Z + 0.01
            if f != prev_f and not self.fly_anim:      # world with gravity: jump straight to the landing spot
                wps.append((x, y, zf, "JUMP"))
            elif f != prev_f:
                lx, ly = wps[-1][:2] if wps else (x0, y0)
                hx, hy = self.hole_xy
                z_hi = SLAB + BASE_Z + 0.45
                if f > prev_f:      # up: under the hole, rise through it, hover over to the landing spot
                    wps += [(hx, hy, prev_f * SLAB + BASE_Z + 0.3, "FLY"), (hx, hy, z_hi, "FLY"), (x, y, z_hi, "FLY")]
                else:               # down: over the hole, descend through it, to the landing spot
                    wps += [(lx, ly, z_hi, "FLY"), (hx, hy, z_hi, "FLY"), (hx, hy, BASE_Z + 0.3, "FLY")]
                wps.append((x, y, zf, "FLY"))
            elif getattr(self, "_from_hover", False):  # from the hover in the opening to the landing spot: in the air
                wps.append((x, y, zf + 0.5, "FLY"))
            elif ti in self.trail_air:                 # hopping a low obstacle (modes.py FLY cells)
                wps.append((x, y, zf + (HOP_ALT if self.fly_anim else 0.0), "HOP"))
            else:
                k = self.known[f][self.cell_of(x, y)] if self.in_grid(*self.cell_of(x, y)) else -1
                wps.append((x, y, zf, "CROUCH" if k == CROUCH else "DRIVE"))
            prev_f = f
        if self._flying:            # into the opening: over / under it first, then straight up or down
            wps.append((self.x, self.y, wps[-1][2] if wps else z0, "FLY"))
        wps.append((self.x, self.y, z if self.fly_anim or not self._hop_air else z - HOP_ALT,
                    "FLY" if self._flying or getattr(self, "_from_hover", False) else "HOP" if self._hop_air else "DRIVE"))
        # the trail is in the robot's own (estimated) frame; Gazebo shows where it really goes
        wps = [(x + off[0], y + off[1], zz, m) for x, y, zz, m in wps]
        yaw = yaw + off[2]

        step = V_DRIVE * self.speed * ANIM_DT
        poses, (cx, cy, cz, cyaw) = [], (x0, y0, z0, yaw0)
        wps = _smooth_drive(x0, y0, wps)

        def turn(to, label):
            nonlocal cyaw
            d = _wrap(to - cyaw)
            n = int(math.ceil(abs(d) / 0.2))
            for k in range(1, n + 1):
                poses.append((cx, cy, cz, cyaw + d * k / n, label))
            cyaw = _wrap(to)

        for x, y, zz, mode in wps:
            d, dz = math.hypot(x - cx, y - cy), zz - cz
            if d < 1e-3 and abs(dz) < 1e-3:
                continue
            dh = 0.0
            if d > 0.03 and mode in ("DRIVE", "CROUCH"):
                dh = _wrap(math.atan2(y - cy, x - cx) - cyaw)
                if abs(dh) > TURN_IN_PLACE:              # a real turn: on the spot first
                    turn(math.atan2(y - cy, x - cx), "TURN")
                    dh = 0.0
            s = step * (0.5 if mode == "CROUCH" else 1.0)
            n = 1 if mode == "JUMP" else max(1, int(math.ceil(max(d, abs(dz)) / s)))
            for k in range(1, n + 1):                    # small heading changes: steered while driving
                poses.append((cx + (x - cx) * k / n, cy + (y - cy) * k / n, cz + dz * k / n, cyaw + dh * k / n, mode))
            cx, cy, cz, cyaw = x, y, zz, _wrap(cyaw + dh)
        turn(yaw, "FLY" if self._flying else "HOP" if self._hop_air else "360 SCAN" if self._spinning else "TURN")
        if getattr(self, "v16_trace", None) is not None:      # inputs of the real-robot overlay, for offline replay
            self.v16_trace.append({"t": self.t, "floor": self.floor, "poses": poses, "off": tuple(off),
                                   "events": [dict(e, _id=id(e)) for e in (self.tmon.events if self.tmon else [])],
                                   "path": [tuple(map(float, q)) for q in getattr(self, "cur_path", []) or []],
                                   "est": (self.x, self.y, yaw), "flying": bool(self._flying)})
        if getattr(self, "no_anim", False):     # quick test run: trace only (replay the real robot offline)
            return
        if self.show_v16:
            # the real robot works through the same path with its own geometry (and the follow camera rides on
            # it: in the follow view the frames are its poses); the live decisions and planned path are in the
            # robot's estimated frame: shifted by the same offset as the path
            if self.real is None:
                self.real = RealRobot(self.seed, dt=ANIM_DT, speed=self.speed)
            ev = [dict(e, _id=id(e), x=e["x"] + off[0], y=e["y"] + off[1])
                  for e in (self.tmon.events if self.tmon is not None else [])]
            path = [(px + off[0], py + off[1]) for px, py in getattr(self, "cur_path", []) or []]
            frames_v16 = self.real.frames(poses, ev, path, self.floor)
        else:
            frames_v16 = [p + (None,) for p in poses]
        # one bridge call per run of the same mode, so the dashboard can label the frames
        k = 0
        while k < len(frames_v16):
            m = frames_v16[k][4]
            run, parts = [], []
            while k < len(frames_v16) and frames_v16[k][4] == m and len(run) < 20:   # short calls: no socket
                run.append(frames_v16[k][:4])                                         # timeout, dashboard live
                parts.append(frames_v16[k][5])
                k += 1
            frames = self.client.move(run, parts=parts if self.show_v16 else None)
            if self.ui is not None:
                for fr in frames:
                    self.ui.update(self, chase=fr, mode=m, log=self.loglines)

    def sense(self, spin: bool):
        if self._start_at is not None:              # first call, from SearchEnv.__init__
            self.x, self.y = self._start_at
            self.trail[-1] = (0, self.x, self.y, 0.0)
            self._start_at = None
            self.driven[:] = False                  # it never stood on the street spawn
            self.mark_driven()
        yaws = [self.yaw + k * math.pi / 4 for k in range(8)] if spin else [self.yaw]
        for k, yw in enumerate(yaws):
            self._spinning = spin and k > 0
            obs = self._observe(yw)
            if obs is None:
                continue
            if k == 0:
                self._map_update(obs)            # 360 deg LiDAR: one scan per stop is enough
                if self.tmon is not None and not self._flying and not self._hop_air:
                    self.tmon.update(self, obs, getattr(self, "cur_path", []))
            self._camera(obs, yw)
        self._spinning = False

    def camera_frame(self, yaw):
        obs = self._observe(yaw)
        if obs is not None:
            self._camera(obs, yaw)

    def _map_update(self, obs):
        t0 = time.perf_counter()
        # upper Airy -> ceiling map -> building outline and openings (before TravNet: it limits where the map
        # is trusted)
        f = self.floor
        top_w = base_to_world(obs["top"], obs["pose"])
        sensor = base_to_world(np.array([[0.0, 0.0, LIDAR_Z]]), obs["pose"])[0]
        overhead = True
        if self.site and f == 0:
            # outside, the facades' returns would be read as ceiling / openings: the ceiling map is fed only under
            # a structure: returns 2-6.5 m up 0.3-1.0 m away in all four directions [A] (in a doorway the wall above
            # the lintel is on one line only: since 16/12, when a lintel at 2.2 m was read as the ceiling and the
            # real ceiling as openings)
            if self.outdoor is None:
                self.outdoor, self.doorfinder = OutdoorMapper(self), DoorFinder(self)
            dx, dy = top_w[:, 0] - sensor[0], top_w[:, 1] - sensor[1]
            rr = np.hypot(dx, dy)
            up = (rr > 0.3) & (rr < 1.0) & (top_w[:, 2] > 2.0) & (top_w[:, 2] < 6.5)
            sector = ((np.arctan2(dy[up], dx[up]) + np.pi / 4) // (np.pi / 2)).astype(int) % 4
            overhead = bool((np.bincount(sector, minlength=4) >= 3).all())
        if overhead:
            _, _, hc = ceiling_obs_from_cloud(top_w, sensor, f * SLAB)        # this scan's ceiling height
            if hc is not None:
                self._hc[f].append(hc)
                self.cmap.height[f] = float(np.median(self._hc[f]))           # running estimate, robust to one bad scan
            xy, kind, _ = ceiling_obs_from_cloud(top_w, sensor, f * SLAB, self.cmap.height[f])
            self.cmap.add(f, xy, kind)
        self.update_structure()
        # the real robot's v3.1 rules on every cell near the robot (modes.py), from both clouds
        bot_w = base_to_world(obs["bottom"], obs["pose"])
        s_bot = base_to_world(np.array([[0.0, 0.0, -LIDAR_Z]]), obs["pose"])[0]
        if self.modes is None:
            self.modes = ModeLayer(self.known.shape)
        self.modes.update(self, f, np.concatenate([top_w, bot_w]), s_bot[2] - f * SLAB, sensor[2] - f * SLAB,
                          obs["pose"][:2])
        if not self._hop_air:
            X = bev_features(np.concatenate([obs["top"], obs["bottom"]]), obs["bottom"])
            logits = self.trav.run(None, {"bev": X[None]})[0][0]
            pred = logits.argmax(0).astype(np.int8)
            ev = evidence(X)
            x, y, _, yaw = obs["pose"]
            c, s = math.cos(yaw), math.sin(yaw)
            wx = x + c * CELL_X - s * CELL_Y
            wy = y + s * CELL_X + c * CELL_Y
            i = ((wx - self.x0) / RES).astype(int)
            j = ((wy - self.y0) / RES).astype(int)
            ok = ev & self.in_grid(i, j)
            if self.allowed is not None:
                ok &= self.allowed[np.clip(i, 0, self.nx - 1), np.clip(j, 0, self.ny - 1)]
            if f == 0 and self.openings:
                # under a slab opening TravNet calls floor G a drop (the ceiling is missing over it: never in its
                # training views from below); floor G has nothing under it [A] (16/12, s3139: boxed in after landing)
                under = np.zeros(self.known.shape[1:], bool)
                for o in self.openings:
                    under |= o["mask"]
                under = ndimage.binary_dilation(under, np.ones((13, 13), bool))     # + 0.6 m
                ok &= ~((pred == DROP) & under[np.clip(i, 0, self.nx - 1), np.clip(j, 0, self.ny - 1)])
            if self._air_map is not None:
                # cells mapped from the air (behind a low obstacle): from the ground their floor is in the blind
                # band again, so TravNet's view of them is not used until the robot is close (1.5 m [A])
                ok &= ~(self._air_map[f][np.clip(i, 0, self.nx - 1), np.clip(j, 0, self.ny - 1)] & (RANGE > 1.5))
            self.known[self.floor][i[ok], j[ok]] = pred[ok]
            # rubble map (see ROUGH_K): a cell is rubble when >= 30 % of the scans that saw it found >= 1 return in it
            if getattr(self, "_rough_hit", None) is None:
                self._rough_hit = np.zeros(self.known.shape, np.int16)
                self._rough_obs = np.zeros(self.known.shape, np.int16)
            cnt2 = np.expm1(X[2])
            okr = ok & (RANGE < 4.0) & ((np.expm1(X[1]) + cnt2) > 0)
            self._rough_obs[self.floor][i[okr], j[okr]] += 1
            hit = okr & (cnt2 >= 0.5)
            self._rough_hit[self.floor][i[hit], j[hit]] += 1
        else:
            # in the air over a low obstacle: TravNet was trained on views from the ground, so what is now seen
            # behind the obstacle (never seen from the ground: blind band) is mapped by the v3.1 column rule
            # (cells still unknown, and cells whose floor is seen now for the first time: TravNet's view of those
            # from the ground had no floor in it)
            pred = None
            _, ii, jj, cls, first = self.modes.last
            m = (cls >= 0) & ((self.known[f][ii, jj] == UNKNOWN) | first[ii, jj])
            if self.allowed is not None:
                m &= self.allowed[ii, jj]
            self.known[f][ii[m], jj[m]] = MAP_LUT[cls[m]]
            if self._air_map is None:
                self._air_map = np.zeros(self.known.shape, bool)
            self._air_map[f][ii[m], jj[m]] = True
        if self.site and f == 0:                 # the yard: geometric rule, entrances (site_mission.py)
            self.outdoor.update(self, [(top_w, sensor), (bot_w, s_bot)])
            self.doorfinder.update(self, top_w, sensor)
        self.trust_driven()
        self.update_structure()          # an opening seen from above shows up as an enclosed drop patch
        self.t_infer += time.perf_counter() - t0
        if self.ui is not None:
            pts = np.concatenate([obs["top"], obs["bottom"]])
            if pred is not None:
                self.last_trav = (pred, ev)
            self.last_pts = pts[:: max(1, len(pts) // 5000)]

    def _camera(self, obs, yaw):
        t0 = time.perf_counter()
        yaw = obs["pose"][3]                       # the robot's own heading estimate
        self.frames.append((self.floor, self.x, self.y, yaw))
        if self._hop_air:
            self.air_frames.add(len(self.frames) - 1)
        boxes, scores = self.det.detect(obs["rgb"])
        keep = scores >= self.gate
        dets = []
        pts = uvd = None
        for b, sc, k in zip(boxes, scores, keep):
            d = {"box": [float(v) for v in b], "score": float(sc), "kept": bool(k), "dist": None}
            dets.append(d)
            if not k:
                continue
            if pts is None:
                pts = np.concatenate([obs["top"], obs["bottom"]])
                uvd = project(pts)
            loc = self.locator.locate(b, pts, uvd)
            if loc is None:
                continue
            d["dist"] = loc.range_m
            w = base_to_world(loc.base, obs["pose"])[0]
            self.detect(w[0], w[1], True, score=float(sc))
            self.log(f"  t={self.t:5.0f}s detection p={sc:.2f} at ({w[0]:.1f}, {w[1]:.1f}) floor {self.floor} [{loc.method}]")
        self.t_infer += time.perf_counter() - t0
        for ev in self.events[len(getattr(self, "_logged", [])):]:
            if ev[0] == "confirmed":
                self.log(f"  t={ev[1]:5.0f}s SURVIVOR CONFIRMED at ({ev[2].pos[0]:.1f}, {ev[2].pos[1]:.1f}) floor {ev[2].floor}")
            elif ev[0] in ("hop_up", "hop_down"):
                self.log(f"  t={ev[1]:5.0f}s " + ("HOP: up over a low obstacle (v3.1 fly-over rule, LiDAR)" if ev[0] == "hop_up"
                                                   else "HOP: landed") + f" at ({ev[2][0]:.1f}, {ev[2][1]:.1f})")
        self._logged = list(self.events)
        if self.ui is not None:
            self.last_rgb, self.last_dets = obs["rgb"], dets
            self.ui.update(self, mode="360 SCAN" if self._spinning else "LOOK", log=self.loglines)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--policy", default="ai_search", choices=list(POLICIES))
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=5599)
    ap.add_argument("--person-onnx", default=str(OUT / "person_v4" / "onnx"))
    ap.add_argument("--trav-onnx", default=str(OUT / "trav_v1" / "onnx" / "travnet.onnx"))
    ap.add_argument("--max-decisions", type=int, default=300)
    ap.add_argument("--demo", action="store_true", help="= --smooth --window --video (presentation mode)")
    ap.add_argument("--smooth", action="store_true", help="animate the motion between sensing points in Gazebo")
    ap.add_argument("--window", action="store_true", help="live dashboard window")
    ap.add_argument("--video", nargs="?", const="auto", default=None, help="record the dashboard to MP4")
    ap.add_argument("--speed", type=float, default=4.0, help="animation playback, x the robot's real speed")
    ap.add_argument("--noise", type=float, default=1.0,
                    help="motion + LiDAR noise, x the v3.1 values in realism.py (0 = perfect odometry and LiDAR)")
    ap.add_argument("--tag", default="", help="suffix for the output files")
    ap.add_argument("--no-slam", action="store_true", help="odometry only, no LiDAR scan matching (to compare)")
    ap.add_argument("--no-v16", action="store_true", help="do not draw the real robot (v1.6) in the follow view")
    ap.add_argument("--v16-trace", action="store_true", help="save the real-robot overlay inputs (offline replay)")
    ap.add_argument("--no-anim", action="store_true",
                    help="quick test: compute the motion (and --v16-trace) but do not play it in Gazebo")
    ap.add_argument("--no-real-rules", action="store_true",
                    help="do not run the real robot's v3.1 mode decisions on the clouds (live_transitions.py)")
    ap.add_argument("--start", default="door", choices=["door", "spawn"],
                    help="door: just inside the entrance (default); spawn: on the street outside (TravNet not trained there)")
    ap.add_argument("--battery", type=float, default=None,
                    help="test site: seconds of mission the battery allows (default: the 15 min budget); the robot "
                         "returns to base when the time left only just covers the way back")
    a = ap.parse_args()
    for stream in (sys.stdout, sys.stderr):        # the report has → · ± ²: not in the Windows console code page
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8", errors="replace")
    if a.demo:
        a.smooth, a.window = True, True
        a.video = a.video or "auto"

    import onnxruntime as ort

    from morphobot.perception.person_net import OnnxPersonDetector

    det = OnnxPersonDetector(a.person_onnx)
    gate = float(det.meta.get("gate", 0.8))
    trav = ort.InferenceSession(a.trav_onnx, providers=["CPUExecutionProvider"])
    out = OUT / "search"
    out.mkdir(parents=True, exist_ok=True)
    lines = []

    def log(*m):
        s = " ".join(str(x) for x in m)
        print(s, flush=True)
        lines.append(s)

    client = GzClient(a.host, a.port)
    info = client.ping()
    log(f"bridge: {info} | detector {det.name} gate {gate:.2f} | policy {a.policy} | building s{a.seed}")
    if a.smooth and not info.get("chase"):
        log("note: not the demo world (no follow camera, gravity on): flights are shown as a jump")
    t_wall = time.time()
    import datetime as _dt
    t_start, complete = _dt.datetime.now(), False
    env = GzSearchEnv(a.seed, client, det, trav, gate, log, smooth=a.smooth, speed=a.speed,
                      fly_anim=bool(info.get("chase")), start=a.start, noise=a.noise, slam=not a.no_slam,
                      real_rules=not a.no_real_rules)
    env.loglines = lines
    env.show_v16 = bool(a.smooth and info.get("chase") and not a.no_v16)
    if a.v16_trace:
        env.v16_trace = []
    env.no_anim = a.no_anim
    pol = POLICIES[a.policy]()
    # test site: ENTER -> SEARCH (the policy, unchanged) -> RETURN to base (site_mission.py)
    limit = min(a.battery or BUDGET, BUDGET)
    mission = SiteMission(env, pol, log, finder=env.doorfinder, budget=limit) if env.site else None
    if mission:
        log(f"test site: put down at the base ({env.x:.1f}, {env.y:.1f}); entrances unknown, found by the LiDAR; "
            f"battery {limit:.0f} s")
    ui = None
    if a.window or a.video:
        from dashboard import MissionDashboard

        video = out / f"gz_mission_s{a.seed}_{a.policy}{a.tag}.mp4" if a.video == "auto" else a.video
        sc = load_truth(a.seed).get("scenario")
        split = sc if sc else "test building, never seen in training" if 136 <= a.seed <= 139 else \
            "validation building" if 132 <= a.seed <= 135 else "training building" if 100 <= a.seed <= 131 else "new building"
        ui = MissionDashboard(env, f"Gazebo Harmonic  |  building s{a.seed} ({split})  |  "
                              f"PersonNet v4 + TravNet + {a.policy} policy", a.policy, show=a.window, video=video)
        ui.policy = mission or pol
        env.ui = ui
        if video:
            log(f"recording the dashboard to {video}")
        ui.intro(env, a.seed, split)
    n, still, last_xy = 0, 0, (env.x, env.y, env.floor)
    while env.t < limit and n < a.max_decisions:
        t0 = env.t
        if mission is not None:
            if not mission.step():
                complete = mission.complete
                break
            log(f"t={t0:4.0f}s {mission.last}")
        elif not pol.act(env):
            log(f"policy finished the search at t={env.t:.0f}s")
            complete = True
            break
        else:
            log(f"t={t0:4.0f}s {getattr(pol, 'last', '')}")
        n += 1
        moved = env.floor != last_xy[2] or math.hypot(env.x - last_xy[0], env.y - last_xy[1]) > 0.05
        still = 0 if moved else still + 1
        last_xy = (env.x, env.y, env.floor)
        if still >= 15:
            if mission is not None and mission.phase in ("ENTER", "SEARCH"):
                mission._start_return(f"has not moved for 15 decisions at ({env.x:.1f}, {env.y:.1f})")
                still = 0
                continue
            log(f"robot has not moved for 15 decisions at ({env.x:.1f}, {env.y:.1f}): no traversable way out, mission ended")
            break
        if n % 10 == 0:
            log(f"decision {n}: t={env.t:.0f}s floor {env.floor} at ({env.x:.1f}, {env.y:.1f}), "
                f"{sum(t.confirmed for t in env.tracks)} confirmed, {env.n_obs} observations")
    if mission is not None:
        complete = mission.complete
    s = env.score()
    if mission is not None:
        s["site"] = mission.summary(true_xy=env._true, base_r=env.site["base"]["r"])
        st = s["site"]
        log("ACCESS: " + " | ".join(f"{d['name']} {d['status']}" + (f" ({d['why']})" if d["why"] else "")
                                    for d in st["doors"]) +
            f" | entry {st['entry']['name'] if st['entry'] else '-'} | exit {st['exit']['name'] if st['exit'] else '-'}"
            f" | back at base: {'yes' if st['returned_to_base'] else 'NO'}"
            + (f" at t={st['t_home']:.0f}s, way back {st['return_s']:.0f}s ({st['return_reason']})" if st["t_home"] else ""))
    pe = np.array(env.pose_err or [0.0])
    s.update({"noise": a.noise, "slam": not a.no_slam, "pose_err_mean_m": float(pe.mean()),
              "pose_err_p95_m": float(np.percentile(pe, 95)), "pose_err_max_m": float(pe.max())})
    s.update({"policy": a.policy, "decisions": n, "observations": env.n_obs, "wall_time_s": time.time() - t_wall,
              "inference_s_per_obs": env.t_infer / max(env.n_obs, 1), "log": lines})
    log(f"RESULT s{a.seed} {a.policy}: found {s['found']}/{s['survivors']}, false confirmations {s['false_confirmations']}, "
        f"unsafe steps {s['unsafe_steps']}, mission {s['time']:.0f}s, {s['distance']:.0f} m, "
        f"{env.n_obs} observations in {s['wall_time_s'] / 60:.1f} min wall time")
    log(f"position estimate ({'odometry + scan matching' if env.slam else 'odometry only'}, noise x{a.noise:g} of v3.1): "
        f"{env.n_match[0]}/{env.n_match[1]} scans matched, error mean {s['pose_err_mean_m'] * 100:.0f} cm, p95 {s['pose_err_p95_m'] * 100:.0f} cm, max {s['pose_err_max_m'] * 100:.0f} cm")
    rc = s.get("real_robot_check")
    if rc:
        log("real robot (v3.1 rules on the Airy clouds, passive): " + " | ".join(
            f"{k}: geometry {rc[k]['geometry']}, LiDAR {rc[k]['live']}, caught {rc[k]['caught_same_mode']} "
            f"({rc[k]['caught_any_mode']} as any mode), not in geometry {rc[k]['live_not_in_geometry']}"
            for k in ("FLY OVER", "CRAWL", "CROUCH", "BLOCKED")) +
            f" | first aerial: geometry t={rc['first_aerial_geometry_t']}, LiDAR t={rc['first_aerial_live_t']}")
    rp = s.get("real_robot_physics")
    if rp:
        log(f"real robot v1.6 in the building (v16_exec.py, every frame, every surface point): {rp['frames']} frames, "
            f"{rp['collision_frames']} with contact (deepest {rp['max_depth_m'] * 100:.1f} cm), "
            f"{rp['over_opening_frames']} with a support over the opening | hops {rp['hops_live']} by the LiDAR rules + "
            f"{rp['hops_contact']} at contact, crawls {rp['crawls_live']} + {rp['crawls_contact']}, crouches "
            f"{rp['crouches_live']} + {rp['crouches_contact']}, floor flights {rp['floor_flights']}, backed off "
            f"{rp['backed_off']}, turns not made {rp['turns_skipped']}, unresolved {rp['unresolved']}")
    rep = insarag(env, s, t_start, complete)
    s["insarag"] = rep
    s["scan_rejected_at_edge"] = env.n_edge
    log("INSARAG-style report:\n  " + "\n  ".join(rep))
    (out / f"gz_mission_s{a.seed}_{a.policy}{a.tag}_report.txt").write_text("\n".join(rep) + "\n", encoding="utf-8")
    tag = f"_gz_{a.policy}"
    (out / f"gz_mission_s{a.seed}_{a.policy}{a.tag}.json").write_text(json.dumps(s, indent=1, default=float))
    if a.v16_trace:
        import pickle
        with open(out / f"gz_mission_s{a.seed}_{a.policy}{a.tag}_v16trace.pkl", "wb") as fh:
            pickle.dump({"seed": a.seed, "speed": a.speed, "calls": env.v16_trace}, fh)
        if env.modes is not None:                    # the maps at the end, for checking the mode layer offline
            np.savez_compressed(out / f"gz_mission_s{a.seed}_{a.policy}{a.tag}_v16trace_maps.npz",
                                known=env.known, indoor=env.indoor, area=np.stack([env.search_area(g) for g in (0, 1)]),
                                v=env.modes.v, n=env.modes.n, floor=env.modes.floor, tall=env.modes.tall,
                                driven=env.driven, x0=env.x0, y0=env.y0)
    plot([s], [a.policy], {a.policy: env}, tag)
    if ui is not None:
        ui.final(env, s)
        ui.snapshot(out / f"gz_mission_s{a.seed}_{a.policy}{a.tag}_dashboard.png")
        ui.report_card(env, s, rep, out / f"gz_mission_s{a.seed}_{a.policy}{a.tag}_report_card.png")
        ui.close()
    print("->", out)


if __name__ == "__main__":
    main()
