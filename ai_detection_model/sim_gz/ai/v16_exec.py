"""The REAL robot (v1.6) executing the AI's mission in the Gazebo building, with its own size and physics.

The AI drives the Gazebo robot (a 1.04 x 0.68 m box, the size its networks were trained with). This module moves
the real robot along the same path and checks every frame against the building (v16_physics.py):

  * ground modes (drive, crawl, crouch): the body height, pitch and roll are fitted to the floor under the
    wheels / feet (it rides over rubble instead of sinking into it); drive takes steps <= 5 cm, the crawl gait
    <= 12 cm (v3.1 RULES.step / crawlMax); nothing may hang over an opening
  * the live v3.1 decisions on the Airy clouds (live_transitions.py: FLY OVER, CRAWL, CROUCH) are executed
    where the real robot halts for them (stopAt 0.85 m, crawlAt 0.4 m); if the next pose would still collide,
    the robot stops before the contact and picks the mode that fits (counted separately: the LiDAR rules
    missed it)
  * every transformation happens on solid floor clear of the opening (the 1.31 m kneel, the 1.08 m flat
    arms): take-off and landing spots are searched near the AI's spot and checked in every intermediate pose
  * flights (floor changes and hops over obstacles) keep CLEAR (0.10 m) from every surface, props included;
    the cruise height is the lowest one that is free along the whole leg, so it passes under a beam if it
    fits and over it if not; through the slab opening it turns to the yaw that fits the opening best
  * travel (drive / fly) plays at the mission playback speed; servo moves and thrust ramps in real time

Every emitted frame is checked with every surface point of the model (stats()): collisions, frames with a
support over the opening, the deepest contact. Ground truth geometry is used ONLY here, for the physics:
nothing reaches the AI's perception or decisions.
"""

from __future__ import annotations

import math

import numpy as np

import v16
from common import load_truth
from v16_physics import World, collisions, fit_to_ground, robot_points

SLAB, BASE_Z = 3.2, 0.30
STEP, CRAWL_MAX = 0.05, 0.12            # v3.1 RULES: wheel step, crawl gait obstacle
STOP_AT, CRAWL_AT = 0.85, 0.40          # v3.1 RULES: halt distance before transforming / crawling
OPEN_MARGIN = 0.20                      # v3.1 RULES.openMargin: each side of the flight footprint in an opening
CLEAR = 0.10                            # [A] m kept from every surface in flight
LAND_TRIES = 25                          # clear pads tried for one it can drive back from, before the nearest
RUNWAY = 0.6                             # [A] m of path the wheels must fit after a landing (else land further on)
TIGHT_CLEAR = 0.05                      # [A] m, only when no flight exists with CLEAR (counted: tight_hops)
EDGE = 0.15                             # [A] m of floor kept beyond the flat-arm footprint when landing
DWELL = 12                              # path poses (~0.5 m) in a contact stance before standing up again
PAD_BUDGET = 120                        # full pad checks per search (nearest first)
OPEN_R = 0.70                           # m: largest plan radius of any pose (measured 0.681) + 2 cm
OPEN_H = 0.60                           # m: above its tallest pose (0.535)
V_FLY, V_CLIMB, V_DRIVE = 0.5, 0.3, 0.4  # m/s: v3.1 driveTo at openings [A], climb [A], N20 drive (search_env)
FLY_L, FLY_W, FLY_H = 0.84, 1.08, 0.32   # measured flight hull (v16_physics.dims of the 'air' mode)
LIFT_FADE = 0.25                        # m: below this altitude the pose blends from its resting fit to level
LOW_BAND = CRAWL_MAX + CLEAR + 0.04      # m: band top of the rubble a pad may stand among
PAD_Z = 0.15                            # m: below this over a checked pad only the pad check applies
YAW_RATE = math.radians(60)             # [A] rad/s turning in flight
LONG_HOP_Q, LONG_HOP = 150, 8.0         # [A] held up with this many poses queued: fly up to this far along the path
FLAT_RUN = 0.6                          # v3.1 RULES.flatRun: flat ground past the crawl before standing up
NO_FLIP_BACK = 0.5                      # [A] m: at contact, not back to the stance it just left within this
CONTACT_RUN = 1.5                       # [A] m from where it knelt at contact before wheels again (no crawl-wheels-crawl
                                        # while the search robot looks around one rubble patch)
WHEELS_RUN = 1.2                        # [A] m of the planned path the wheels must fit before it stands up from the
                                        # crawl again (no wheels-crawl-wheels flicker across a field of rubble)
HOP_AT = 0.85                           # m from where the search robot takes off over a low obstacle (its "HOP" poses:
                                        # modes.py, the v3.1 fly-over rule on its LiDAR map) at which the real robot
                                        # halts for it (v3.1 stopAt); the search robot is in the air 0.3 m before it


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _template(goal):
    _, s = v16.transition(v16.State(), goal, alt=0.0)
    s.alt = 0.0
    return s


class RealRobot:
    def __init__(self, seed: int, dt=0.05, speed=4.0):
        self.w = World.of_seed(seed)
        self.hole = load_truth(seed)["hole"]
        self.dt, self.speed = dt, speed
        self.st = v16.State()
        self.x = self.y = self.yaw = None
        self.zf = 0.0                    # floor surface the altitude is measured from
        self.hover = False               # between the two halves of a floor flight
        self.wait_at = None              # landed ahead of the AI's robot: hold until it gets there
        self.crawl_until = None          # (x, y, heading) of a live CRAWL obstacle being crossed
        self.done = set()
        self.T = {m: _template(m) for m in ("drive", "crouch", "gait", "air")}
        self.n = {"frames": 0, "collision_frames": 0, "over_opening_frames": 0, "max_depth_m": 0.0,
                  "hops_live": 0, "hops_contact": 0, "crawls_live": 0, "crawls_contact": 0, "crouches_live": 0,
                  "crouches_contact": 0, "floor_flights": 0, "rule_frames": 0, "turns_skipped": 0, "hold_calls": 0, "tight_hops": 0, "shortcuts": 0, "flight_from_here": 0, "backed_off": 0, "takeoff_moved": 0, "landing_moved": 0, "landing_ahead": 0, "landing_drive_back": 0, "replants": 0,
                  "long_hops": 0, "unresolved": 0, "hops_planned": 0, "looks_skipped": 0,
                  "looks_flown": 0, "crouches_overhang": 0}
        self.trans = []                  # every mode change: kind, why, where (checked against the designed barriers)
        self.hits = {}
        self.incidents = []
        self._fit_cache = {}
        self._band_cache = {}
        self._up_cache = {}
        self._open_cache = {}
        self._pad_cache = {}
        self.clear = CLEAR               # flight clearance in use (CLEAR; TIGHT_CLEAR when nothing else flies)
        self.queue = []                  # the AI robot's poses the real robot has not gone through yet
        self.hist = []                   # its own recent track on this floor (x, y, yaw): to back off along
        self._waited = 0
        self._ev_tries = {}
        self._ph_tries = {}
        self._last = None                # last frame and its check result (for standing still)

    # ------------------------------------------------------------------------------------------ placement
    def _idx(self, x, y, z, rad=2.2):
        return self.w.near(np.array([x, y, z]), rad)

    def _place(self, st, x, y, yaw, zf, idx=None):
        """Part matrices and (lift, pitch, roll, info) for state st at (x, y, yaw) over floor zf."""
        if st.alt >= LIFT_FADE:
            m = v16.part_mats(st, x, y, zf, yaw)
            return m, {"over_hole": 0, "step": 0.0}
        g = st
        if st.alt > 0.0:
            g = st.copy()
            g.alt = 0.0
        lift, p, r, info = fit_to_ground(self.w, g, x, y, zf, yaw, idx)
        if st.alt > 0.02:      # just off / onto the ground: from its resting pose on what is under it, levelling out
            f = 1.0 - st.alt / LIFT_FADE
            h0 = v16.ground_height(g)
            m = v16.part_mats(st, x, y, zf, yaw, p * f, r * f, h0 + st.alt + max(0.0, lift - h0) * f)
            return m, {"over_hole": 0, "step": 0.0}
        return v16.part_mats(st, x, y, zf, yaw, p, r, lift + st.alt), info

    @staticmethod
    def _step_limit(st):
        """Tallest support surface for a mode: wheels 5 cm, crawl gait 12 cm; standing on its feet / tyres
        during a transformation the body tilts over up to 12 cm (v3.1 RULES.step / crawlMax)."""
        return STEP if st.node in ("drive", "crouch") else CRAWL_MAX

    def _fits(self, node, x, y, yaw, zf, clear=0.0, stride=3, limit=None):
        """Can the robot stand / drive here in this ground mode? (ok, reason)."""
        st = self.T[node] if isinstance(node, str) else node
        key = (node if isinstance(node, str) else (st.node, tuple(np.round(st.j1, 3)), tuple(np.round(st.j2, 3)),
                                                   round(st.thr, 2), round(st.alt, 3)),
               round(x, 2), round(y, 2), round(yaw, 2), round(zf, 1), clear, stride, limit)
        if key in self._fit_cache:
            return self._fit_cache[key]
        if st.alt <= 0.02 and clear <= 0 and self._open(x, y, zf):
            return True, ""          # nothing but level floor within reach of any pose: cannot touch anything
        idx = self._idx(x, y, zf + 0.4)
        m, info = self._place(st, x, y, yaw, zf, idx)
        res = (True, "")
        if info["over_hole"]:
            res = (False, "over the opening")
        elif info["step"] > (self._step_limit(st) if limit is None else limit) + 0.005:
            res = (False, f"step {info['step']:.2f} m")
        else:
            c = collisions(self.w, st, m, idx, clear=clear, stride=stride)
            if c:
                res = (False, f"{c[0][0]} into {c[0][1]} {c[0][2] * 100:.0f} cm")
        if len(self._fit_cache) > 20000:
            self._fit_cache.clear()
        self._fit_cache[key] = res
        return res

    def _open(self, x, y, zf):
        """Open floor: no world box rises into the cylinder of radius OPEN_R (the robot's largest plan radius in
        any mode, transformation or crawl frame, 0.681 m, + 2 cm) up to OPEN_H (its tallest pose, 0.535 m), and
        the floor under it is solid and level. Then no pose on the ground here can touch anything (exact)."""
        key = (round(x / 0.02), round(y / 0.02), round(zf, 1))
        r = self._open_cache.get(key)
        if r is None:
            x, y = key[0] * 0.02, key[1] * 0.02
            R = OPEN_R + 0.015                       # the key's rounding
            w = self.w
            r = not np.any((w.bmin[:, 0] <= x + R) & (w.bmax[:, 0] >= x - R) & (w.bmin[:, 1] <= y + R) &
                           (w.bmax[:, 1] >= y - R) & (w.bmin[:, 2] <= zf + OPEN_H) & (w.bmax[:, 2] > zf + 0.002))
            if r:
                u = np.arange(-R, R + 1e-9, 0.05)
                gx, gy = np.meshgrid(u, u)
                k = gx ** 2 + gy ** 2 <= R * R
                g = w.ray_down(np.column_stack([x + gx[k], y + gy[k]]), zf + 0.1, zf - 4.0)
                r = bool(np.all(np.abs(g - zf) < 0.002))
            if len(self._open_cache) > 50000:
                self._open_cache.clear()
            self._open_cache[key] = r
        return r

    def _bands(self, x, y, yaw, zf):
        """Altitudes (of the robot's underside, above zf) where the flying robot would come within CLEAR of the
        building at (x, y, yaw): its measured flight hull 0.84 x 1.08 x 0.32 m (arms flat, props) in plan view."""
        key = (round(x, 2), round(y, 2), round(yaw, 2), round(zf, 1), self.clear)
        b = self._band_cache.get(key)
        if b is None:
            b = self.w.blocked(x, y, yaw, FLY_L, FLY_W, FLY_H, self.clear, self._idx(x, y, zf + 1.0, 3.5)) - zf
            self._band_cache[key] = b
        return b

    def _air_free(self, x, y, yaw, zf, alt):
        b = self._bands(x, y, yaw, zf)
        return not np.any((b[:, 0] < alt) & (alt < b[:, 1]))

    @staticmethod
    def _range_free(b, lo, hi):
        return not np.any((b[:, 0] < hi) & (lo < b[:, 1]))

    def _edge_ok(self, x, y, yaw, zf):
        """Floor under the whole flat-arm footprint + EDGE (no part of the robot over the opening)."""
        L, W = 0.84 / 2 + EDGE, 1.08 / 2 + EDGE
        u = np.linspace(-1, 1, 9)
        pts = np.concatenate([np.column_stack([u * L, np.full(9, s * W)]) for s in (-1, 1)] +
                             [np.column_stack([np.full(9, s * L), u * W]) for s in (-1, 1)] + [[[0.0, 0.0]]])
        c, s = math.cos(yaw), math.sin(yaw)
        xy = np.column_stack([x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]])
        g = self.w.ray_down(xy, zf + 0.16, zf - 4.0, self._idx(x, y, zf, 3.0))
        return bool(np.all(g > zf - 0.3))

    def _states_ok(self, states, x, y, yaw, zf):
        """Every pose of a transformation at (x, y, yaw) free of the building (standing: no step limit). Cheapest
        first: open floor; a few key frames on a sparse point set; every 3rd frame; then the exact pass (every frame,
        every point) that decides."""
        if self._open(x, y, zf):
            return True
        for sub, stride in ((states[::12], 8), (states[::3], 3), (states, 1)):
            if not all(self._fits(st, x, y, yaw, zf, stride=stride, limit=9.0)[0] for st in sub):
                return False
        return True

    def _pad_ok(self, x, y, yaw, zf, land=True, wheels=False, st0=None):
        """Memoised (the building does not change): see _pad_ok_exact."""
        key = (round(x, 2), round(y, 2), round(yaw, 2), round(zf, 1), land, wheels,
               None if st0 is None else (st0.node, tuple(np.round(st0.j1, 3)), tuple(np.round(st0.j2, 3))))
        r = self._pad_cache.get(key)
        if r is None:
            if len(self._pad_cache) > 50000:
                self._pad_cache.clear()
            r = self._pad_cache[key] = self._pad_ok_exact(x, y, yaw, zf, land, wheels, st0)
        return r

    def _pad_ok_exact(self, x, y, yaw, zf, land=True, wheels=False, st0=None):
        """A take-off / landing pad: solid floor clear of the opening, every pose of the full transformation
        (drive - kneel - flipped - flat - spun, and back down to the wheels / crawl stance on landing) free of the
        building. st0: take off from this actual state (e.g. out of the crawl) instead of the drive stance."""
        if not self._edge_ok(x, y, yaw, zf):
            return False
        if st0 is not None and not land:
            k = ("up", st0.node, tuple(np.round(st0.j1, 3)), tuple(np.round(st0.j2, 3)))
            if k not in self._up_cache:
                if len(self._up_cache) > 200:
                    self._up_cache.clear()
                self._up_cache[k] = v16.transition(st0, "spun", dt=self.dt)[0]
            return self._states_ok(self._up_cache[k], x, y, yaw, zf)
        down = None
        if land:
            if self._fits("drive", x, y, yaw, zf)[0]:
                down = "drive"                         # _touch_down stands up on the wheels here
            elif not wheels and self._fits("gait", x, y, yaw, zf)[0]:
                down = "gait"                          # ... or straight into the crawl stance
            else:
                return False
        if not hasattr(self, "_pad_states"):
            up, spun = v16.transition(v16.State(), "spun", dt=self.dt)
            self._pad_states = {None: up}
            for g in ("drive", "gait"):
                self._pad_states[g] = up + v16.transition(spun, g, dt=self.dt)[0]
        return self._states_ok(self._pad_states[down], x, y, yaw, zf)

    def _cruise(self, legs, zf, lo, hi, a0=0.0, land=True):
        """Lowest altitude in [lo, hi] at which every (x, y, yaw) of `legs` is free in flight, with the climb from
        a0 at the first point and the descent at the last (below PAD_Z the pad check covers it). None if none."""
        bands = [self._bands(x, y, yw, zf) for x, y, yw in legs]
        allb = np.concatenate(bands)
        for a in sorted({lo} | {float(v) + 0.01 for v in allb[:, 1] if lo < v + 0.01 <= hi}):
            if np.any((allb[:, 0] < a) & (a < allb[:, 1])):
                continue
            # climb / descent at the pads: the low things it stands on / among (rubble <= crawlMax: checked pose by
            # pose for the transformation) are left out; anything taller beside it (a wall, the pile, the
            # overhanging tilted slab) must stay CLEAR from the hull all the way up / down
            b0, b1 = bands[0][bands[0][:, 1] > LOW_BAND], bands[-1][bands[-1][:, 1] > LOW_BAND]
            if not self._range_free(b0, max(PAD_Z, min(a, a0)), max(a, a0)):
                continue
            if land and not self._range_free(b1, PAD_Z, a):
                continue
            return float(a)
        return None

    @staticmethod
    def _leg(x0, y0, w0, x1, y1, w1, step=0.15):
        n = max(2, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / step)) + 1)
        d = _wrap(w1 - w0)
        return [(x0 + (x1 - x0) * k / (n - 1), y0 + (y1 - y0) * k / (n - 1), w0 + d * k / (n - 1)) for k in range(n)]

    # ------------------------------------------------------------------------------------------ emission
    def _emit(self, out, label, check=True, moving=False):
        st = self.st
        idx = self._idx(self.x, self.y, self.zf + st.alt)
        m, info = self._place(st, self.x, self.y, self.yaw, self.zf, idx)
        self.n["frames"] += 1
        c = []
        if check:
            c = collisions(self.w, st, m, idx)
            if c:
                self.n["collision_frames"] += 1
                self.n["max_depth_m"] = max(self.n["max_depth_m"], c[0][2])
                for part, obj, d in c:
                    k = f"{part.split('_')[0]} -> {obj.split('_')[0]}"
                    self.hits[k] = max(self.hits.get(k, 0.0), d)
                if len(self.incidents) < 5000:
                    self.incidents.append((label, round(self.x, 2), round(self.y, 2), round(self.zf, 1),
                                           st.node, [(a, b, round(d, 3)) for a, b, d in c[:3]]))
            lim = self._step_limit(st)
            allow = max(lim, getattr(self, "_allow", None) or lim)
            if not moving or st.alt > 0.02:      # standing / transforming: on whatever it stands on now
                self._allow = max(lim, info["step"]) if st.alt <= 0.02 else None
            else:                                # moving: down from it only, never onto more than its limit
                self._allow = max(lim, min(allow, info["step"]))
            if moving and st.alt <= 0.02 and info["step"] > allow + 0.005:
                self.n["rule_frames"] += 1
                if len(self.incidents) < 5000:
                    self.incidents.append(("step rule: " + label, round(self.x, 2), round(self.y, 2), round(self.zf, 1),
                                           st.node, round(info["step"], 3)))
            if info["over_hole"] and st.alt <= 0.02:
                self.n["over_opening_frames"] += 1
                if len(self.incidents) < 5000:
                    self.incidents.append((label, round(self.x, 2), round(self.y, 2), round(self.zf, 1), st.node,
                                           "support over the opening"))
        parts = [["v16_" + k, *v] for k, v in v16.part_poses(self.st, 0, 0, 0, 0, mats=m).items()]
        for p in parts:                                              # parked prop discs (no thrust)
            if p[3] == -50.0:
                p[1], p[2] = self.x, self.y
        z_base = self.zf + BASE_Z + 0.01 + st.alt                   # the follow camera rides on this pose
        out.append((self.x, self.y, z_base, self.yaw, label, parts))
        self._last = (out[-1], int(bool(check and c)), int(bool(check and info["over_hole"] and st.alt <= 0.02)))

    def _morph(self, out, goal, alt=0.6, label=None):
        fr, st = v16.transition(self.st, goal, dt=self.dt, alt=alt)
        for s in fr:
            self.st = s
            self._emit(out, label or ("REAL ROBOT: " + s.msg))
        self.st = st

    def _travel(self, out, x1, y1, w1, v, label, alt=None, turn_first=False, reverse=False, gait_sign=None):
        """Move (drive or fly) in a straight line at v (x playback speed), turning on the way (or first: to face
        the line, or away from it when reversing)."""
        if turn_first:
            d = _wrap(math.atan2(y1 - self.y, x1 - self.x) + (math.pi if reverse else 0.0) - self.yaw) \
                if math.hypot(x1 - self.x, y1 - self.y) > 0.05 else 0
            n = int(abs(d) / (YAW_RATE * self.speed * self.dt))
            w0 = self.yaw
            for k in range(1, n + 1):
                self.yaw = w0 + d * k / n
                if self.st.node == "gait":
                    self.st = v16.crawl_step(self.st, self.dt * 1.5)
                self._emit(out, label, moving=True)
        x0, y0, w0, a0 = self.x, self.y, self.yaw, self.st.alt
        dist = math.hypot(x1 - x0, y1 - y0)
        dy = _wrap(w1 - w0)
        da = 0.0 if alt is None else alt - a0
        n = max(1, int(math.ceil(max(dist / (v * self.speed), abs(dy) / (YAW_RATE * self.speed),
                                     abs(da) / (V_CLIMB * self.speed)) / self.dt)))
        sgn = self._gait_dir(x0, y0, w0, x1, y1) if gait_sign is None else gait_sign
        for k in range(1, n + 1):
            f = k / n
            self.x, self.y, self.yaw = x0 + (x1 - x0) * f, y0 + (y1 - y0) * f, w0 + dy * f
            if alt is not None:
                self.st.alt = a0 + da * f
            if self.st.node == "gait":
                self.st = v16.crawl_step(self.st, sgn * self.dt * 1.5)
            self._emit(out, label, moving=alt is None)
            if alt is None and gait_sign is None and self.st.alt <= 0.02 and self.st.node in ("drive", "gait", "crouch"):
                if not self.hist or math.hypot(self.x - self.hist[-1][0], self.y - self.hist[-1][1]) > 0.05 or \
                        abs(_wrap(self.yaw - self.hist[-1][2])) > 0.2:   # its own track, to retrace if needed
                    self.hist.append((self.x, self.y, _wrap(self.yaw)))
                    del self.hist[:-150]
        self.yaw = _wrap(self.yaw)

    @staticmethod
    def _gait_dir(x0, y0, w0, x1, y1):
        """+1 crawling forwards, -1 backwards (the gait cycle runs backwards: legs sweep the other way)."""
        return -1.0 if (x1 - x0) * math.cos(w0) + (y1 - y0) * math.sin(w0) < -1e-6 else 1.0

    # ------------------------------------------------------------------------------------------ maneuvers
    def _best_hole_yaw(self):
        h = self.hole
        W, H = h["x1"] - h["x0"], h["y1"] - h["y0"]
        best = None
        for a in np.radians(np.arange(0, 180, 5)):
            ex = 0.84 * abs(math.cos(a)) + 1.08 * abs(math.sin(a))
            ey = 0.84 * abs(math.sin(a)) + 1.08 * abs(math.cos(a))
            m = min(W - ex, H - ey) / 2
            for b in (a, a + math.pi):
                key = (round(m, 2), -abs(_wrap(b - self.yaw)))
                if best is None or key > best[0]:
                    best = (key, _wrap(b), m)
        return best[1], best[2]

    def _find_pad(self, x, y, yaw, zf, reach=1.6, path=None, cheap=None, land=True, budget=PAD_BUDGET):
        """Nearest take-off / landing pad to (x, y): yaws = given, +-90, 180. cheap(px, py, w) is tested before the
        (costly) pad check, path(px, py, w) after it."""
        c = []
        for r in np.arange(0.0, reach + 1e-6, 0.1):
            n = max(1, int(2 * math.pi * r / 0.1))
            for k in range(n):
                t = 2 * math.pi * k / n
                c.append((r, x + r * math.cos(t), y + r * math.sin(t)))
        for r, px, py in c:
            for w in (yaw, yaw + math.pi / 2, yaw - math.pi / 2, yaw + math.pi):
                w = _wrap(w)
                if not self._edge_ok(px, py, w, zf) or (cheap is not None and not cheap(px, py, w)):
                    continue
                budget -= 1                            # nearest first; bounded so a call cannot stall the mission
                if budget < 0:
                    return None
                if (not land or self._pad_ok(px, py, w, zf)) and (path is None or path(px, py, w)):
                    return px, py, _wrap(w)
        return None

    def _heading(self, x1, y1):
        return math.atan2(y1 - self.y, x1 - self.x) if math.hypot(x1 - self.x, y1 - self.y) > 0.05 else self.yaw

    def _line_yaw(self, x1, y1, reverse=False):
        if math.hypot(x1 - self.x, y1 - self.y) <= 0.05:
            return self.yaw
        return _wrap(math.atan2(y1 - self.y, x1 - self.x) + (math.pi if reverse else 0.0))

    def _drive_line_ok(self, x1, y1, node="drive", stride=3, reverse=False):
        """Straight drive (turn on the spot first, then along the line; backwards if reverse) in this ground mode
        is free: the frames _travel(turn_first=True) will play, crawl legs cycling."""
        st = self.st if node == self.st.node else self.T[node]
        dist = math.hypot(x1 - self.x, y1 - self.y)
        w = self._line_yaw(x1, y1, reverse)
        dw = _wrap(w - self.yaw) if dist > 0.05 else 0.0
        nt = int(abs(dw) / (YAW_RATE * self.speed * self.dt))
        allow = self._allow0(st, self.x, self.y, self.yaw)
        for k in range(1, nt + 1):
            if st.node == "gait":
                st = v16.crawl_step(st, self.dt * 1.5)
            ok, allow = self._mv(st, self.x, self.y, self.yaw + dw * k / nt, allow, stride)
            if not ok:
                return False
        n = max(1, int(math.ceil(dist / (V_DRIVE * self.speed) / self.dt)))
        sgn = self._gait_dir(self.x, self.y, w if nt else self.yaw, x1, y1)
        for k in range(1, n + 1):
            if st.node == "gait":
                st = v16.crawl_step(st, sgn * self.dt * 1.5)
            ok, allow = self._mv(st, self.x + (x1 - self.x) * k / n, self.y + (y1 - self.y) * k / n, w, allow, stride)
            if not ok:
                return False
        return True

    def _replant(self, st, phi):
        """Crawl stance -> the stance of gait phase phi, one leg at a time (lift, swing, put down) at the servo rate:
        how a crawling robot re-plants its feet to start the cycle with another leg. (frames, state at the end)."""
        s0 = st.copy()
        s0.phi = phi
        tgt = v16.crawl_step(s0, 0.0)
        rate, dt = v16.P["servoRate"], self.dt
        lift = v16.CRAWL["roll0"] - v16.CRAWL["lift"]
        cur, fr = st.copy(), []
        for i in range(4):
            if abs(cur.j1[i] - tgt.j1[i]) < 1.0 and abs(cur.j2[i] - tgt.j2[i]) < 1.0:
                continue
            for goal1, goal2 in ((cur.j1[i], min(cur.j2[i], lift)), (tgt.j1[i], min(cur.j2[i], lift)),
                                 (tgt.j1[i], tgt.j2[i])):
                while abs(cur.j1[i] - goal1) > 1e-6 or abs(cur.j2[i] - goal2) > 1e-6:
                    cur.j1[i] = v16._approach(cur.j1[i], goal1, rate, dt)
                    cur.j2[i] = v16._approach(cur.j2[i], goal2, rate, dt)
                    fr.append(cur.copy())
        cur.phi = tgt.phi
        return fr, cur

    def _try_replant(self, test):
        """A re-planting (phases 0, 1/4, 1/2, 3/4) after which test() holds; every frame checked. (frames, state)
        or None. test() sees the re-planted state as self.st."""
        if self.st.node != "gait":
            return None
        keep = self.st
        try:
            for phi in (0.0, 0.25, 0.5, 0.75):
                fr, st = self._replant(keep, phi)
                if not fr or not all(self._fits(f, self.x, self.y, self.yaw, self.zf, stride=1)[0] for f in fr):
                    continue
                self.st = st
                if test():
                    return fr, st
        finally:
            self.st = keep
        return None

    def _do_replant(self, out, rp):
        fr, st = rp
        for f in fr:
            self.st = f
            self._emit(out, "REAL ROBOT: RE-PLANTING ITS FEET")
        self.st = st
        self.n["replants"] += 1

    def _wheels_manoeuvre(self, out, cands):
        """On the wheels, without a change of stance: straight on to a later pose of its path 0.4-2 m ahead, or back /
        forward 0.15-0.45 m to clear a corner and then there; every frame checked. The queue index reached, or
        None."""
        for qx, qy, qw, j in cands[:200]:
            d = math.hypot(qx - self.x, qy - self.y)
            if not 0.4 < d < 2.0:
                continue
            if self._drive_line_ok(qx, qy, "drive", stride=1):
                self._travel(out, qx, qy, self._heading(qx, qy), V_DRIVE, "REAL ROBOT: STRAIGHT ON ALONG ITS PATH",
                             turn_first=True)
                return j
            for d0 in (-0.15, -0.3, -0.45, 0.15, 0.3):
                if self._two_leg_ok(d0, qx, qy):
                    self._travel(out, self.x + d0 * math.cos(self.yaw), self.y + d0 * math.sin(self.yaw), self.yaw,
                                 V_DRIVE, "REAL ROBOT: " + ("FORWARD" if d0 > 0 else "BACK") +
                                 " TO CLEAR THE CORNER, THEN TURNING")
                    self._travel(out, qx, qy, self._heading(qx, qy), V_DRIVE, "REAL ROBOT: STRAIGHT ON ALONG ITS PATH",
                                 turn_first=True)
                    return j
        # half turned in a doorway: reverse along its own track (the way it came in, up to 1.2 m), then straight on
        run, px, py, pw, sst = 0.0, self.x, self.y, self.yaw, self.st
        for h in range(len(self.hist) - 1, -1, -1):
            hx, hy, hw = self.hist[h]
            run += math.hypot(hx - px, hy - py)
            if run > 1.2:
                break
            ok, sst = self._segment_ok(sst, px, py, pw, hx, hy, hw, sgn=-1.0)
            px, py, pw = hx, hy, hw
            if not ok:
                break
            if run < 0.15:
                continue
            keep = (self.x, self.y, self.yaw, self.st)
            try:
                self.x, self.y, self.yaw, self.st = hx, hy, hw, sst
                hit = next(((qx, qy, j) for qx, qy, qw, j in cands[:200]
                            if 0.4 < math.hypot(qx - hx, qy - hy) < 2.5 and self._drive_line_ok(qx, qy, "drive", stride=1)),
                           None)
            finally:
                self.x, self.y, self.yaw, self.st = keep
            if hit is not None:
                for bx, by, bw in reversed(self.hist[h:]):
                    self._travel(out, bx, by, bw, V_DRIVE, "REAL ROBOT: BACKING OUT TO TURN", gait_sign=-1.0)
                del self.hist[h:]
                self._travel(out, hit[0], hit[1], self._heading(hit[0], hit[1]), V_DRIVE,
                             "REAL ROBOT: STRAIGHT ON ALONG ITS PATH", turn_first=True)
                return hit[2]
        return None

    def _two_leg_ok(self, d0, qx, qy):
        """Straight ahead (d0 > 0) or back (d0 < 0) along its heading, then turn and drive straight to (qx, qy),
        in its own stance; every frame checked. Clears a door jamb before turning."""
        mx, my = self.x + d0 * math.cos(self.yaw), self.y + d0 * math.sin(self.yaw)
        ok, st = self._segment_ok(self.st, self.x, self.y, self.yaw, mx, my, self.yaw)
        if not ok:
            return False
        keep = (self.x, self.y, self.st)
        try:
            self.x, self.y, self.st = mx, my, st
            return self._drive_line_ok(qx, qy, st.node, stride=1)
        finally:
            self.x, self.y, self.st = keep

    def _morph_ok(self, goal):
        """Every pose of the change of mode, here, is free (standing: no step limit)."""
        fr, _ = v16.transition(self.st, goal, dt=self.dt)
        return all(self._fits(s, self.x, self.y, self.yaw, self.zf, limit=9.0, stride=1)[0] for s in fr)

    def _tr(self, kind, why, **kw):
        self.trans.append(dict(kind=kind, why=why, x=round(float(self.x), 2), y=round(float(self.y), 2),
                               floor=int(round(self.zf / SLAB)), **kw))

    def _floor_flight_out(self, out, up: bool):
        """First half of a floor change: pad, take off, through the opening, hover on the other side. The take-off
        spot is the first one (here, back along its track, or a pad nearby) from which the flight to the opening
        and the climb / descent through it are free."""
        self.n["floor_flights"] += 1
        self._tr("FLOOR FLIGHT", "up" if up else "down")
        zf = self.zf
        h = self.hole
        hx, hy = 0.5 * (h["x0"] + h["x1"]), 0.5 * (h["y0"] + h["y1"])
        hyaw, margin = self._best_hole_yaw()
        top = SLAB + 0.5

        # under the opening: the lowest height from which the climb through it is free (debris below it)
        b_hole = self._bands(hx, hy, hyaw, zf)
        a_hole = next((float(a) for a in np.arange(0.3, SLAB - 0.5, 0.05) if self._range_free(b_hole, a, top)), None) \
            if up else 0.3

        def plan(x0, y0, w0):
            leg = self._leg(x0, y0, w0, hx, hy, hyaw)
            if up:      # under the slab: below its underside (3.0 m), then straight up through the opening
                if a_hole is None:
                    return None
                return self._cruise(leg, zf, a_hole, SLAB - 0.2 - FLY_H - CLEAR, land=False)
            return self._cruise(leg, zf, 0.3, 1.5, land=False)

        choice = None
        ok_plan = lambda x0, y0, w0: plan(x0, y0, w0) is not None           # noqa: E731
        for j, x0, y0, w0, first in self._takeoff_spots(n=4, accept=ok_plan):
            choice = ("spot", j, x0, y0, w0, plan(x0, y0, w0), first, False)
            break
        if choice is None:
            # a pad nearby, reached on a straight line forwards or backwards (no 180 deg turn in a tight spot),
            # in the narrow drive stance if it can change to it here; then the turn to the take-off heading
            first = "drive" if self.st.node != "drive" and self._morph_ok("drive") else None
            node = first or self.st.node
            route = {}

            def reach(px, py, w):
                for rev in (False, True):
                    if self._drive_line_ok(px, py, node, stride=1, reverse=rev):
                        wl = self._line_yaw(px, py, rev)
                        ok, s1 = self._turn_ok(self.T[node], px, py, wl, _wrap(w - wl))
                        if ok and self._pad_ok(px, py, w, zf, land=False, st0=s1):
                            route["rev"] = rev
                            return True
                return False
            pad = self._find_pad(self.x, self.y, self.yaw, zf, cheap=ok_plan, path=reach, land=False)
            if pad is not None:
                choice = ("pad", None, pad[0], pad[1], pad[2], plan(*pad), first, route["rev"])
        if choice is None:
            self.n["unresolved"] += 1
            self.incidents.append(("no clear take-off for the floor flight", round(self.x, 2), round(self.y, 2), zf))
            choice = ("spot", None, self.x, self.y, self.yaw, 1.2 if up else 0.6, None, False)
        kind, j, px, py, pw, a1, first, rev = choice
        if first:
            self._morph(out, first)
        if kind == "spot" and isinstance(j, tuple):
            self.n["backed_off"] += 1
            self._travel(out, j[1], j[2], self.yaw, V_DRIVE, "REAL ROBOT: TO ROOM TO TRANSFORM")
        elif kind == "spot" and j is not None:
            self.n["backed_off"] += 1
            for qx, qy, qw in reversed(self.hist[j:]):
                self._travel(out, qx, qy, qw, V_DRIVE, "REAL ROBOT: BACKING OFF TO TRANSFORM", gait_sign=-1.0)
        elif kind == "pad":
            self.n["takeoff_moved"] += 1
            self._travel(out, px, py, self._line_yaw(px, py, rev), V_DRIVE,
                         "REAL ROBOT: REVERSING TO A CLEAR TAKE-OFF SPOT" if rev else "REAL ROBOT: TO A CLEAR TAKE-OFF SPOT",
                         turn_first=True, reverse=rev)
        if abs(_wrap(pw - self.yaw)) > 0.05:
            self._travel(out, px, py, pw, V_DRIVE, "REAL ROBOT: TURNING TO TRANSFORM")
        self.hist = []
        self._morph(out, "air", alt=min(a1, 0.6), label=None)
        msg = f"REAL ROBOT: FLYING TO THE OPENING (yaw fits it, {margin * 100:.0f} cm each side)"
        self._travel(out, self.x, self.y, self.yaw, V_FLY, msg, alt=a1)
        self._travel(out, hx, hy, hyaw, V_FLY, msg)
        if up:
            self._travel(out, hx, hy, hyaw, V_FLY, "REAL ROBOT: CLIMBING THROUGH THE OPENING", alt=top)
            self.zf, self.st.alt = self.zf + SLAB, self.st.alt - SLAB
        else:
            # lowest hover height under the opening that is free all the way down from the slab
            zf0 = zf - SLAB
            self.zf, self.st.alt = zf0, self.st.alt + SLAB
            low, b = 1.5, self._bands(hx, hy, hyaw, zf0)
            for a in np.arange(0.6, SLAB, 0.05):
                if self._range_free(b, a, SLAB + a1):
                    low = float(a)
                    break
            self._travel(out, hx, hy, hyaw, V_FLY, "REAL ROBOT: DESCENDING THROUGH THE OPENING", alt=low)
        self.hover = True

    def _land(self, out, gx, gy, gyaw, label="REAL ROBOT: LANDING"):
        """From the hover: nearest pad to the AI's landing spot, fly there clear of everything, land, transform,
        drive to the AI's spot if the pad is not on it."""
        zf = self.zf
        best, first, n_ok = None, None, 0
        # nearest pad from which it can drive (or crawl) to the AI's spot; else the nearest pad at all (it would
        # otherwise land beside the opening and hop back to the search robot's path a few seconds later)
        for r in np.arange(0.0, 2.01, 0.1):
            n = max(1, int(2 * math.pi * r / 0.1))
            for k in range(n):
                t = 2 * math.pi * k / n
                px, py = gx + r * math.cos(t), gy + r * math.sin(t)
                for w in (self.yaw, gyaw, self.yaw + math.pi / 2, self.yaw - math.pi / 2):
                    w = _wrap(w)
                    if not self._edge_ok(px, py, w, zf):
                        continue
                    a = self._cruise(self._leg(self.x, self.y, self.yaw, px, py, w), zf, 0.3, 2.2, a0=self.st.alt)
                    if a is not None and self._pad_ok(px, py, w, zf):
                        first = first or (px, py, w, a)
                        n_ok += 1
                        if r < 0.06 or self._drive_back_ok(px, py, w, gx, gy):
                            best = (px, py, w, a)
                        break
                if best or n_ok >= LAND_TRIES:
                    break
            if best or n_ok >= LAND_TRIES:
                break
        if best is None and first is not None:
            best = first
        elif best is not None and first is not None and best is not first:
            self.n["landing_drive_back"] += 1
        if best is None:
            self.n["unresolved"] += 1
            self.incidents.append(("no landing pad", round(gx, 2), round(gy, 2), zf))
            best = (gx, gy, gyaw, max(self.st.alt, 0.5))
        px, py, w, a = best
        if math.hypot(px - gx, py - gy) > 0.05:
            self.n["landing_moved"] += 1
        self._travel(out, self.x, self.y, self.yaw, V_FLY, "REAL ROBOT: FLYING TO A CLEAR LANDING SPOT", alt=a)
        self._travel(out, px, py, w, V_FLY, "REAL ROBOT: FLYING TO A CLEAR LANDING SPOT")
        self._touch_down(out)
        self.hover = False
        if math.hypot(px - gx, py - gy) > 0.05:
            if self._drive_line_ok(gx, gy, self.st.node):
                self._travel(out, gx, gy, self._heading(gx, gy), V_DRIVE, "REAL ROBOT: DRIVING TO THE SEARCH ROBOT'S SPOT",
                             turn_first=True)

    def _drive_back_ok(self, px, py, w, gx, gy):
        """After landing on (px, py, w): can it drive (or crawl) straight to the AI's spot (gx, gy)?"""
        keep = (self.x, self.y, self.yaw)
        try:
            self.x, self.y, self.yaw = px, py, w
            node = "drive" if self._fits("drive", px, py, w, self.zf)[0] else "gait"
            return self._fits(node, gx, gy, self._line_yaw(gx, gy, False), self.zf)[0] and self._drive_line_ok(gx, gy, node)
        finally:
            self.x, self.y, self.yaw = keep

    def _takeoff_spot(self):
        return next(self._takeoff_spots(), None)

    def _takeoff_spots(self, n=3, accept=None):
        """Where to transform for a flight: here (4 headings: turning on the spot must be free too), else an
        earlier point of its own track within 3 m, reached by retracing the track backwards (positions and headings,
        as a skid-steer robot reverses); first in the stance it is in, then in the narrow drive stance (0.32 m wide
        against 0.744 m in the crawl) if it can change to it here. accept(x, y, yaw): the flight from there is free
        (only accepted spots count towards n). Yields (hist index or None, x, y, yaw, stance to change to or None)."""
        def here_ok(x, y, yaw, st):
            for d in (0.0, math.pi / 2, -math.pi / 2, math.pi):
                w = _wrap(yaw + d)
                if accept is not None and not accept(x, y, w):
                    continue
                ok, s1 = self._turn_ok(st, x, y, yaw, d)
                if ok and self._pad_ok(x, y, w, self.zf, land=False, st0=s1):
                    return w
            return None
        stances = [(None, self.st)]
        if self.st.node == "gait" and self._morph_ok("drive"):
            stances.append(("drive", self.T["drive"]))
        for first, st0 in stances:
            w = here_ok(self.x, self.y, self.yaw, st0)
            if w is not None and n > 0:
                yield None, self.x, self.y, w, first
                n -= 1
            run, px, py, pw, last = 0.0, self.x, self.y, self.yaw, (self.x, self.y)
            sst = st0
            for j in range(len(self.hist) - 1, -1, -1):
                hx, hy, hw = self.hist[j]
                run += math.hypot(hx - px, hy - py)
                if run > 3.0:
                    break
                ok, sst = self._segment_ok(sst, px, py, pw, hx, hy, hw, sgn=-1.0)   # retracing: gait backwards
                px, py, pw = hx, hy, hw
                if not ok:
                    break
                if math.hypot(hx - last[0], hy - last[1]) < 0.04 and j != 0:
                    continue
                last = (hx, hy)
                w = here_ok(hx, hy, hw, sst)
                if w is not None and n > 0:
                    yield j, hx, hy, w, first
                    n -= 1
            # straight ahead or back along its heading (a plain crawl / drive, every frame checked)
            for sgn in (1.0, -1.0):
                px, py, sst = self.x, self.y, st0
                for k in range(1, 13):
                    sx, sy = self.x + sgn * 0.1 * k * math.cos(self.yaw), self.y + sgn * 0.1 * k * math.sin(self.yaw)
                    ok, sst = self._segment_ok(sst, px, py, self.yaw, sx, sy, self.yaw)
                    px, py = sx, sy
                    if not ok or n <= 0:
                        break
                    w = here_ok(sx, sy, self.yaw, sst)
                    if w is not None:
                        yield ("line", sx, sy), sx, sy, w, first
                        n -= 1

    def _step_at(self, st, x, y, yaw):
        """Height of the highest support surface under the robot in state st here."""
        if self._open(x, y, self.zf):
            return 0.0
        return self._place(st, x, y, yaw, self.zf, self._idx(x, y, self.zf + 0.4))[1]["step"]

    def _allow0(self, st, x, y, yaw):
        """Step allowance at the start of a move: the stance's limit, or what it already stands on if higher (it
        may roll / crawl down off it, never onto anything higher than its limit)."""
        lim = self._step_limit(st)
        if st.alt > 0.02:
            return lim
        ok, why = self._fits(st, x, y, yaw, self.zf, stride=1)
        if ok or not why.startswith("step"):
            return lim
        return max(lim, self._step_at(st, x, y, yaw))

    def _mv(self, st, x, y, yaw, allow, stride=1):
        """One frame of a move under the step allowance: (ok, allowance after it)."""
        lim = self._step_limit(st)
        if allow <= lim + 1e-9:
            return self._fits(st, x, y, yaw, self.zf, stride=stride)[0], lim
        if not self._fits(st, x, y, yaw, self.zf, stride=stride, limit=allow)[0]:
            return False, allow
        return True, max(lim, min(allow, self._step_at(st, x, y, yaw)))

    def _turn_ok(self, st, x, y, w0, d):
        """The frames _travel plays turning on the spot by d from w0 in state st (crawl legs cycling), each checked
        with every point and the stance's step rule. (ok, state at the end)."""
        d = _wrap(_wrap(w0 + d) - w0)                     # the way _travel will turn
        if abs(d) <= 0.05:
            return True, st
        n = max(1, int(math.ceil(abs(d) / (YAW_RATE * self.speed) / self.dt)))
        allow = self._allow0(st, x, y, w0)
        for k in range(1, n + 1):
            if st.node == "gait":
                st = v16.crawl_step(st, self.dt * 1.5)
            ok, allow = self._mv(st, x, y, w0 + d * k / n, allow)               # a turn is a move: step rule
            if not ok:
                return False, st
        return True, st

    def _segment_ok(self, st, x0, y0, w0, x1, y1, w1, sgn=None):
        """The frames _travel would emit driving (x0, y0, w0) -> (x1, y1, w1) in state st, each checked with every
        point and the stance's step rule. (ok, state at the end)."""
        dist = math.hypot(x1 - x0, y1 - y0)
        dy = _wrap(w1 - w0)
        n = max(1, int(math.ceil(max(dist / (V_DRIVE * self.speed), abs(dy) / (YAW_RATE * self.speed)) / self.dt)))
        sgn = self._gait_dir(x0, y0, w0, x1, y1) if sgn is None else sgn
        allow = self._allow0(st, x0, y0, w0)
        for k in range(1, n + 1):
            f = k / n
            if st.node == "gait":
                st = v16.crawl_step(st, sgn * self.dt * 1.5)
            ok, allow = self._mv(st, x0 + (x1 - x0) * f, y0 + (y1 - y0) * f, w0 + dy * f, allow)
            if not ok:
                return False, st
        return True, st

    def _climb_ok(self, x, y, yaw, to=0.6):
        """Room to lift off here: the flight hull keeps CLEAR from everything taller than rubble up to `to`."""
        b = self._bands(x, y, yaw, self.zf)
        return self._range_free(b[b[:, 1] > LOW_BAND], PAD_Z, to)

    def _touch_down(self, out):
        """Land and stand up on the wheels, or straight into the crawl stance if the ground needs it."""
        self.hist = [(self.x, self.y, self.yaw)]
        ok = self._fits("drive", self.x, self.y, self.yaw, self.zf)[0]
        self._morph(out, "drive" if ok else "gait")

    def _hop(self, out, cands, live: bool, obstacle=None, max_d=4.0, why=None, heading=None):
        """Fly over what is ahead: the first candidate (x, y, yaw, tag) beyond it that is a clear pad, at the lowest
        altitude free along the whole hop (under a beam if it fits, over it if not). Returns the tag or None."""
        zf = self.zf
        cands = list(cands)
        # land where it can drive on (wheels fit for the next RUNWAY m of the path: no second hop straight after),
        # else where it can drive off, else crawl
        plan = [(m, c, True, True) for m, c in enumerate(cands)] + [(m, c, True, False) for m, c in enumerate(cands)] + \
               [(m, c, False, False) for m, c in enumerate(cands)]
        found = None
        runway_ok = {}
        for j, x0, y0, w0, first in self._takeoff_spots(n=6):  # here, back along its track, or straight on
            for m, (qx, qy, qw, tag), wheels, runway in plan:
                d = math.hypot(qx - x0, qy - y0)
                if d < 0.6 or d > max_d:
                    continue
                if runway:
                    if m not in runway_ok:
                        # along the queued poses and on along its planned path (not 'fine' where the queue ends)
                        runway_ok[m] = self._run_ahead("drive", qx, qy, self._look(cands[m + 1:]), RUNWAY) >= RUNWAY
                    if not runway_ok[m]:
                        continue
                if obstacle is not None:
                    ox, oy = obstacle
                    # "beyond": along the search robot's own crossing if known (a take-off spot backed off to the
                    # side would make "beyond" point along the obstacle), else from the take-off spot
                    hd = heading if heading is not None else math.atan2(oy - y0, ox - x0)
                    if math.cos(hd) * (qx - ox) + math.sin(hd) * (qy - oy) < 0.55:
                        continue
                a = self._cruise(self._leg(x0, y0, w0, qx, qy, qw), zf, 0.15, 2.4)   # cheap first
                if a is not None and self._pad_ok(qx, qy, qw, zf, wheels=wheels):
                    found = (j, x0, y0, w0, qx, qy, qw, tag, a, first)
                    break
            if found:
                break
        if found is None:                                    # no straight flight: one that keeps off a wall
            found = self._hop_dogleg(cands, obstacle, max_d=max_d, heading=heading)
        if found is None and obstacle is not None:
            # every spot so far was beside something too tall to climb past (it drove up along the obstacle's side:
            # 16/12, s3139, the U of debris): turn away from the obstacle, drive off to room, take off there
            found = self._hop_from(self._away_spots(obstacle, heading), cands, plan, obstacle, heading, max_d,
                                   runway_ok)
        if found is None:
            if self.clear == CLEAR:                          # nothing with 10 cm: once more with 5 cm all round
                self.clear = TIGHT_CLEAR
                try:
                    tag = self._hop(out, cands, live, obstacle, max_d, why, heading)
                finally:
                    self.clear = CLEAR
                if tag is not None:
                    self.n["tight_hops"] += 1
                return tag
            return None
        j, x0, y0, w0, qx, qy, qw, tag, a, first = found[:10]
        via = found[10] if len(found) > 10 else []
        if True:                                             # noqa: SIM108 (kept flat for reading)
            self.n["hops_live" if live else "hops_contact"] += 1
            why = why or ("LiDAR RULE" if live else "CONTACT AHEAD")
            self._tr("FLY OVER", why, to=(round(qx, 2), round(qy, 2)),
                     obstacle=None if obstacle is None else (round(obstacle[0], 2), round(obstacle[1], 2)))
            if first:                                        # narrow drive stance first (checked: _morph_ok)
                self._morph(out, first)
            if isinstance(j, tuple) and j[0] == "away":     # turned away from the obstacle, to room to transform
                self.n["backed_off"] += 1
                self.n["away_takeoffs"] = self.n.get("away_takeoffs", 0) + 1
                if abs(_wrap(j[3] - self.yaw)) > 0.05:
                    self._travel(out, self.x, self.y, j[3], V_DRIVE, "REAL ROBOT: TURNING AWAY TO TRANSFORM")
                self._travel(out, j[1], j[2], j[3], V_DRIVE, "REAL ROBOT: TO ROOM TO TRANSFORM")
            elif isinstance(j, tuple):                       # straight along its heading to room to transform
                self.n["backed_off"] += 1
                self._travel(out, j[1], j[2], self.yaw, V_DRIVE, "REAL ROBOT: TO ROOM TO TRANSFORM")
            elif j is not None:                              # reverse along its own track to the spot
                self.n["backed_off"] += 1
                for hx, hy, hw in reversed(self.hist[j:]):
                    self._travel(out, hx, hy, hw, V_DRIVE, "REAL ROBOT: BACKING OFF TO TRANSFORM", gait_sign=-1.0)
                del self.hist[j:]
            if abs(_wrap(w0 - self.yaw)) > 0.05:             # turn on the spot to where the arms have room
                self._travel(out, x0, y0, w0, V_DRIVE, "REAL ROBOT: TURNING TO TRANSFORM")
            self._morph(out, "air", alt=a)
            for vx, vy, vw in via:                           # off the wall first, along, then to the pad
                self._travel(out, vx, vy, vw, V_FLY, f"REAL ROBOT: FLYING OVER ({why}), {a:.2f} m UP, CLEAR OF THE WALL")
            self._travel(out, qx, qy, qw, V_FLY, f"REAL ROBOT: FLYING OVER ({why}), {a:.2f} m UP")
            self._touch_down(out)
            return tag
        return None

    def _hop_from(self, spots, cands, plan, obstacle, heading, max_d, runway_ok):
        """_hop's search over the given take-off spots (same checks): the found tuple or None."""
        zf = self.zf
        for j, x0, y0, w0, first in spots:
            for m, (qx, qy, qw, tag), wheels, runway in plan:
                d = math.hypot(qx - x0, qy - y0)
                if d < 0.6 or d > max_d:
                    continue
                if runway:
                    if m not in runway_ok:
                        runway_ok[m] = self._run_ahead("drive", qx, qy, self._look(cands[m + 1:]), RUNWAY) >= RUNWAY
                    if not runway_ok[m]:
                        continue
                ox, oy = obstacle
                hd = heading if heading is not None else math.atan2(oy - y0, ox - x0)
                if math.cos(hd) * (qx - ox) + math.sin(hd) * (qy - oy) < 0.55:
                    continue
                a = self._cruise(self._leg(x0, y0, w0, qx, qy, qw), zf, 0.15, 2.4)
                if a is not None and self._pad_ok(qx, qy, qw, zf, wheels=wheels):
                    return (j, x0, y0, w0, qx, qy, qw, tag, a, first)
        return None

    def _away_spots(self, obstacle, heading=None, n=8):
        """Take-off spots off to the side of / back from an obstacle: turn on the spot to a heading away from it
        (back along the crossing, or 45 / 90 deg off that), drive 0.2-1.0 m straight (every frame checked), with
        room there to climb 0.6 m and transform. Yields (("away", x, y, heading driven), x, y, yaw, None)."""
        ox, oy = obstacle
        back = _wrap((heading if heading is not None else math.atan2(oy - self.y, ox - self.x)) + math.pi)
        for off in (0.0, math.pi / 4, -math.pi / 4, math.pi / 2, -math.pi / 2):
            wd = _wrap(back + off)
            ok, st = self._turn_ok(self.st, self.x, self.y, self.yaw, _wrap(wd - self.yaw))
            if not ok:
                continue
            px, py = self.x, self.y
            for k in range(2, 11):
                sx, sy = self.x + 0.1 * k * math.cos(wd), self.y + 0.1 * k * math.sin(wd)
                ok, st = self._segment_ok(st, px, py, wd, sx, sy, wd)
                px, py = sx, sy
                if not ok:
                    break
                if k % 2:
                    continue
                for d in (0.0, math.pi / 2, -math.pi / 2, math.pi):
                    w = _wrap(wd + d)
                    if not self._climb_ok(sx, sy, w, 0.6):
                        continue
                    ok2, s1 = self._turn_ok(st, sx, sy, wd, d)
                    if ok2 and self._pad_ok(sx, sy, w, self.zf, land=False, st0=s1):
                        yield ("away", sx, sy, wd), sx, sy, w, None
                        n -= 1
                        break
                if n <= 0:
                    return

    def _route_leg(self, pts):
        leg = []
        for a, b in zip(pts, pts[1:]):
            seg = self._leg(*a, *b)
            leg += seg if not leg else seg[1:]
        return leg

    def _hop_dogleg(self, cands, obstacle=None, max_pads=30, max_d=4.0, heading=None):
        """A flight that is not a straight line: take off, move off the line by 0.3 / 0.5 m (away from a wall),
        heading along the flight or sideways (0.83 m across instead of 1.08 m), fly along, then to the pad.
        Same checks as a straight hop (hull clearance at every point, pads). found tuple + via points, or None."""
        zf = self.zf
        spots = list(self._takeoff_spots(n=6))
        if not spots:
            return None
        pads, seen = [], set()
        for qx, qy, qw, tag in cands:
            k = (round(qx / 0.15), round(qy / 0.15))
            if k in seen:
                continue
            seen.add(k)
            if not any(0.6 <= math.hypot(qx - s[1], qy - s[2]) <= max_d for s in spots):
                continue
            if obstacle is not None:
                ox, oy = obstacle
                hd = heading if heading is not None else math.atan2(oy - spots[0][2], ox - spots[0][1])
                if math.cos(hd) * (qx - ox) + math.sin(hd) * (qy - oy) < 0.55:
                    continue
            for wheels in (True, False):
                if self._pad_ok(qx, qy, qw, zf, wheels=wheels):
                    pads.append((qx, qy, qw, tag))
                    break
            if len(pads) >= max_pads:
                break
        for j, x0, y0, w0, first in spots:
            for qx, qy, qw, tag in pads:
                L = math.hypot(qx - x0, qy - y0)
                if L < 0.6 or L > max_d:
                    continue
                ux, uy = (qx - x0) / L, (qy - y0) / L
                h = math.atan2(uy, ux)
                for wf in (h + math.pi / 2, h):
                    for o in (0.0, 0.3, -0.3, 0.5, -0.5):
                        via = [(x0 - o * uy, y0 + o * ux, _wrap(wf)), (qx - o * uy, qy + o * ux, _wrap(wf))]
                        a = self._cruise(self._route_leg([(x0, y0, w0)] + via + [(qx, qy, qw)]), zf, 0.15, 2.4)
                        if a is not None:
                            return (j, x0, y0, w0, qx, qy, qw, tag, a, first, via)
        return None

    # ------------------------------------------------------------------------------------------ main step
    def frames(self, poses, events=(), path=(), floor=0):
        """poses: the AI's Gazebo robot path for this animation call [(x, y, z, yaw, mode)], world frame.
        events: live real-robot decisions (dicts with action, x, y, floor, _id) in the same frame.
        path: the AI's planned path ahead [(x, y)], world frame. Returns frames (x, y, z, yaw, label, parts).
        The real robot works through the AI robot's path in order (a queue kept across calls): it can hold back
        (a turn it cannot make on rubble, an obstacle with no landing beyond it yet) and catch up later."""
        out = []
        if not poses and not self.queue:
            return out
        if self.x is None:
            x, y, z, yaw, _ = poses[0]
            self.x, self.y, self.yaw = x, y, yaw
            self.zf = round((z - BASE_Z - 0.01) / SLAB) * SLAB
        self.queue += list(poses)
        path_pts = self._path_pts(path)
        self._plan = path_pts
        if self.wait_at is not None and poses:               # the AI re-planned away from where it is waiting
            wx, wy = self.wait_at
            if min(math.hypot(px - wx, py - wy) for px, py, *_ in list(poses) + path_pts) > 0.5:
                self.wait_at, self._waited = None, 0
        Q = self.queue
        blocked = None
        while Q:
            x, y, z, yaw, mode = Q[0]
            if mode == "FLY":                                   # floor change: one maneuver for the whole run
                j = 0
                while j + 1 < len(Q) and Q[j + 1][4] == "FLY":
                    j += 1
                zf_to = round((Q[j][2] - BASE_Z - 0.01) / SLAB) * SLAB
                if not self.hover and abs(zf_to - self.zf) > 1.0:
                    self._floor_flight_out(out, up=zf_to > self.zf)
                del Q[:j + 1]
                continue
            if self.hover:                                      # second half: land near the end of the move
                k = 0
                while k + 1 < len(Q) and Q[k + 1][4] != "FLY" and \
                        math.hypot(Q[k + 1][0] - Q[k][0], Q[k + 1][1] - Q[k][1]) > 1e-3:
                    k += 1
                # land where the path after the landing can be driven or crawled (RUNWAY m), up to 3 m further on
                # (it is flying anyway): no take-off again straight after the landing
                k2, run = k, 0.0
                while True:
                    ahead = [(q[0], q[1], q[3], i) for i, q in enumerate(Q[k2 + 1:k2 + 60]) if q[4] != "FLY"]
                    if any(self._run_ahead(nd, Q[k2][0], Q[k2][1], ahead, RUNWAY) >= RUNWAY for nd in ("drive", "gait")):
                        break
                    if k2 + 1 >= len(Q) or Q[k2 + 1][4] == "FLY" or run > 3.0:
                        k2 = k
                        break
                    run += math.hypot(Q[k2 + 1][0] - Q[k2][0], Q[k2 + 1][1] - Q[k2][1])
                    k2 += 1
                if k2 != k:
                    self.n["landing_ahead"] += 1
                self._land(out, Q[k2][0], Q[k2][1], Q[k2][3])
                del Q[:k2 + 1]
                continue
            if self.wait_at is not None:                        # landed ahead: hold until the AI's robot is here
                d = math.hypot(x - self.wait_at[0], y - self.wait_at[1])
                self._waited += 1
                if d > 0.35 and not (self._waited > 120 and d > 1.5):
                    self._hold(out, "REAL ROBOT: WAITING FOR THE SEARCH ROBOT")
                    Q.pop(0)
                    continue
                self.wait_at, self._waited = None, 0
                if d <= 0.35:
                    Q.pop(0)
                    continue
            # the search robot hops a low obstacle just ahead (its "HOP" poses): the real robot flies over it too
            hk = self._hop_ahead(Q)
            if hk is not None:
                r = self._planned_hop(out, Q, hk, events)
                if r == "skip":
                    continue
                if isinstance(r, int):
                    del Q[:r + 1]
                    continue
                blocked = r
                break
            # land only where the search robot has really been (its planned path may change): if that does not
            # reach past the obstacle yet, hold until it does
            cands = []
            for j, q in enumerate(Q[1:]):
                if q[4] == "FLY":
                    break
                cands.append((q[0], q[1], q[3], j))
            r = self._step(out, x, y, yaw, mode, cands, events, floor)
            if r in ("ok", "skip"):
                Q.pop(0)
            elif r == "path":                                   # landed on the planned path ahead: wait there
                self.wait_at, self._waited = (self.x, self.y), 0
                Q.pop(0)
            elif isinstance(r, int):                            # landed on a later pose of the queue
                del Q[:r + 2]
            else:
                f = next((j for j, q in enumerate(Q) if q[4] == "FLY"), None)
                if f is not None:                               # the search robot flies on from here: so does
                    self.n["flight_from_here"] += 1            # the real one, from where it stands
                    del Q[:f]
                    continue
                blocked = r
                break
        # waiting for the search robot's own hop (up looking, or a landing beyond it) is not being held up: no long
        # hop then (16/12, s3138: a 0.6 m flight beside the ridge to where the search robot would land after a look)
        hop_wait = isinstance(blocked, str) and blocked.startswith(("THE SEARCH ROBOT IS UP", "LiDAR: LOW OBSTACLE"))
        self._lh_try = getattr(self, "_lh_try", 0) + (blocked is not None and len(Q) > LONG_HOP_Q and not hop_wait)
        if blocked is not None and not hop_wait and len(Q) > LONG_HOP_Q and Q[0][4] != "FLY" and \
                self._lh_try % 8 == 1:
            # held up while the search robot drives on: fly (every frame checked) to a clear pad further along its
            # path, up to LONG_HOP m ahead, instead of falling a room behind
            cands = []
            for j, q in enumerate(Q[1:]):
                if q[4] == "FLY":
                    break
                cands.append((q[0], q[1], q[3], j))
            r = self._hop(out, cands[len(cands) // 3:], live=False, max_d=LONG_HOP, why="HELD UP: LONG HOP")
            if not isinstance(r, int):                      # nothing that far along (a wall between): any pad on
                r = self._hop(out, cands, live=False, max_d=LONG_HOP, why="HELD UP: LONG HOP")   # past the obstacle
            if isinstance(r, int):
                self.n["long_hops"] += 1
                del Q[:r + 2]
                blocked = None
        if blocked is not None:
            self.n["hold_calls"] += 1
            self._hold(out, "REAL ROBOT: HOLDING (" + blocked + ")")
        if len(Q) > 600:                                        # never let it fall a whole room behind
            self.n["unresolved"] += 1
            self.incidents.append(("left behind: moved to the search robot", round(self.x, 2), round(self.y, 2),
                                   self.zf, blocked))
            x, y, z, yaw, _ = Q[-1]
            self.x, self.y, self.yaw = x, y, yaw
            self.zf = round((z - BASE_Z - 0.01) / SLAB) * SLAB
            Q.clear()
        return out

    def _hop_ahead(self, Q, look=80):
        """Index of the search robot's first 'HOP' pose ahead in the queue if it is within HOP_AT of the real robot
        (before any floor flight), else None."""
        for k, q in enumerate(Q[:look]):
            if q[4] == "FLY":
                return None
            if q[4] == "HOP":
                return k if math.hypot(q[0] - self.x, q[1] - self.y) <= HOP_AT or k == 0 else None
        return None

    def _planned_hop(self, out, Q, k, events):
        """The search robot is in the air over a low obstacle from Q[k] (modes.py: the v3.1 fly-over rule on its
        LiDAR map). Fly over it onto its path beyond (every frame checked, as any hop): a queue index on success,
        'skip' when the search robot only looked over it and came back (the run is dropped), or a reason to hold."""
        j = k
        while j + 1 < len(Q) and Q[j + 1][4] == "HOP":
            j += 1
        mid = Q[(k + j) // 2]
        ox, oy = mid[0], mid[1]
        after = []
        for m in range(j + 1, len(Q)):
            if Q[m][4] == "FLY":
                break
            after.append((Q[m][0], Q[m][1], Q[m][3], m))
        key = (round(ox, 1), round(oy, 1))
        if not after:                                       # still up there, looking: wait for where it goes
            return "THE SEARCH ROBOT IS UP OVER THE OBSTACLE, LOOKING"
        dx, dy = Q[j][0] - Q[k][0], Q[j][1] - Q[k][1]
        hd = math.atan2(dy, dx) if math.hypot(dx, dy) > 0.1 else math.atan2(oy - self.y, ox - self.x)
        beyond = [c for c in after if math.cos(hd) * (c[0] - ox) + math.sin(hd) * (c[1] - oy) >= 0.45]
        # landed near where it took off (< 1 m; a crossing lands >= 1.3 m on: the obstacle + 0.30 + 0.60 m): it only
        # looked, whatever it drives to next (16/12, s3138: its drive on along the ridge read as "beyond" -> a 1 m
        # flight beside the ridge, crossing nothing)
        p0 = (Q[k - 1][0], Q[k - 1][1]) if k > 0 else (self.x, self.y)
        if math.hypot(after[0][0] - p0[0], after[0][1] - p0[1]) < 1.0:
            beyond = []
        if not beyond:                                      # it looked over and came back: so does the real one
            self._look_up(out, ox, oy, j - k + 1)           # (on the spot, if it has room; else it waits)
            a = k
            while a > 0 and math.hypot(Q[a - 1][0] - Q[k][0], Q[a - 1][1] - Q[k][1]) < 0.6:
                a -= 1
            b = j + 1
            while b < len(Q) and Q[b][4] != "FLY" and math.hypot(Q[b][0] - Q[j][0], Q[b][1] - Q[j][1]) < 0.6:
                b += 1
            del Q[a:b]
            return "skip"
        r = self._hop(out, after, live=True, obstacle=(ox, oy), why="LiDAR RULE: LOW OBSTACLE", heading=hd)
        if r is not None:
            self.n["hops_planned"] += 1
            for e in events:                                # the same obstacle seen by the path check: done
                if e["action"] == "FLY OVER" and math.hypot(e["x"] - ox, e["y"] - oy) < 1.5:
                    self.done.add(e["_id"])
            return r
        n = self._ph_tries.get(key, 0) + 1
        self._ph_tries[key] = n
        if n <= 6 and len(after) < 60:
            return "LiDAR: LOW OBSTACLE AHEAD, WAITING FOR A LANDING BEYOND"
        del Q[k:j + 1]                                      # no landing found: on along the path, contact checks
        return "skip"

    def _look_up(self, out, ox, oy, n):
        """The search robot flew up by a low obstacle to look over it (its lower Airy 0.8 m up sees the floor behind
        it: blind band from the ground) and came back down on this side: the real robot does the same here, if it
        can transform and lift off on the spot. True if it did."""
        if self.st.node not in ("drive", "gait") or self.hover:
            return False
        if not (self._pad_ok(self.x, self.y, self.yaw, self.zf, land=False, st0=self.st) and
                self._climb_ok(self.x, self.y, self.yaw, 0.6)):
            self.n["looks_skipped"] += 1
            return False
        self.n["looks_flown"] += 1
        self._tr("FLY UP TO LOOK", "LiDAR RULE: LOW OBSTACLE", obstacle=(round(ox, 2), round(oy, 2)))
        self._morph(out, "air", alt=0.6)
        for _ in range(max(10, min(n, 60))):
            self._hold(out, "REAL ROBOT: UP OVER THE OBSTACLE, LOOKING")
        self._touch_down(out)
        return True

    def _run_ahead(self, node, x, y, cands, run=0.6, stride=3, yaw=None):
        """How far (m, up to `run`) along the search robot's path ahead this stance fits (turns on the spot on
        the way included: a stand-up just before a turn it cannot make on wheels is no stand-up)."""
        px, py, d = x, y, 0.0
        pw = yaw if yaw is not None else (cands[0][2] if cands else 0.0)
        for qx, qy, qw, _ in cands:
            step = math.hypot(qx - px, qy - py)
            if step < 0.08 and abs(_wrap(qw - pw)) < 0.25:
                continue
            if not self._fits(node, qx, qy, qw, self.zf, stride=stride)[0]:
                return d
            d += step
            px, py, pw = qx, qy, qw
            if d >= run:
                return run
        return run

    def _wheels_ahead(self, x, y, cands, run=WHEELS_RUN, yaw=None):
        """Wheels fit along the next `run` metres of the search robot's path (no stand-up just to kneel again)."""
        return self._run_ahead("drive", x, y, self._look(cands), run, stride=1, yaw=yaw) >= run   # as when moving

    def _look(self, cands):
        """The poses queued ahead, continued along the search robot's planned path (it only sends the next 0.5 m)."""
        plan = getattr(self, "_plan", None) or []
        if not plan:
            return cands
        ex, ey = (cands[-1][0], cands[-1][1]) if cands else (self.x, self.y)
        k = min(range(len(plan)), key=lambda i: (plan[i][0] - ex) ** 2 + (plan[i][1] - ey) ** 2)
        if math.hypot(plan[k][0] - ex, plan[k][1] - ey) > 0.3:
            return cands
        return list(cands) + [(px, py, pw, None) for px, py, pw in plan[k + 1:k + 40]]

    def _hold(self, out, label):
        """Stand still one frame (same pose as the last frame: same check result)."""
        if self._last is None:
            self._emit(out, label)
            return
        f, col, over = self._last
        self.n["frames"] += 1
        self.n["collision_frames"] += col
        self.n["over_opening_frames"] += over
        out.append(f[:4] + (label,) + f[5:])

    @staticmethod
    def _path_pts(path):
        pts = []
        for k in range(len(path) - 1):
            (x0, y0), (x1, y1) = path[k][:2], path[k + 1][:2]
            pts.append((x1, y1, math.atan2(y1 - y0, x1 - x0)))
        return pts

    def _live_event(self, events, floor):
        for e in events:
            if e["_id"] in self.done or e["floor"] != floor or e["action"] not in ("FLY OVER", "CRAWL", "CROUCH"):
                continue
            dx, dy = e["x"] - self.x, e["y"] - self.y
            ahead = math.cos(self.yaw) * dx + math.sin(self.yaw) * dy
            side = abs(-math.sin(self.yaw) * dx + math.cos(self.yaw) * dy)
            reach = CRAWL_AT + 0.42 if e["action"] == "CRAWL" else STOP_AT        # Airy at the body centre
            if -0.2 < ahead < reach and side < 0.7:
                return e
        return None

    def _step(self, out, x, y, yaw, mode, cands, events, floor):
        """One pose of the AI robot's path. Returns 'ok' / 'skip' (consumed), 'path' or a queue index (hopped
        there) or a reason string (blocked: hold)."""
        node = self.st.node
        here = (x, y, yaw, -1)
        if math.hypot(x - self.x, y - self.y) > 0.35:           # behind (after holding / waiting): catch up
            for nd in dict.fromkeys(("drive", node)):           # on wheels if it can, else in its own stance
                if (nd == node or self._morph_ok(nd)) and self._drive_line_ok(x, y, nd, stride=1):
                    if nd != node:
                        self._morph(out, nd)
                    self._travel(out, x, y, self._heading(x, y), V_DRIVE, "REAL ROBOT: CATCHING UP", turn_first=True)
                    return "ok"
            r = self._hop(out, [here] + cands, live=False)
            return ("ok" if r == -1 else r) if r is not None else "no way to the search robot's path yet"
        e = self._live_event(events, floor)
        if e is not None:
            if e["action"] == "FLY OVER":
                r = self._hop(out, cands, live=True, obstacle=(e["x"], e["y"]))
                if r is not None:
                    self.done.add(e["_id"])
                    return r
                k = self._ev_tries.get(e["_id"], 0) + 1         # halted at stopAt: wait for the way beyond
                self._ev_tries[e["_id"]] = k
                if k <= 4 and len(cands) < 60:
                    return "LiDAR: obstacle ahead, waiting for the way beyond"
                self.done.add(e["_id"])
            elif e["action"] == "CROUCH" and node == "drive" and \
                    (not self._fits("crouch", self.x, self.y, self.yaw, self.zf, stride=1)[0] or
                     self._run_ahead("crouch", x, y, self._look(cands), 0.5, stride=1, yaw=yaw) < 0.5):
                # not yet: the crouch rolls the wheels out (wider); turning in it beside the doorway's wall would
                # touch the wall. It crouches once the way ahead fits the stance, or at the overhang itself
                # (OVERHANG AHEAD below) (16/12, s3138: crouch, then a contact crawl at the fallen lintel)
                e = None
            elif e["action"] in ("CRAWL", "CROUCH"):
                self.done.add(e["_id"])
            if e is None:
                pass
            elif e["action"] == "CRAWL" and node == "drive":
                self.n["crawls_live"] += 1
                self._tr("CRAWL", "LiDAR RULE", h=e.get("h"))
                self._morph(out, "gait")
                self.crawl_until = (e["x"], e["y"])
            elif e["action"] == "CROUCH" and node == "drive":
                self.n["crouches_live"] += 1
                self._tr("CROUCH", "LiDAR RULE", gap=e.get("gap"))
                self._morph(out, "crouch")
        node = self.st.node
        big = abs(_wrap(yaw - self.yaw)) > YAW_RATE * self.speed * self.dt * 1.05
        if big:
            # more than one frame's turn (after turns it could not make): a real turn, every frame checked, or none
            ok_t, _ = self._segment_ok(self.st, self.x, self.y, self.yaw, x, y, yaw)
            if not ok_t and math.hypot(x - self.x, y - self.y) >= 0.02:   # it must move: another stance?
                for alt_node, key in (("gait", "crawls_contact"), ("drive", None)):    # (crouch: LiDAR rule only)
                    if alt_node == node or not self._morph_ok(alt_node):
                        continue
                    if alt_node == "drive" and not self._wheels_ahead(x, y, cands):   # no wheels for one turn only
                        continue
                    _, st_a = v16.transition(self.st, alt_node, dt=self.dt)
                    if self._segment_ok(st_a, self.x, self.y, self.yaw, x, y, yaw)[0]:
                        if key:
                            self.n[key] += 1
                            self._tr({"gait": "CRAWL"}.get(alt_node, alt_node.upper()), "CONTACT (TURN)")
                        self._morph(out, alt_node)            # the transition checked by _morph_ok
                        self._dwell = DWELL
                        node, ok_t = alt_node, True
                        break
            if ok_t:
                self._travel(out, x, y, yaw, V_DRIVE, {"gait": "REAL ROBOT: CRAWLING", "crouch": "REAL ROBOT: CROUCHED UNDER"}
                             .get(node, mode if mode in ("TURN", "360 SCAN") else "DRIVE"))
                self.hist.append((x, y, yaw))
                del self.hist[:-150]
                return "ok"
            ok, why = False, "no room to turn"
        else:
            nxt = v16.crawl_step(self.st, self.dt * 1.5) if node == "gait" else node   # the legs move while crawling
            ok, why = self._fits(nxt, x, y, yaw, self.zf, stride=1)
        if not ok:
            if not big and node == "drive" and why.startswith("body into") and self._morph_ok("crouch") and \
                    self._fits("crouch", self.x, self.y, self.yaw, self.zf)[0] and \
                    self._fits("crouch", x, y, yaw, self.zf, stride=1)[0]:
                # an overhang just ahead that the body on wheels would touch and the crouch passes under: the v3.1
                # CROUCH rule on its own Airy clouds (gap 0.473-0.565 m; the search robot's path check may not have
                # flagged it, e.g. on the way back under a lintel it crouched under before)
                self.n["crouches_overhang"] += 1
                self._tr("CROUCH", "LiDAR RULE: OVERHANG AHEAD")
                self._morph(out, "crouch")
                self._dwell = DWELL
                self._contact_at = (self.x, self.y)           # stays crouched CONTACT_RUN past this point
                node = "crouch"
                ok, why = self._fits("crouch", x, y, yaw, self.zf, stride=1)
            if not ok and not big and node == "drive":
                # contact ahead on wheels (a turn in a doorway, a jamb): a short manoeuvre on the wheels first, then
                # another stance only if none fits (16/12, s3138: a crawl to turn in the partition doorway, a mode
                # change at no barrier)
                j = self._wheels_manoeuvre(out, cands)
                if j is not None:
                    self.n["contacts_driven_round"] = self.n.get("contacts_driven_round", 0) + 1
                    return j
            if not ok and not big:                             # contact ahead: stop here, pick the mode that fits
                opts = [(a, k) for a, k in (("drive", None), ("gait", "crawls_contact"), ("crouch", "crouches_contact"))
                        if a != node and self._fits(a, self.x, self.y, self.yaw, self.zf)[0] and
                        self._fits(a, x, y, yaw, self.zf, stride=1)[0] and self._morph_ok(a)]
                # never straight back to a stance it left at contact here (wheels-crawl-wheels on one spot), and no
                # crouch at contact (wheels' 5 cm limit, wider track: a few cm and up again); crouching under a beam is
                # the LiDAR rule's call (CROUCH event above)
                left = {n for n, cx, cy in getattr(self, "_contact_left", [])
                        if math.hypot(self.x - cx, self.y - cy) < NO_FLIP_BACK}
                opts = [o for o in opts if o[0] not in left and o[0] != "crouch"]
                # the stance that fits furthest along the path ahead (one stance through a patch, not one per pose)
                look = self._look(cands)
                opts.sort(key=lambda o: -self._run_ahead(o[0], x, y, look, 1.5))
                for alt_node, key in opts[:1]:
                    if True:
                        if key:
                            self.n[key] += 1
                            self._tr({"gait": "CRAWL"}.get(alt_node, alt_node.upper()), "CONTACT AHEAD")
                        if node != "drive":
                            self._morph(out, "drive")
                        if alt_node != "drive":
                            self._morph(out, alt_node)
                        self._dwell = DWELL
                        self._contact_at = (self.x, self.y)       # stays in this stance FLAT_RUN past this point
                        self._contact_left = [c for c in getattr(self, "_contact_left", [])
                                              if math.hypot(self.x - c[1], self.y - c[2]) < NO_FLIP_BACK] + \
                            [(node, self.x, self.y)]
                        node = alt_node
                        nxt = v16.crawl_step(self.st, self.dt * 1.5) if node == "gait" else self.st
                        ok, why = self._fits(nxt, x, y, yaw, self.zf, stride=1)   # the state it is really in now
                        break
                if not ok and node == "gait":                  # another leg first: re-plant, then go on
                    rp = self._try_replant(lambda: self._fits(v16.crawl_step(self.st, self.dt * 1.5), x, y, yaw,
                                                              self.zf, stride=1)[0])
                    if rp is not None:
                        self._do_replant(out, rp)
                        ok = True
            if not ok:
                if math.hypot(x - self.x, y - self.y) < 0.02:   # a turn on the spot it cannot make here: its Airy
                    self.n["turns_skipped"] += 1               # LiDARs see 360 deg anyway
                    self._hold(out, "REAL ROBOT: NOT TURNING HERE (" + why + ")")
                    return "skip"
                for qx, qy, qw, j in cands[:200]:               # straight on to a later pose of its path (the
                    d = math.hypot(qx - self.x, qy - self.y)    # search robot may come back past it)
                    if not 0.4 < d < 2.0:
                        continue
                    # on wheels first (the narrowest, 0.32 m), else in its own stance; every frame checked
                    for nd in dict.fromkeys(("drive", node)):
                        if (nd == self.st.node or self._morph_ok(nd)) and self._drive_line_ok(qx, qy, nd, stride=1):
                            self.n["shortcuts"] += 1
                            if nd != self.st.node:
                                self._morph(out, nd)
                            self._travel(out, qx, qy, self._heading(qx, qy), V_DRIVE,
                                         "REAL ROBOT: STRAIGHT ON ALONG ITS PATH", turn_first=True)
                            return j
                    for d0 in (0.15, 0.3, 0.45, -0.15, -0.3):  # clear the corner first, then turn
                        if self._two_leg_ok(d0, qx, qy):
                            self.n["shortcuts"] += 1
                            self._travel(out, self.x + d0 * math.cos(self.yaw), self.y + d0 * math.sin(self.yaw),
                                         self.yaw, V_DRIVE, "REAL ROBOT: " + ("FORWARD" if d0 > 0 else "BACK") +
                                         " TO CLEAR THE CORNER, THEN TURNING")
                            self._travel(out, qx, qy, self._heading(qx, qy), V_DRIVE,
                                         "REAL ROBOT: STRAIGHT ON ALONG ITS PATH", turn_first=True)
                            return j
                    rp = self._try_replant(lambda: self._drive_line_ok(qx, qy, "gait", stride=1))
                    if rp is not None:
                        self._do_replant(out, rp)
                        self.n["shortcuts"] += 1
                        self._travel(out, qx, qy, self._heading(qx, qy), V_DRIVE,
                                     "REAL ROBOT: STRAIGHT ON ALONG ITS PATH", turn_first=True)
                        return j
                r = self._hop(out, [here] + cands, live=False)
                if r is not None:
                    return "ok" if r == -1 else r
                return why
        elif node in ("gait", "crouch"):                       # back to wheels once they fit (and the crawl is over)
            past = getattr(self, "_dwell", 0) <= 0              # not straight after kneeling for contact
            self._dwell = max(0, getattr(self, "_dwell", 0) - 1)
            if self.crawl_until is not None:
                cx, cy = self.crawl_until
                past = past and math.cos(yaw) * (x - cx) + math.sin(yaw) * (y - cy) > FLAT_RUN
            ca = getattr(self, "_contact_at", None)
            if ca is not None:                                 # knelt at contact: FLAT_RUN of travel first
                past = past and math.hypot(x - ca[0], y - ca[1]) > CONTACT_RUN
            fx, fy = x + 0.3 * math.cos(yaw), y + 0.3 * math.sin(yaw)
            if past and self._fits("drive", x, y, yaw, self.zf, stride=1)[0] and \
                    self._fits("drive", fx, fy, yaw, self.zf, stride=1)[0] \
                    and self._wheels_ahead(x, y, cands, yaw=yaw) and self._morph_ok("drive"):
                self._morph(out, "drive")
                self.crawl_until = None
                self._contact_at = None
        lab = {"drive": mode if mode in ("TURN", "360 SCAN") else "DRIVE", "gait": "REAL ROBOT: CRAWLING",
               "crouch": "REAL ROBOT: CROUCHED UNDER"}.get(self.st.node, mode)
        if self.st.node == "gait":
            self.st = v16.crawl_step(self.st, self.dt * 1.5)     # deterministic: the pose checked above
        self.x, self.y, self.yaw = x, y, _wrap(yaw)
        self._emit(out, lab, moving=True)
        if not self.hist or math.hypot(x - self.hist[-1][0], y - self.hist[-1][1]) > 0.05 or \
                abs(_wrap(yaw - self.hist[-1][2])) > 0.2:                # turns too: it can retrace them
            self.hist.append((x, y, yaw))
            del self.hist[:-150]
        return "ok"

    def stats(self):
        s = dict(self.n)
        s["max_depth_m"] = round(s["max_depth_m"], 3)
        s["contacts"] = {k: round(v, 3) for k, v in sorted(self.hits.items(), key=lambda kv: -kv[1])}
        s["incidents"] = self.incidents[:40]
        s["transitions"] = self.trans
        return s
