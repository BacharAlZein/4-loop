"""Fast search-and-rescue environment for developing and benchmarking the AI search brain.

Gazebo runs at ~0.65x real time on a laptop, far too slow to compare search strategies over many buildings.
This environment keeps what matters for the search decision and abstracts the rest, using the numbers
measured on the real networks:

    map         exact building geometry (geometry.py), 0.1 m cells, two floors, slab hole between them
    LiDAR       2D ray casting from the robot, 10 m: reveals cell classes (optionally corrupted with
                TravNet's measured confusion matrix, outputs/trav_v1/metrics/test_report.json)
    camera      96 deg field of view, 8 m; a survivor in view and in line of sight is detected per frame
                with PersonNet v4's measured recall for that distance / buried state
                (outputs/person_v4/metrics/test_report.json), plus the measured false-alarm rate
    fusion      detection position = truth + N(0, 0.25 m)   (fusion.py measured 0.28 m median)
    confirm     a survivor is reported only after >= 3 detections from >= 2 viewpoints >= 0.5 m apart
                (detections within 0.7 m are merged), inside the building as mapped, and (live) with a mean
                detector score >= CONFIRM_SCORE
    motion      paths only through cells the robot KNOWS are traversable, inflated by its radius;
                drive 0.4 m/s, crouch 0.2 m/s, 360 deg scan 8 s, fly up through the slab hole 25 s
    budget      15 min of mission time

The policy sees only the robot's own map, its pose, camera frames' coverage and detections, never the truth.
"""

from __future__ import annotations

import json
import math
import random
from dataclasses import dataclass, field

import numpy as np
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from ceiling import CeilingMap, CeilingSim, edge_dist, find_openings
from common import HFOV, OUT
from geometry import BLOCKED, CROUCH, DROP, FREE, BuildingLabels, column_intervals, world_boxes

RES = 0.1
UNKNOWN = -1
LIDAR_R, CAM_R = 10.0, 8.0
ROBOT_R = 0.35
TIGHT = 0.15
V_DRIVE, V_CROUCH, T_SPIN, T_FLY = 0.4, 0.2, 8.0, 25.0
BUDGET = 900.0
FRAME_EVERY = 0.5          # m of travel between camera frames
GATE = 0.8
MERGE_M = 0.7              # detections closer than this are the same survivor (fusion error ~0.3 m)
VICTIM_R = 0.6             # [A] m kept from a confirmed survivor's reported position (body + position error)
SAME_PERSON_M = 1.5        # ...and within this of a CONFIRMED survivor (a lying body is ~1.7 m long: sightings of
                           # head and feet land up to ~1.5 m apart), so one person is never reported twice
DRIVEN_R = 0.0             # only the cells the robot's centre actually drove over are trusted (a wider disk erased
                           # the edges of walls it passed close to, and later paths cut through them)
# Hops over a low obstacle (live only: the planner's v3.1 mode layer, modes.py; the fast benchmark has none):
V_HOP = 0.5                # m/s in the air (v16_exec V_FLY, v3.1 driveTo [A])
T_HOP_UP = T_HOP_DOWN = 5.0    # s: drive -> air and back, the v1.6 servo / thrust sequence (v16.transition: 4.85 s)
FLY_K = 12.0               # [A] planning cost in the air: x the driving time there (~25 s for a 0.4 m obstacle:
                           # a hop is taken when there is no short way round, or something worth it behind)


def load_sensor_model():
    """Detector recall by distance (and buried factor) + false alarms, from the test reports if they exist."""
    m = {"recall": {"<2": 0.95, "2-4": 0.90, "4-6": 0.75, ">=6": 0.50}, "buried_factor": 0.8, "fpr": 0.01,
         "source": "defaults (run eval_survivor.py to measure)", "trav_confusion": None}
    rep = OUT / "person_v4" / "metrics" / "test_report.json"
    if rep.exists():
        r = json.loads(rep.read_text()).get("v4")
        if r:
            b = r["breakdown"]
            for k in m["recall"]:
                key = f"distance {k} m"
                if key in b:
                    m["recall"][k] = b[key]["recall"]
            if "buried" in b and "not buried" in b and b["not buried"]["recall"] > 0:
                m["buried_factor"] = min(1.0, b["buried"]["recall"] / b["not buried"]["recall"])
            m["fpr"] = r["frame_fpr"]
            m["source"] = str(rep)
    trav = OUT / "trav_v1" / "metrics" / "test_report.json"
    if trav.exists():
        cm = np.asarray(json.loads(trav.read_text())["travnet"]["all"]["confusion"], float)
        m["trav_confusion"] = (cm / np.maximum(cm.sum(1, keepdims=True), 1)).tolist()
    return m


def p_detect(model, d, buried):
    k = "<2" if d < 2 else "2-4" if d < 4 else "4-6" if d < 6 else ">=6"
    return model["recall"][k] * (model["buried_factor"] if buried else 1.0)


CONFIRM_SCORE = 0.8        # live: a candidate's mean detector score must reach this too. In the 4 test buildings
                           # every real survivor averaged >= 0.90 (first 3 sightings >= 0.80); the two false
                           # alarms that got confirmed (a wooden beam, a window) averaged 0.76 and 0.59
STRONG_SCORE, STRONG_N = 0.9, 5   # [A] or >= 5 sightings scoring >= 0.9 from views >= 0.5 m apart: a person seen
                                  # clearly at last, after far glimpses through debris (16/12, s3138: a buried survivor
                                  # seen 7 times at 0.50-0.59 from far, then 16 times at 0.83-1.00: mean 0.79, missed)


@dataclass
class Track:
    pos: np.ndarray
    floor: int
    hits: int = 0
    score_sum: float = 0.0
    n_scored: int = 0
    views: list = field(default_factory=list)
    strong: list = field(default_factory=list)      # views of the sightings scoring >= STRONG_SCORE
    confirmed: bool = False
    t_confirmed: float | None = None


class SearchEnv:
    LAND_SPIN = False          # 360 deg camera scan after each floor change (off since 14/12: same results, no spin)

    def __init__(self, seed: int, rng_seed: int = 0, sensor_noise: bool = True, recall_scale: float = 1.0,
                 pose_err: float = 0.0):
        # localisation error: the robot believes it is at (x, y) but is really at (x, y) + e, e a slowly varying
        # offset of typical size pose_err (LiDAR scan matching in Gazebo: ~0.17 m, bounded; localize.py)
        self.pose_err_sd = pose_err
        self.e = np.zeros(2)
        # extra distance from known hazards while position is uncertain (planner keeps ROBOT_R + margin)
        self.margin = pose_err
        self.seed = seed
        self.rng = random.Random(rng_seed * 7919 + seed)
        self.nrng = np.random.default_rng(rng_seed * 7919 + seed)
        L = BuildingLabels(seed)
        self.truth = L.truth
        r = L.raster                                       # (2, nx, ny) at 0.05 m -> worst of 2x2 at 0.1 m
        nx, ny = r.shape[1] // 2, r.shape[2] // 2
        r = r[:, :nx * 2, :ny * 2].reshape(2, nx, 2, ny, 2).max((2, 4))
        self.T = r.astype(np.int8)
        self.x0, self.y0, self.nx, self.ny = L.x0, L.y0, nx, ny
        self.known = np.full_like(self.T, UNKNOWN)
        ix0, ix1, iy0, iy1 = self.truth["interior"]
        gx, gy = self.cell_xy(np.arange(nx)[:, None], np.arange(ny)[None, :])
        self.interior = (gx > ix0) & (gx < ix1) & (gy > iy0) & (gy < iy1)
        self.people = [{"x": q["x"], "y": q["y"], "floor": q["floor"], "buried": q["buried"], "id": q["id"]}
                       for q in self.truth["people"]]
        # each survivor's footprint (cells under the posed body), so visibility means "some part of the body"
        bodies = [b for b in world_boxes(seed)[0] if b[3] == "person"]
        for q, b in zip(self.people, bodies):
            i0, j0 = self.cell_of(b[0][0] - 1.2, b[0][1] - 1.2)
            ii, jj = np.meshgrid(np.arange(i0, i0 + 25), np.arange(j0, j0 + 25), indexing="ij")
            xs, ys = self.cell_xy(ii, jj)
            lo, hi = column_intervals(np.c_[xs.ravel(), ys.ravel()], b)
            m = lo <= hi
            q["cells"] = np.c_[ii.ravel()[m], jj.ravel()[m]]
            q["cellset"] = set(map(tuple, q["cells"].tolist()))
        # what the robot knows about the building's structure, from its upper Airy (ceiling.py): no plan given
        self.cmap = CeilingMap(nx, ny, self.x0, self.y0, RES)
        self.indoor = np.zeros_like(self.T, dtype=bool)      # search area: under a seen ceiling
        self._area = np.zeros_like(self.T, dtype=bool)       # indoor + 0.3 m
        self.n_outside = 0                                   # detections rejected: outside the mapped building
        self.openings = []                                   # detected holes between the floors
        self._csim = None
        self._flying = False
        self.model = load_sensor_model()
        if recall_scale != 1.0:          # stress test: smoke, dust, darkness
            self.model["recall"] = {k: v * recall_scale for k, v in self.model["recall"].items()}
        self.noise = sensor_noise
        self._hop_air = False          # in the air over a low obstacle now (live: modes.py)
        self._hop_moved = False        # some of the motion since the last scan was in the air
        self.trail_air = set()         # trail indices flown, not driven
        self.air_frames = set()        # camera frames taken from the air (see over the obstacle)
        sx, sy = self.truth["robot_spawn"][:2]
        self.x, self.y, self.yaw, self.floor = sx, sy, 0.0, 0
        self.t, self.dist, self.unsafe = 0.0, 0.0, 0
        self.tracks: list[Track] = []
        self.frames = []                 # (floor, x, y, yaw) of every camera frame, for the policy's coverage map
        self.trail = [(0, self.x, self.y, 0.0)]   # (floor, x, y, t) for plots
        self.events = []
        self._ray_dirs = np.linspace(-math.pi, math.pi, 720, endpoint=False)
        # ground the robot has physically driven over is traversable, whatever a later scan says
        self.driven = np.zeros_like(self.T, dtype=bool)
        # cells it has crossed in the air (over a low obstacle, or to look over it): a way back by air, whatever a
        # later scan says about the ground there (live: modes.py)
        self.flown = np.zeros_like(self.T, dtype=bool)
        r = int(round(DRIVEN_R / RES))
        di, dj = np.mgrid[-r:r + 1, -r:r + 1]
        disk = di ** 2 + dj ** 2 <= r * r
        self._disk = (di[disk], dj[disk])
        self.mark_driven()
        self.sense(spin=False)

    # ----------------------------------------------------------------------------------- geometry helpers
    def cell_xy(self, i, j):
        return self.x0 + (i + 0.5) * RES, self.y0 + (j + 0.5) * RES

    def cell_of(self, x, y):
        return int((x - self.x0) / RES), int((y - self.y0) / RES)

    def in_grid(self, i, j):
        return (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)

    def mark_driven(self):
        """Record the cells under the robot at its current position."""
        i0, j0 = self.cell_of(self.x, self.y)
        i, j = i0 + self._disk[0], j0 + self._disk[1]
        ok = self.in_grid(i, j)
        self.driven[self.floor][i[ok], j[ok]] = True

    def trust_driven(self, f=None):
        """After a map update: hazards on cells the robot has driven over are scan errors -> free. Keeps a way
        back along the robot's own path, so a wrong scan can never box it in."""
        f = self.floor if f is None else f
        bad = self.driven[f] & ((self.known[f] == BLOCKED) | (self.known[f] == DROP))
        self.known[f][bad] = FREE

    def cast(self, grid, x, y, angles, rmax, stop_cls=(BLOCKED,)):
        """Cells along rays until (and including) the first stop cell. Returns (i, j, dist) of visited cells."""
        d = np.arange(0.05, rmax, 0.05)
        px = x + np.cos(angles)[:, None] * d
        py = y + np.sin(angles)[:, None] * d
        i = ((px - self.x0) / RES).astype(int)
        j = ((py - self.y0) / RES).astype(int)
        ok = self.in_grid(i, j)
        c = np.where(ok, grid[np.clip(i, 0, self.nx - 1), np.clip(j, 0, self.ny - 1)], BLOCKED)
        stop = np.isin(c, stop_cls) | ~ok
        first = np.where(stop.any(1), stop.argmax(1), stop.shape[1] - 1)
        vis = (np.arange(len(d))[None, :] <= first[:, None]) & ok
        return i[vis], j[vis], np.broadcast_to(d, vis.shape)[vis]

    # ----------------------------------------------------------------------------------------- sensing
    def _drift(self):
        if self.pose_err_sd > 0:
            a = 0.99         # slowly varying: in Gazebo the scan-matching error held ~0.18 m all mission
            self.e = a * self.e + self.nrng.normal(0, self.pose_err_sd * math.sqrt(1 - a * a), 2)

    def _to_map(self, i, j):
        """Cells seen from the TRUE pose -> where the robot puts them in its own map (shifted by -e)."""
        di, dj = int(round(-self.e[0] / RES)), int(round(-self.e[1] / RES))
        i, j = i + di, j + dj
        ok = self.in_grid(i, j)
        return i, j, ok

    def sense(self, spin: bool):
        f = self.floor
        self._drift()
        tx, ty = self.x + self.e[0], self.y + self.e[1]
        i, j, _ = self.cast(self.T[f], tx, ty, self._ray_dirs, LIDAR_R)
        cls = self.T[f][i, j].copy()
        cm = self.model["trav_confusion"]
        if self.noise and cm is not None:        # TravNet errors, drawn from its test confusion matrix
            P = np.asarray(cm)
            u = self.nrng.random(len(cls))
            cum = P[cls].cumsum(1)
            cls = (u[:, None] > cum).sum(1).astype(np.int8)
        i, j, ok = self._to_map(i, j)
        self.known[f][i[ok], j[ok]] = cls[ok]
        self.trust_driven(f)
        if self._csim is None:
            self._csim = CeilingSim.cached(self.seed, self.x0, self.y0, self.nx, self.ny, RES)
        ci, cj, ck = self._csim.observe(f, tx, ty)
        ci, cj, ok = self._to_map(ci, cj)
        self.cmap.add_cells(f, ci[ok], cj[ok], ck[ok])
        self.update_structure()
        yaws = [self.yaw + k * math.pi / 4 for k in range(8)] if spin else [self.yaw]
        for yw in yaws:
            self.camera_frame(yw)

    def camera_frame(self, yaw):
        f = self.floor
        self.frames.append((f, self.x, self.y, yaw))
        for q in self.people:
            if q["floor"] != f:
                continue
            d = math.hypot(q["x"] - self.x - self.e[0], q["y"] - self.y - self.e[1])
            if d > CAM_R + 1.0 or not self.sees_body(q, yaw):
                continue
            if self.rng.random() < p_detect(self.model, d, q["buried"]):
                self.detect(q["x"] - self.e[0] + self.nrng.normal(0, 0.25), q["y"] - self.e[1] + self.nrng.normal(0, 0.25), True)
        if self.rng.random() < self.model["fpr"]:      # false alarm somewhere in the frame
            a = yaw + self.rng.uniform(-HFOV / 2, HFOV / 2)
            r = self.rng.uniform(1.0, 6.0)
            self.detect(self.x + r * math.cos(a), self.y + r * math.sin(a), False)

    def sees_body(self, q, yaw) -> bool:
        """Is some part of the survivor's body in the camera's view and line of sight?"""
        c = q["cells"]
        xs, ys = self.cell_xy(c[:, 0], c[:, 1])
        rx, ry = self.x + self.e[0], self.y + self.e[1]          # the camera is where the robot really is
        d = np.hypot(xs - rx, ys - ry)
        b = (np.arctan2(ys - ry, xs - rx) - yaw + np.pi) % (2 * np.pi) - np.pi
        sel = np.nonzero((d <= CAM_R) & (np.abs(b) <= HFOV / 2 - 0.05))[0]
        if not len(sel):
            return False
        sel = sel[np.argsort(d[sel])][:: max(1, len(sel) // 8)]
        grid = self.T[self.floor]
        for k in sel:
            n = max(2, int(d[k] / 0.05))
            s = np.linspace(0, 1, n)
            i = ((rx + s * (xs[k] - rx) - self.x0) / RES).astype(int)
            j = ((ry + s * (ys[k] - ry) - self.y0) / RES).astype(int)
            blk = np.nonzero(grid[i, j] == BLOCKED)[0]
            if not len(blk) or (int(i[blk[0]]), int(j[blk[0]])) in q["cellset"]:
                return True
        return False

    def detect(self, x, y, true, score=None):
        """A located sighting. score: the detector's confidence (live); None in the fast environment, whose
        sightings are drawn from the measured recall / false-alarm rates rather than scored."""
        p = np.array([x, y])
        if not self.inside_building(x, y):
            self.n_outside += 1               # a survivor is inside the building: outside / in a wall = false alarm
            return
        for t in self.tracks:                     # another sighting of an already confirmed survivor
            if t.confirmed and t.floor == self.floor and np.linalg.norm(t.pos - p) < SAME_PERSON_M:
                t.hits += 1
                t.views.append((self.x, self.y))
                return
        tr = min((t for t in self.tracks if t.floor == self.floor), key=lambda t: np.linalg.norm(t.pos - p), default=None)
        if tr is None or np.linalg.norm(tr.pos - p) > MERGE_M:
            tr = Track(p, self.floor)
            self.tracks.append(tr)
        else:
            tr.pos = (tr.pos * tr.hits + p) / (tr.hits + 1)
        tr.hits += 1
        tr.views.append((self.x, self.y))
        if score is not None:
            tr.score_sum += score
            tr.n_scored += 1
            if score >= STRONG_SCORE:
                tr.strong.append((self.x, self.y))
        spread = max(math.dist(a, b) for a in tr.views for b in tr.views)
        confident = tr.n_scored == 0 or tr.score_sum / tr.n_scored >= CONFIRM_SCORE or \
            (len(tr.strong) >= STRONG_N and max(math.dist(a, b) for a in tr.strong for b in tr.strong) >= 0.5)
        if not tr.confirmed and tr.hits >= 3 and spread >= 0.5 and confident:
            tr.confirmed, tr.t_confirmed = True, self.t
            self.events.append(("confirmed", self.t, tr))

    # ----------------------------------------------------------------------------- structure (no plan)
    @property
    def hole_known(self):
        return bool(self.openings)

    @property
    def hole_xy(self):
        return (self.openings[0]["cx"], self.openings[0]["cy"]) if self.openings else (np.nan, np.nan)

    def update_structure(self):
        """After a scan: the search area (cells under a seen ceiling) and any opening between the floors."""
        # Openings come only from the upper Airy looking up from below (accurate to ~0.1 m on real scans).
        # TravNet's drop patches seen from above are too coarse to create one (up to 1 m too big, and a false
        # patch would mean flying down through a floor); they are the safety check before descending (fly()).
        if self.floor == 0:
            for o in find_openings(self.cmap, self.known[1], 0):
                same = [k for k, p in enumerate(self.openings) if math.hypot(p["cx"] - o["cx"], p["cy"] - o["cy"]) < 1.0]
                if not same:
                    self.openings.append(o)
                    self.events.append(("opening", self.t, o))
                else:
                    self.openings[same[0]] = o              # refine as more of it is seen
        r = int(round(0.3 / RES))
        for g in (0, 1):
            self.indoor[g] = self.cmap.indoor(g, self.openings)
            self._area[g] = ndimage.binary_dilation(self.indoor[g], np.ones((2 * r + 1, 2 * r + 1), bool))

    def inside_building(self, x, y):
        """Could a survivor be here? Within the building's extent as seen so far: the box around everything seen
        under a ceiling on either floor (storeys share outer walls), + 0.2 m. Not "not in a wall": walls are
        0.2 m thin and a sighting is ~0.3 m uncertain, so a survivor lying in a doorway would be rejected."""
        i, j = self.cell_of(x, y)
        if not self.in_grid(i, j):
            return False
        a = self.indoor[0] | self.indoor[1]
        if not a.any():
            return True
        ii, jj = np.nonzero(a.any(1))[0], np.nonzero(a.any(0))[0]
        m = int(round(0.2 / RES))
        return ii[0] - m <= i <= ii[-1] + m and jj[0] - m <= j <= jj[-1] + m

    def search_area(self, f=None):
        """Indoor cells plus 0.3 m (doorways under a lintel, the wall line): where the robot may plan and where
        a survivor can be."""
        return self._area[self.floor if f is None else f]

    # -------------------------------------------------------------------------------------- planning
    def layer(self, f):
        """The real robot's mode layer for floor f: {fly, nogo, air} boolean maps, or None (the fast benchmark:
        no LiDAR clouds). Live: modes.py."""
        return None

    def fly_cells(self, f):
        L = self.layer(f)
        return None if L is None else L["fly"]

    @staticmethod
    def _hop_needed(path, k0, L, FA=None):
        """Take off at path[k0] (an air cell)? Only if the run of air cells from there crosses the obstacle itself
        (a fly cell, or a cell only ever flown over: FA), or ends the path (a look over it from the air). Skirting
        its margin is driven [A]."""
        for a, b in path[k0:]:
            fa = FA is not None and FA[a, b]
            if not (L["air"][a, b] or fa):
                return False
            if L["fly"][a, b] or fa:
                return True
        return True

    def _flown_air(self, f, L, ground=None):
        """Cells crossed only in the air (never driven) that the ground map does not let it use now: it flies back
        over them (a look from the air can end over a cell a later scan calls blocked; without this the robot
        would have no way back from there). None without the mode layer."""
        if L is None:
            return None
        if ground is None:
            ground = self._usable(self.known[f], L) & (self.clearance(f) >= TIGHT)
        return self.flown[f] & ~self.driven[f] & ~ground

    def _air_cell(self, i, j, L=None):
        """Is the robot in the air over this cell (hopping a low obstacle)?"""
        return bool(L["air"][i, j]) if L is not None else False

    def _usable(self, k, L):
        """Cells the map lets the robot use: free / crouch; with the mode layer, not where the real robot's rules
        say blocked (nogo), plus the low obstacles it may fly over."""
        good = (k == FREE) | (k == CROUCH)
        if L is not None:
            good = (good & ~L["nogo"]) | L["fly"]
        return good

    def clearance(self, f=None):
        """Distance (m) from each cell to the nearest KNOWN hazard (blocked / drop; with the mode layer, no-go
        cells are hazards and fly-over cells are not)."""
        f = self.floor if f is None else f
        k = self.known[f]
        haz = (k == BLOCKED) | (k == DROP)
        L = self.layer(f)
        if L is not None:
            haz = (haz & ~L["fly"]) | L["nogo"]
        return ndimage.distance_transform_edt(~haz) * RES

    def traversable(self, f=None, clear=None):
        """Cells the robot KNOWS it can use (free / crouch), at least ROBOT_R from any known hazard."""
        f = self.floor if f is None else f
        k = self.known[f]
        clear = self.clearance(f) if clear is None else clear
        return self._usable(k, self.layer(f)) & (clear >= ROBOT_R + self.margin)

    def distances(self, f=None):
        """Travel time (s) from the robot to every cell over known-traversable cells, and predecessors."""
        f = self.floor if f is None else f
        k = self.known[f]
        L = self.layer(f)
        clear = self.clearance(f)
        # cells closer than the robot radius to a known obstacle are allowed at 10x cost (to squeeze through or
        # escape after a wall appears next to the robot), but never closer than TIGHT
        # the uncertainty margin is a cost (10x near hazards), never a hard limit: a doorway the robot fits
        # through stays passable when its position is uncertain
        ok = self._usable(k, L) & (clear >= TIGHT)
        fa = self._flown_air(f, L, ground=ok.copy())
        ok |= self.driven[f]           # its own track is always a way back, even if a later scan narrowed it
        if fa is not None:
            ok |= fa                   # and so is its own flight path (in the air)
        if f == 1 and self.openings:   # upstairs, a detected opening is a hole: never planned over, whatever the
            gx, gy = self.cell_xy(np.arange(self.nx)[:, None], np.arange(self.ny)[None, :])   # map or track says
            for o in self.openings:
                ok &= edge_dist(o, gx, gy) >= ROBOT_R
        si, sj = self.cell_of(self.x, self.y)
        ok[si, sj] = True
        idx = -np.ones(ok.shape, int)
        idx[ok] = np.arange(ok.sum())
        speed = np.where(k == CROUCH, V_CROUCH, V_DRIVE) / np.where(clear >= ROBOT_R + self.margin, 1.0, 10.0)
        rough = self.rough_cost(f)       # live (Gazebo): rubble the LiDAR sees costs more, so the path goes round it
        if rough is not None:
            speed = speed / rough
        if L is not None:                # in the air over a low obstacle: transform + flight
            speed = np.where(L["air"] | fa, V_DRIVE / FLY_K, speed)
        # never drive over a survivor it has found: within VICTIM_R of a confirmed one costs 20x (a way round is
        # taken whenever one exists)
        vic = [t.pos for t in self.tracks if t.confirmed and t.floor == f]
        if vic:
            gx, gy = self.cell_xy(np.arange(self.nx)[:, None], np.arange(self.ny)[None, :])
            near = np.zeros(ok.shape, bool)
            for p in vic:
                near |= np.hypot(gx - p[0], gy - p[1]) < VICTIM_R
            speed = speed / np.where(near, 20.0, 1.0)
        rows, cols, w = [], [], []
        for di, dj in ((1, 0), (0, 1), (1, 1), (1, -1)):
            A = (slice(max(0, -di), self.nx - max(0, di)), slice(max(0, -dj), self.ny - max(0, dj)))
            B = (slice(max(0, di), self.nx - max(0, -di)), slice(max(0, dj), self.ny - max(0, -dj)))
            m = ok[A] & ok[B]
            rows.append(idx[A][m])
            cols.append(idx[B][m])
            # time to cross: half a cell at each end's speed
            step = RES * math.hypot(di, dj)
            w.append(0.5 * step / speed[A][m] + 0.5 * step / speed[B][m])
        r, c, w = np.concatenate(rows), np.concatenate(cols), np.concatenate(w)
        n = int(ok.sum())
        G = csr_matrix((np.r_[w, w], (np.r_[r, c], np.r_[c, r])), shape=(n, n))
        dist, pred = dijkstra(G, indices=idx[si, sj], return_predecessors=True)
        T = np.full(ok.shape, np.inf)
        T[ok] = dist
        return T, pred, idx

    def rough_cost(self, f):
        """Travel-time factor per cell for rough ground (None: none known). The benchmark has no LiDAR clouds."""
        return None

    def landing_clean(self, to, cells):
        """Per landing candidate cell: clear of rough ground (None: no preference)."""
        return None

    def frontier(self, f=None):
        """Known-traversable cells next to unknown cells."""
        f = self.floor if f is None else f
        unk = self.known[f] == UNKNOWN
        near_unk = ndimage.binary_dilation(unk, np.ones((3, 3), bool))
        return self.traversable(f) & near_unk

    # -------------------------------------------------------------------------------------- actions
    def goto(self, i, j, plan=None, spin=False, face=None, dwell=0):
        """Drive along the shortest known path to cell (i, j); camera frames every 0.5 m; optional 360 deg
        scan, or `dwell` extra frames (0.2 s each, the camera runs at 5-10 Hz) looking at `face`."""
        T, pred, idx = plan or self.distances()
        if not np.isfinite(T[i, j]):
            return False
        cells = np.argwhere(idx >= 0)
        node, path = idx[i, j], []
        src = idx[self.cell_of(self.x, self.y)]
        while node != src and node >= 0:
            path.append(cells[node])
            node = pred[node]
        path.reverse()
        self.cur_path = [self.cell_xy(ci, cj) for ci, cj in path]     # for the mission dashboard
        travelled = 0.0
        rough0 = self.rough_cost(self.floor)
        replans = 0
        k = 0
        L = self.layer(self.floor)
        FA = self._flown_air(self.floor, L)
        while k < len(path):
            ci, cj = path[k]
            k += 1
            nx_, ny_ = self.cell_xy(ci, cj)
            step = math.hypot(nx_ - self.x, ny_ - self.y)
            if step > 1e-6:
                self.yaw = math.atan2(ny_ - self.y, nx_ - self.x)
            air = self._air_cell(ci, cj, L) or (FA is not None and bool(FA[ci, cj]))
            if air and not self._hop_air and not self._hop_needed(path, k - 1, L, FA):
                air = False                               # only beside the obstacle, not over it: on the ground
            if not air and self._hop_air and L is not None and "land" in L and L["land"][ci, cj] and k < len(path):
                air = True                                # up: lands LAND_R past the obstacle (modes.py)
            if air != self._hop_air:                      # take off / land (kneel & flip and back)
                self.t += T_HOP_UP if air else T_HOP_DOWN
                self.events.append(("hop_up" if air else "hop_down", self.t, (round(self.x, 2), round(self.y, 2))))
                self._hop_air = air
            ti, tj = self.cell_of(nx_ + self.e[0], ny_ + self.e[1])     # where it really is
            if not air and self.in_grid(ti, tj) and self.T[self.floor][ti, tj] in (BLOCKED, DROP):
                self.unsafe += 1                          # the map was wrong and the robot hit something
            v = V_HOP if air else V_CROUCH if self.known[self.floor][ci, cj] == CROUCH else V_DRIVE
            self.t += step / v
            self.dist += step
            travelled += step
            self.x, self.y = nx_, ny_
            self.trail.append((self.floor, self.x, self.y, self.t))
            if air:
                self.trail_air.add(len(self.trail) - 1)
                self.flown[self.floor][ci, cj] = True
                self._hop_moved = True
            else:
                self.mark_driven()                        # flown over is not driven over
            if travelled >= FRAME_EVERY:
                travelled = 0.0
                self.sense(spin=False)
                L = self.layer(self.floor)
                FA = self._flown_air(self.floor, L)
                # rubble seen since the plan, on the rest of the path: plan again to the same goal (live only)
                r1 = self.rough_cost(self.floor)
                if r1 is not None and replans < 6 and k < len(path):
                    rest = np.array(path[k:])
                    new = r1[rest[:, 0], rest[:, 1]] > 1
                    if rough0 is not None:
                        new &= rough0[rest[:, 0], rest[:, 1]] <= 1
                    if np.any(new):
                        L = self.layer(self.floor)
                        T2, pred2, idx2 = self.distances()
                        if np.isfinite(T2[i, j]):
                            cells2 = np.argwhere(idx2 >= 0)
                            node, p2 = idx2[i, j], []
                            src2 = idx2[self.cell_of(self.x, self.y)]
                            while node != src2 and node >= 0:
                                p2.append(cells2[node])
                                node = pred2[node]
                            if node == src2:
                                path, k = p2[::-1], 0
                                self.cur_path = [self.cell_xy(a, b) for a, b in path]
                        rough0, replans = r1, replans + 1
            if self.t >= BUDGET:
                return True
        if face is not None:
            self.yaw = face
        if spin:
            self.t += T_SPIN
        self.sense(spin=spin)
        for _ in range(dwell):
            self.t += 0.2
            self.camera_frame(self.yaw)
        return True

    def fly_up(self):
        return self.fly(1)

    def fly_down(self):
        return self.fly(0)

    def fly(self, to: int):
        """Change floor through a detected opening: drive under it (floor 0) or to its edge (floor 1), rise /
        descend into it, scan the other floor while hovering, and land on a spot that scan shows is safe
        (beside the opening on floor 1, under it on floor 0). If no safe spot is seen, go back."""
        if to == self.floor or not self.openings:
            return False
        plan = self.distances()
        T = plan[0]
        cand = np.argwhere(np.isfinite(T))
        if not len(cand):
            return False
        xs, ys = self.cell_xy(cand[:, 0], cand[:, 1])
        clean = self.landing_clean(self.floor, cand)       # live: a take-off spot clear of rubble (None: no preference)
        best = None
        for o in self.openings:
            e = edge_dist(o, xs, ys)
            key = e if self.floor == 1 else np.hypot(xs - o["cx"], ys - o["cy"])
            k = int(np.argmin(key))
            if clean is not None:
                # upstairs: the nearest clean spot 0.5-1 m from the edge (room for the take-off, no rubble); below:
                # the clean spot nearest under the opening; else the old choice
                ok = clean & (e <= 1.0) & ((e >= 0.5) if self.floor == 1 else True)
                if ok.any():
                    k = int(np.argmin(np.where(ok, T[cand[:, 0], cand[:, 1]] if self.floor == 1 else key, np.inf)))
            if e[k] <= 1.0 and (best is None or T[tuple(cand[k])] < best[0]):
                best = (T[tuple(cand[k])], k, o)
        if best is None:                                  # cannot reach an opening yet
            return False
        _, k, o = best
        if to == 0:
            # descending: the opening must still look open from above (TravNet: drop / not mapped), so
            # debris that has fallen over it since is never "flown through"
            m = self.known[1][o["mask"]]
            if (m == DROP).sum() < 0.5 * max((m != UNKNOWN).sum(), 1) or (m != UNKNOWN).sum() < 0.3 * m.size:
                self.events.append(("opening_not_clear", self.t, o))
                return False
        self.goto(*cand[k], plan=plan)
        if self._hop_air:                                 # (a take-off spot by a low obstacle) on the ground first
            self.t += T_HOP_DOWN
            self._hop_air = False
        here = (self.floor, self.x, self.y)
        # hover in the opening at the other floor's height and scan it
        self.floor, self.x, self.y = to, o["cx"], o["cy"]
        if self.pose_err_sd > 0:
            self.e += self.nrng.normal(0, 0.15, 2)          # hover / flight error
        self._flying = True
        self.t += T_FLY / 2
        self.sense(spin=False)
        # safe to land = the planner's own rule (same margin), on a patch it can drive away from (>= 1.5 m2)
        ok = self.traversable(to)
        lab, _ = ndimage.label(ok)
        size = np.bincount(lab.ravel())
        size[0] = 0
        ok &= size[lab] >= int(1.5 / (RES * RES))
        cells = np.argwhere(ok)
        land = None
        if len(cells):
            lx, ly = self.cell_xy(cells[:, 0], cells[:, 1])
            d = np.hypot(lx - o["cx"], ly - o["cy"])
            if to == 1:                                   # beside the opening, clear of its edge
                d = np.where(edge_dist(o, lx, ly) >= 0.6, d, np.inf)
            d = np.where(d < 4.0, d, np.inf)
            if np.isfinite(d).any():
                clean = self.landing_clean(to, cells)     # live: away from rubble, so it can drive off on wheels
                if clean is not None and np.isfinite(np.where(clean, d, np.inf)).any():
                    d = np.where(clean, d, np.inf)
                land = cells[int(np.argmin(d))]
        if land is None:                                  # nowhere safe to land: back where it came from
            self.floor, self.x, self.y = here
            self.t += T_FLY / 2
            self._flying = False
            self.events.append(("no_landing", self.t, to))
            return False
        self.x, self.y = self.cell_xy(*land)
        self.t += T_FLY / 2
        self._flying = False
        self.trail.append((to, self.x, self.y, self.t))
        self.mark_driven()
        self.events.append(("floor", self.t, to))
        # after landing: a 360 deg camera scan of the new floor (LAND_SPIN), or one look ahead (the 360 deg LiDAR
        # maps all around anyway; the search then picks its views)
        self.sense(spin=self.LAND_SPIN)
        if self.LAND_SPIN:
            self.t += T_SPIN
        return True

    # -------------------------------------------------------------------------------------- scoring
    def score(self) -> dict:
        found, false_conf, times = set(), 0, []
        for tr in self.tracks:
            if not tr.confirmed:
                continue
            match = [q for q in self.people if q["floor"] == tr.floor and math.hypot(q["x"] - tr.pos[0], q["y"] - tr.pos[1]) < 1.0]
            if match and match[0]["id"] not in found:
                found.add(match[0]["id"])
                times.append(tr.t_confirmed)
            elif not match:
                false_conf += 1
        explored = [((self.known[f] != UNKNOWN) & self.interior).sum() / self.interior.sum() for f in (0, 1)]
        return {"seed": self.seed, "survivors": len(self.people), "found": len(found), "false_confirmations": false_conf,
                "find_times": sorted(times), "time": min(self.t, BUDGET), "distance": self.dist, "unsafe_steps": self.unsafe,
                "explored_floor0": float(explored[0]), "explored_floor1": float(explored[1]),
                "reached_floor1": any(e[0] == "floor" and e[2] == 1 for e in self.events),
                "floor_changes": sum(e[0] == "floor" for e in self.events)}
