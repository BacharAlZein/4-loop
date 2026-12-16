"""Test site (make_world.py SITES, e.g. 2137): the robot is put down at the rescue team's base outside the building,
finds the entrances itself, goes in, searches, and comes back to the base.

    ENTER   find the entrances with the LiDAR (DoorFinder) and drive in through the open one that is quickest to
            reach; while none is seen, survey round the building (corner by corner)
    SEARCH  the unchanged search policy (policies.py); its decisions, stop rule and floor changes are not touched
    RETURN  when the search is complete, or when the time left (the battery [A]: the 15 min mission budget) only just
            covers the way back with a 25 % + 45 s reserve: fly down first if upstairs, then the quickest known way
            to the base. The exit is whichever door that way uses: not necessarily the entry
    DONE    back on the base pad

Outside, TravNet is not used: it was trained only on views inside buildings and calls the street a drop. The yard is
mapped by a geometric LiDAR rule instead (OutdoorMapper, [A], floor G only, within 10 m):
    BLOCKED  a return 0.16-0.55 m above the ground (over the 16 cm step the planner allows, under the robot's 0.55 m
             driving height); a cell blocked in >= 25 % of the scans that saw it stays blocked
    CROUCH   such a cell whose returns are all 0.40-0.55 m up (nothing 0.16-0.40 m in < 25 % of the scans) and that
             the real robot's v3.1 rule calls CROUCH (modes.py: floor seen under an overhang 0.473-0.565 m)
    FREE     a cell a beam crossed below 16 cm on its way to a ground return (so nothing >= 16 cm stands there)
    rubble   returns 5-16 cm high, counted like inside (gz_mission.py ROUGH_K: the path goes round it)
Low debris the v3.1 rule says the real robot can fly over (modes.py FLY cells) is crossed in the air (search_env:
hop); when it hides the ground behind it, the robot first goes up over it and looks (_hop_look).

DoorFinder [A]: the building's walls are straight and axis-aligned in the robot's map (the operator puts the robot
down facing the building), and the building is the only structure taller than 2.35 m at the site (the team's tent is
2.1 m). Wall lines = rows / columns of returns 2.35-3.0 m high (the facade above the door lintels); the outer ones are
the facades, each with its outward side = where the robot stood when it first saw it (a facade is visible only from
outside). An opening = a stretch of facade >= 0.7 m wide that beams crossed 1.2-2.0 m high (above heaps, sills and
furniture, under a 2.2 m lintel) with no return there. Its status, from the robot's own map:
    OPEN     a clear lane >= 0.75 m wide in the 0.25-1.8 m in front of it (no blocked cell, mostly seen); low debris
             the real robot may fly over and a beam it may crouch under do not block it (noted: "fly over" / "crouch")
    BLOCKED  that area is seen and has no such lane, or the doorway itself is blocked (a sill, debris in the door)
    UNKNOWN  not seen well enough yet
"""

from __future__ import annotations

import math

import numpy as np

from ceiling import edge_dist
from common import SLAB
from geometry import BLOCKED, CROUCH, FREE
from search_env import BUDGET, RES, T_FLY, T_HOP_DOWN, T_HOP_UP, UNKNOWN, V_CROUCH, V_DRIVE, V_HOP

STEP_H, ROBOT_H = 0.16, 0.55     # m: the planner's step limit (geometry.STEP_MAX) and driving height (DRIVE_CLEAR)
CROUCH_H = 0.40                  # m: the Gazebo robot's crouched height (geometry.CROUCH_CLEAR)
GROUND_TOL = 0.06                # m: a return this close to the ground plane is the ground
OUT_R = 10.0                     # m: outdoor mapping range (= the indoor map's LIDAR_R)
ROUGH_R = 4.0                    # m: rubble counted within this range (as inside)
BLOCK_FRAC = 0.25                # a cell blocked in >= this share of the scans that saw it is blocked
TALL = (2.35, 3.0)               # m: wall above the door lintels (the building, nothing else at the site)
DOOR_BAND = (1.2, 2.0)           # m: beams crossing a doorway at this height
RAY_R = 10.0                     # m: returns and beams used for openings (far away: too sparse, false gaps)
DOOR_MIN_W, DOOR_MAX_W = 0.7, 3.0    # m
LANE_W = 0.75                    # m: the robot (0.70 m wide [A]) needs this lane in front of a door
LANE = (0.25, 1.8)               # m in front of the facade
APPROACH_M = 1.0                 # m outside the door: where it lines up; and inside: where the search takes over
RESERVE_K, RESERVE_S = 1.25, 45.0   # return when t + 1.25 x the way back + 45 s >= the budget [A]
ENTER_MAX_S = 360.0              # [A] no way in after 6 min: back to base, report the entrances seen
SURVEY_OFF = 3.0                 # m: survey points this far out from the building's corners


def _unique_cells(env, x, y):
    i = ((x - env.x0) / RES).astype(int)
    j = ((y - env.y0) / RES).astype(int)
    ok = env.in_grid(i, j)
    k = np.unique(i[ok] * env.ny + j[ok])
    return k // env.ny, k % env.ny


def _ray_cells(env, s, P, u0, u1, step=0.05, h_band=None, max_r=None):
    """Cells along the beams sensor s -> points P (fractions u0..u1 of each beam); with h_band only where the beam
    is at that height above the floor."""
    d = np.hypot(P[:, 0] - s[0], P[:, 1] - s[1])
    m = int(np.ceil(d.max() / step)) + 1 if len(d) else 0
    if m < 2:
        return np.zeros(0, int), np.zeros(0, int)
    u = np.linspace(0.0, 1.0, m)[None, :]
    u0 = np.broadcast_to(np.asarray(u0, float), (len(P),))[:, None]
    u1 = np.broadcast_to(np.asarray(u1, float), (len(P),))[:, None]
    keep = (u >= u0) & (u <= u1)
    if max_r is not None:
        keep &= u * d[:, None] <= max_r
    if h_band is not None:
        z = s[2] + u * (P[:, 2:3] - s[2])
        keep &= (z >= h_band[0]) & (z <= h_band[1])
    x = s[0] + u * (P[:, 0:1] - s[0])
    y = s[1] + u * (P[:, 1:2] - s[1])
    return _unique_cells(env, x[keep], y[keep])


class OutdoorMapper:
    """The yard on floor G, from both Airy clouds by the geometric rule above (only cells outside TravNet's area)."""

    def __init__(self, env, rng_seed=0):
        shape = (env.nx, env.ny)
        self.n_blk = np.zeros(shape, np.int16)
        self.n_low = np.zeros(shape, np.int16)     # ... of which with a return under the crouch height
        self.n_seen = np.zeros(shape, np.int16)
        self.seen = np.zeros(shape, bool)          # cells this rule has mapped (shown on the dashboard)
        self.over = np.zeros(shape, bool)          # blocked only above the crouched height: an overhang
        self.rng = np.random.default_rng(rng_seed)

    def update(self, env, clouds):
        """clouds: [(points in the world frame, sensor position), ...] (top and bottom Airy)."""
        if env.floor != 0:
            return
        out = ~env.allowed
        blk = np.zeros(out.shape, bool)
        low_ = np.zeros(out.shape, bool)
        free = np.zeros(out.shape, bool)
        r_obs = np.zeros(out.shape, bool)
        r_hit = np.zeros(out.shape, np.int16)
        for P, s in clouds:
            h = P[:, 2]
            r = np.hypot(P[:, 0] - env.x, P[:, 1] - env.y)
            near = r < OUT_R
            i, j = _unique_cells(env, *P[near & (h > STEP_H) & (h < ROBOT_H)][:, :2].T)
            blk[i, j] = True
            i, j = _unique_cells(env, *P[near & (h > STEP_H) & (h < CROUCH_H)][:, :2].T)
            low_[i, j] = True
            g = P[near & (np.abs(h) < GROUND_TOL)]
            if len(g) > 5000:
                g = g[self.rng.choice(len(g), 5000, replace=False)]
            if len(g) and s[2] > STEP_H:
                i, j = _ray_cells(env, s, g, 1.0 - STEP_H / s[2], 1.0)   # the beam is below 16 cm from here on
                free[i, j] = True
            low = (r < ROUGH_R) & (h < STEP_H)
            i, j = _unique_cells(env, *P[low][:, :2].T)
            r_obs[i, j] = True
            pi = ((P[low & (h >= 0.05), 0] - env.x0) / RES).astype(int)
            pj = ((P[low & (h >= 0.05), 1] - env.y0) / RES).astype(int)
            ok = env.in_grid(pi, pj)
            np.add.at(r_hit, (pi[ok], pj[ok]), 1)
        seen = (blk | free) & out
        self.n_seen[seen] += 1
        self.n_blk[blk & out] += 1
        self.n_low[low_ & out] += 1
        k = env.known[0]
        m = seen | (self.seen & out)
        lim = np.maximum(1, BLOCK_FRAC * self.n_seen)
        cls = np.where(self.n_blk >= lim, BLOCKED, FREE)
        # blocked only by returns above the crouched height (none under it): an overhang (a fallen lintel, a beam)
        self.over = (cls == BLOCKED) & (self.n_low < lim) & m
        modes = getattr(env, "modes", None)
        if modes is not None:            # an overhang the real robot crouches under (and so does the Gazebo robot)
            from modes import CROUCH as M_CROUCH     # (here: modes -> live_transitions -> transitions -> bench_search)
            cls[(cls == BLOCKED) & (self.n_low < lim) & modes.mask(0, M_CROUCH)] = CROUCH
        k[m] = cls[m]
        self.seen |= seen
        # rubble: as inside, a cell is rubble when >= 30 % of the scans that saw it found a return 5-16 cm high
        # (here >= 2 returns: the ground's own LiDAR noise reaches 5 cm now and then on open ground)
        if getattr(env, "_rough_hit", None) is not None:
            ro = r_obs & out
            env._rough_obs[0][ro] += 1
            env._rough_hit[0][ro & (r_hit >= 2)] += 1


class DoorFinder:
    """The building's facades and their openings, from the upper Airy (see the module notes)."""

    def __init__(self, env, rng_seed=1):
        shape = (env.nx, env.ny)
        self.tall = np.zeros(shape, np.int16)
        self.hit = np.zeros(shape, np.int16)       # returns at doorway height
        self.pas = np.zeros(shape, np.int16)       # beams crossing at doorway height
        self.side_of = {}                          # wall line -> outward side, when first seen
        self.frozen = False                        # inside: no new wall lines (a facade is learnt only from outside)
        self.doors = []
        self.rng = np.random.default_rng(rng_seed)

    def update(self, env, P, s):
        """P: the upper Airy's returns in the world frame; s: its position."""
        if env.floor != 0:
            return
        h = P[:, 2]
        r = np.hypot(P[:, 0] - env.x, P[:, 1] - env.y)
        i, j = _unique_cells(env, *P[(h > TALL[0]) & (h < TALL[1]) & (r < 2 * RAY_R)][:, :2].T)
        self.tall[i, j] += 1
        i, j = _unique_cells(env, *P[(h > DOOR_BAND[0]) & (h < DOOR_BAND[1]) & (r < RAY_R)][:, :2].T)
        self.hit[i, j] += 1
        Q = P[(r < 1.6 * RAY_R) & (r > 0.5) & (h > DOOR_BAND[0])]
        if len(Q) > 6000:
            Q = Q[self.rng.choice(len(Q), 6000, replace=False)]
        if len(Q):
            d = np.hypot(Q[:, 0] - s[0], Q[:, 1] - s[1])
            i, j = _ray_cells(env, s, Q, 0.0, np.clip(1.0 - 0.2 / np.maximum(d, 0.2), 0.0, 1.0), step=0.1,
                              h_band=DOOR_BAND, max_r=RAY_R)
            self.pas[i, j] += 1
        self._lines(env)

    # ---------------------------------------------------------------------------------------- facades
    def _lines(self, env):
        """Wall lines (axis, cell index) with >= 1.5 m of tall returns; their outward side when first seen."""
        T = self.tall >= 2
        out = []
        for axis in (0, 1):                        # 0: x = const (W / E facades), 1: y = const (S / N)
            cnt = T.sum(1 - axis).astype(float)
            c3 = cnt + np.r_[0, cnt[:-1]] + np.r_[cnt[1:], 0]
            for k in np.argsort(-c3):
                if c3[k] < 15:
                    break
                if any(a == axis and abs(k - q) <= 5 for a, q, _ in out):
                    continue
                key = (axis, k)
                if not self.frozen and key not in self.side_of and \
                        not any(a == axis and abs(k - q) <= 3 for a, q in self.side_of):
                    pos = env.cell_xy(k, 0)[0] if axis == 0 else env.cell_xy(0, k)[1]
                    me = env.x if axis == 0 else env.y
                    if abs(me - pos) > 0.5:
                        self.side_of[key] = 1 if me > pos else -1
                side = self.side_of.get(key) or next((v for (a, q), v in self.side_of.items()
                                                      if a == axis and abs(k - q) <= 3), None)
                if side is not None:
                    out.append((axis, k, side))
        self.lines = out

    def facades(self):
        """The outer wall line on each side: W, E, S, N -> (axis, cell index, outward side); a line counts only if
        no tall returns lie more than 0.5 m beyond it (an inner wall seen through a door is not a facade)."""
        best = {}
        ii, jj = np.nonzero(self.tall >= 2)
        if not len(ii):
            return best
        ext = {(0, -1): np.percentile(ii, 1), (0, 1): np.percentile(ii, 99),
               (1, -1): np.percentile(jj, 1), (1, 1): np.percentile(jj, 99)}
        for axis, k, side in getattr(self, "lines", []):
            if (ext[(axis, side)] - k) * side > 5:
                continue
            name = ("W", "E")[side > 0] if axis == 0 else ("S", "N")[side > 0]
            if name not in best or (k - best[name][1]) * side > 0:
                best[name] = (axis, k, side)
        return best

    def footprint(self, env):
        """The building's box as seen so far (x0, x1, y0, y1) from its tall returns, or None."""
        ii, jj = np.nonzero(self.tall >= 1)
        if len(ii) < 20:
            return None
        x0, y0 = env.cell_xy(np.percentile(ii, 1), np.percentile(jj, 1))
        x1, y1 = env.cell_xy(np.percentile(ii, 99), np.percentile(jj, 99))
        return x0, x1, y0, y1

    # ---------------------------------------------------------------------------------------- doors
    def find(self, env, new=True):
        """Update self.doors from the current evidence and the robot's map; returns them. new=False: only the
        status of the doors already found (the final report: evidence piled up over the whole mission, partly from
        far away and behind the base's tent / vehicle, would show gaps that are no doors; 16/12, s3138)."""
        k0 = env.known[0]
        for name, (axis, k, side) in self.facades().items():
            ii, jj = np.nonzero(self.tall[max(k - 1, 0):k + 2, :] >= 2) if axis == 0 else \
                np.nonzero(self.tall[:, max(k - 1, 0):k + 2] >= 2)
            along = jj if axis == 0 else ii
            if len(along) < 10:
                continue
            u_lo, u_hi = int(along.min()), int(along.max())
            # the doorway: no return at door height from the face to 0.3 m inward, and beams crossing 0.1-0.3 m
            # inward (behind the face: a beam grazing along the outside of a wall never gets there)
            lim = env.nx if axis == 0 else env.ny
            strip = [q for q in (k - side * q for q in range(0, 4)) if 0 <= q < lim]
            behind = [q for q in (k - side * q for q in range(1, 4)) if 0 <= q < lim]
            if axis == 0:
                hit = self.hit[strip, u_lo:u_hi + 1].sum(0)
                pas = self.pas[behind, u_lo:u_hi + 1].sum(0)
            else:
                hit = self.hit[u_lo:u_hi + 1, strip].sum(1)
                pas = self.pas[u_lo:u_hi + 1, behind].sum(1)
            op = (pas >= 3) & (hit == 0)
            op = op | (np.r_[False, op[:-1]] & np.r_[op[1:], False])        # close 1-cell gaps
            lab = np.cumsum(np.r_[True, op[1:] != op[:-1]])
            for g in np.unique(lab[op]):
                idx = np.nonzero(lab == g)[0]
                w = len(idx) * RES
                if not DOOR_MIN_W <= w <= DOOR_MAX_W:
                    continue
                u0, u1 = u_lo + idx[0], u_lo + idx[-1]
                uc = 0.5 * (u0 + u1)
                if axis == 0:
                    px = env.cell_xy(k, 0)[0]
                    cx, cy = px, env.cell_xy(0, uc)[1]
                    nrm = (side, 0.0)
                else:
                    py = env.cell_xy(0, k)[1]
                    cx, cy = env.cell_xy(uc, 0)[0], py
                    nrm = (0.0, side)
                status, why = self._status(env, k0, axis, k, side, u0, u1, strip)
                d = {"side": name, "x": float(cx), "y": float(cy), "w": float(w), "normal": nrm,
                     "out_xy": (cx + nrm[0] * APPROACH_M, cy + nrm[1] * APPROACH_M),
                     "in_xy": (cx - nrm[0] * APPROACH_M, cy - nrm[1] * APPROACH_M),
                     "status": status, "why": why}
                old = [o for o in self.doors if o["side"] == name and math.hypot(o["x"] - cx, o["y"] - cy) < 0.8]
                if old:
                    old[0].update({q: v for q, v in d.items()})
                elif new:
                    d["id"] = len(self.doors)
                    d["t_seen"] = float(env.t)
                    self.doors.append(d)
        for o in self.doors:
            n = sum(1 for p in self.doors if p["side"] == o["side"] and p["id"] <= o["id"])
            many = sum(1 for p in self.doors if p["side"] == o["side"]) > 1
            o["name"] = f"{o['side']} door" + (f" {n}" if many else "")
        return self.doors

    def _status(self, env, k0, axis, k, side, u0, u1, strip):
        pad = int(round(0.3 / RES))
        a0, a1 = max(u0 - pad, 0), u1 + pad + 1
        n0, n1 = int(math.ceil(LANE[0] / RES - 1e-6)), int(round(LANE[1] / RES))
        nrm = [k + side * q for q in range(n0, n1 + 1)]
        lim = env.nx if axis == 0 else env.ny
        nrm = [q for q in nrm if 0 <= q < lim]
        if not nrm:
            return "UNKNOWN", "beyond the map"
        if axis == 0:
            lane = k0[np.ix_(nrm, range(a0, min(a1, env.ny)))].T          # [along, outward]
            door = k0[np.ix_(strip, range(u0, u1 + 1))]
        else:
            lane = k0[np.ix_(range(a0, min(a1, env.nx)), nrm)]
            door = k0[np.ix_(range(u0, u1 + 1), strip)].T
        # low debris the real robot may fly over (modes.py) does not block the way in
        L = env.layer(0)
        fly = L["fly"] if L is not None else np.zeros_like(k0, bool)
        if axis == 0:
            lane_f = fly[np.ix_(nrm, range(a0, min(a1, env.ny)))].T
            door_f = fly[np.ix_(strip, range(u0, u1 + 1))]
        else:
            lane_f = fly[np.ix_(range(a0, min(a1, env.nx)), nrm)]
            door_f = fly[np.ix_(range(u0, u1 + 1), strip)].T
        # an overhang in the yard (blocked only above the crouched height, outdoor rule) that the real robot's rules
        # have not called a wall / no-go: a lane to crouch along, settled from close up (modes.py votes from ~1 m;
        # from the survey path a fallen lintel is only "blocked": 16/12, s3138 door A judged blocked from 8 m away)
        over = getattr(getattr(env, "outdoor", None), "over", None)
        if over is not None and getattr(env, "modes", None) is not None:
            from modes import NOGO as M_NOGO, WALL as M_WALL
            over = over & ~env.modes.mask(0, M_WALL) & ~env.modes.mask(0, M_NOGO)
        if over is None:
            over = np.zeros_like(k0, bool)
        if axis == 0:
            lane_o = over[np.ix_(nrm, range(a0, min(a1, env.ny)))].T
        else:
            lane_o = over[np.ix_(range(a0, min(a1, env.nx)), nrm)]
        lane_b = (lane == BLOCKED) & ~lane_f & ~lane_o
        door_b = (door == BLOCKED) & ~door_f
        seen = lane != UNKNOWN
        col_ok = ~lane_b.any(1) & (seen.mean(1) >= 0.5)
        best, run = 0, 0
        for v in col_ok:
            run = run + 1 if v else 0
            best = max(best, run)
        door_blk = door_b.any(0).mean() if door.size else 0.0
        if door_blk >= 0.5:
            return "BLOCKED", "the doorway itself is obstructed"
        if best * RES >= LANE_W:
            via = (["fly over the low debris (v3.1 rule)"] if lane_f.any() or door_f.any() else []) + \
                  (["crouch under the low beam"] if (lane == CROUCH).any() or (door == CROUCH).any()
                   or ((lane == BLOCKED) & lane_o).any() else [])
            return "OPEN", ", ".join(via)
        # debris hides the ground behind it: a lane mostly crossed by blocked cells is blocked even if not all seen
        if seen.mean() >= 0.6 or lane_b.any(1).mean() >= 0.6:
            return "BLOCKED", "debris in front of it: no lane the robot fits through"
        return "UNKNOWN", "not seen well enough yet"


# ------------------------------------------------------------------------------------------------ mission
def _approach_step(env, target, plan=None, max_t=None):
    """One leg towards a target not known to be reachable: the known-reachable cell that minimises the travel time
    there + 1.5 x the straight distance on to the target at driving speed. False if that is where it already is."""
    T, pred, idx = plan or env.distances()
    reach = np.isfinite(T)
    if max_t is not None:
        reach &= T <= max_t
    cand = np.argwhere(reach)
    if not len(cand):
        return False
    cx, cy = env.cell_xy(cand[:, 0], cand[:, 1])
    cost = T[cand[:, 0], cand[:, 1]] + 1.5 * np.hypot(cx - target[0], cy - target[1]) / V_DRIVE
    k = int(np.argmin(cost))
    if math.hypot(cx[k] - env.x, cy[k] - env.y) < 0.3:
        return False
    face = math.atan2(target[1] - cy[k], target[0] - cx[k])
    env.goto(*cand[k], plan=(T, pred, idx), face=face)
    return True


def _drive_time(env, plan, i, j, f=None):
    """Driving time (s) along the planned path to cell (i, j): its length at driving / crouching speed, in the air
    over a low obstacle at the hop speed + the transformations. The plan's own cost is not a time (10x near hazards,
    more on rubble: it only steers the path); None if not reachable."""
    T, pred, idx = plan
    if not env.in_grid(i, j) or not np.isfinite(T[i, j]):
        return None
    f = env.floor if f is None else f
    L = env.layer(f)
    FA = env._flown_air(f, L)
    cells = np.argwhere(idx >= 0)
    node, t, prev, prev_air = idx[i, j], 0.0, None, False
    while node >= 0:
        c = cells[node]
        air = env._air_cell(c[0], c[1], L) or (FA is not None and bool(FA[c[0], c[1]]))
        if prev is not None:
            v = V_HOP if air else V_CROUCH if env.known[f][prev[0], prev[1]] == CROUCH else V_DRIVE
            t += RES * math.hypot(*(c - prev)) / v
            if air != prev_air:
                t += T_HOP_UP if air else T_HOP_DOWN
        prev, prev_air = c, air
        node = pred[node]
    return t


def _hop_look(env, target, plan, reach=3.0):
    """Low debris the real robot may fly over (modes.py) hides the ground on the way to target: go up over it, as
    near the target as it can, and look (the scan from the air maps the ground behind it, search_env hop). False if
    there is no such place within reach m of the target, or the robot is already there."""
    L = env.layer(env.floor)
    if L is None or not L["fly"].any():
        return False
    T = plan[0]
    c = np.argwhere(L["fly"] & np.isfinite(T))
    if not len(c):
        return False
    cx, cy = env.cell_xy(c[:, 0], c[:, 1])
    d = np.hypot(cx - target[0], cy - target[1])
    # the fly cell nearest the target (over the obstacle's far edge: from there the floor right behind it is
    # seen, not shadowed by the obstacle itself); travel time only breaks ties (16/12, s3139)
    cost = np.where(d <= reach, d + 0.002 * T[c[:, 0], c[:, 1]], np.inf)
    k = int(np.argmin(cost))
    if not np.isfinite(cost[k]) or math.hypot(cx[k] - env.x, cy[k] - env.y) < 0.3:
        return False
    env.goto(*c[k], plan=plan, face=math.atan2(target[1] - cy[k], target[0] - cx[k]))
    return True


def _plan_from(env, f, x, y):
    """The plan on floor f from (x, y) instead of from the robot."""
    keep = env.x, env.y, env.floor
    try:
        env.x, env.y, env.floor = x, y, f
        return env.distances(f)
    finally:
        env.x, env.y, env.floor = keep


class SiteMission:
    """ENTER -> SEARCH -> RETURN -> DONE around an unchanged search policy. With finder=None (the fast benchmark,
    which starts inside the entrance): SEARCH -> RETURN -> DONE back to where it was put down."""

    def __init__(self, env, policy, log=print, finder=None, base=None, budget=BUDGET):
        self.env, self.pol, self.log, self.finder = env, policy, log, finder
        self.budget = budget             # s of mission the battery allows [A] (default: the 15 min budget)
        self.base = tuple(base) if base is not None else (env.x, env.y)
        self.phase = "ENTER" if finder is not None else "SEARCH"
        self.entry = self.exit = None
        self.why_return = None
        self.complete = False
        self.t_in = self.t_return = self.t_home = None
        self.i_return = None
        self.failed_doors = set()
        self.checked = set()             # openings looked at from close by that did not turn out open
        self.visited = set()
        self.ring = None                 # survey direction round the building, set at the first corner
        self.fly_fail = 0
        self.stuck = 0
        self.say = "starting at the base"
        if getattr(policy, "belief", 1) is None and hasattr(policy, "_init"):
            policy._init(env)            # the dashboard shows the (still empty) belief from the start

    def __getattr__(self, name):         # the dashboard reads the policy's belief through the mission
        pol = self.__dict__.get("pol")
        if pol is None:
            raise AttributeError(name)
        return getattr(pol, name)

    @property
    def last(self):
        return f"{self.phase}: {self.say}"

    # -------------------------------------------------------------------------------------- the way back
    def return_time(self):
        """Estimated seconds back to the base from here (fly down first if upstairs)."""
        env = self.env
        bi, bj = env.cell_of(*self.base)
        if env.floor == 0:
            t = _drive_time(env, env.distances(), bi, bj)
            return t if t is not None else 1.5 * math.hypot(env.x - self.base[0], env.y - self.base[1]) / V_DRIVE
        if not env.openings:
            return float("inf")
        plan = env.distances()
        T = plan[0]
        cand = np.argwhere(np.isfinite(T))
        xs, ys = env.cell_xy(cand[:, 0], cand[:, 1])
        e = np.min([edge_dist(o, xs, ys) for o in env.openings], 0)
        near = np.nonzero(e <= 1.0)[0]
        t_up = 60.0
        if len(near):
            k = near[int(np.argmin(T[cand[near, 0], cand[near, 1]]))]
            t_up = _drive_time(env, plan, *cand[k]) or 0.0
        hx, hy = env.hole_xy
        t0 = _drive_time(env, _plan_from(env, 0, hx, hy), bi, bj, f=0)
        t0 = t0 if t0 is not None else 1.5 * math.hypot(hx - self.base[0], hy - self.base[1]) / V_DRIVE
        return t_up + T_FLY + t0

    def _start_return(self, why):
        self.phase, self.why_return, self.t_return = "RETURN", why, self.env.t
        self.say = f"back to base: {why}"
        self.i_return = len(self.env.trail)
        self.log(f"t={self.env.t:4.0f}s RETURN TO BASE: {why}")

    # -------------------------------------------------------------------------------------- one decision
    def step(self) -> bool:
        """One decision. False when the mission is over (at the base, or no way back)."""
        env = self.env
        if self.phase == "ENTER":
            return self._enter()
        if self.phase == "SEARCH":
            need = RESERVE_K * self.return_time() + RESERVE_S
            if env.t + need >= self.budget:
                self._start_return(f"battery reserve (way back ~{need:.0f} s incl. reserve, {self.budget - env.t:.0f} s left)")
                return True
            ok = self.pol.act(env)
            self.say = self.pol.last
            if not ok:
                self.complete = True
                self._start_return("search complete")
            return True
        if self.phase == "RETURN":
            return self._return()
        return False

    def _enter(self):
        env = self.env
        doors = self.finder.find(env)
        if env.t > ENTER_MAX_S:
            self._start_return(f"no way in found in {ENTER_MAX_S / 60:.0f} min")
            return True
        plan = env.distances()
        T = plan[0]
        open_ = [d for d in doors if d["status"] == "OPEN" and d["id"] not in self.failed_doors]
        if open_:
            def est(d):
                i, j = env.cell_of(*d["out_xy"])
                if env.in_grid(i, j) and np.isfinite(T[i, j]):
                    return float(T[i, j])
                return 1.5 * math.hypot(d["out_xy"][0] - env.x, d["out_xy"][1] - env.y) / V_DRIVE + 5.0
            d = min(open_, key=est)
            face_in = math.atan2(-d["normal"][1], -d["normal"][0])
            if math.hypot(env.x - d["out_xy"][0], env.y - d["out_xy"][1]) < 0.45:
                i, j = env.cell_of(*d["in_xy"])
                if np.isfinite(T[i, j]):
                    self.say = f"go in through the {d['name']} ({d['w']:.1f} m wide)"
                    env.goto(i, j, plan=plan, face=face_in)
                    if math.hypot(env.x - d["in_xy"][0], env.y - d["in_xy"][1]) < 0.6:
                        self.phase, self.entry, self.t_in = "SEARCH", d, env.t
                        self.finder.frozen = True
                        self.log(f"t={env.t:4.0f}s ENTERED through the {d['name']} at ({d['x']:.1f}, {d['y']:.1f})")
                    return True
                if _hop_look(env, d["in_xy"], plan):
                    self.say = f"{d['name']}: low debris hides the way in: up over it to look"
                    return True
                self.failed_doors.add(d["id"])
                self.log(f"t={env.t:4.0f}s {d['name']}: no known way through the doorway, trying another")
                return True
            i, j = env.cell_of(*d["out_xy"])
            self.say = (f"{d['name']} is open: drive to it "
                        f"({sum(o['status'] == 'BLOCKED' for o in doors)} blocked entrance(s) seen)")
            if env.in_grid(i, j) and np.isfinite(T[i, j]):
                env.goto(i, j, plan=plan, face=face_in)
                return True
            if _approach_step(env, d["out_xy"], plan, max_t=20.0):
                return True
            if _hop_look(env, d["out_xy"], plan):
                self.say = f"{d['name']}: low debris on the way: up over it to look"
                return True
            self.failed_doors.add(d["id"])
            self.log(f"t={env.t:4.0f}s {d['name']}: cannot find a way to it, trying another")
            return True
        # an opening not seen well enough yet: go and look at it from close by (nearest first)
        unk = [d for d in doors if d["status"] == "UNKNOWN" and d["id"] not in self.checked]
        if unk:
            def est_u(d):
                i, j = env.cell_of(*d["out_xy"])
                if env.in_grid(i, j) and np.isfinite(T[i, j]):
                    return float(T[i, j])
                return 1.5 * math.hypot(d["out_xy"][0] - env.x, d["out_xy"][1] - env.y) / V_DRIVE + 5.0
            d = min(unk, key=est_u)
            if math.hypot(env.x - d["out_xy"][0], env.y - d["out_xy"][1]) < 0.8:
                self.checked.add(d["id"])
                return True
            self.say = f"an opening in the {d['side']} wall: go and check whether the robot fits through"
            i, j = env.cell_of(*d["out_xy"])
            face_in = math.atan2(-d["normal"][1], -d["normal"][0])
            if env.in_grid(i, j) and np.isfinite(T[i, j]) and T[i, j] <= 25.0:
                env.goto(i, j, plan=plan, face=face_in)
            elif not _approach_step(env, d["out_xy"], plan, max_t=20.0):
                if _hop_look(env, d["out_xy"], plan):
                    self.say = f"an opening in the {d['side']} wall behind low debris: up over the debris to look"
                else:
                    self.checked.add(d["id"])
            return True
        # no open entrance known: survey round the building, nearest corner first, then on round in that direction
        fp = self.finder.footprint(env)
        if fp is None:
            target, key = (env.x + 3.0 * math.cos(env.yaw), env.y + 3.0 * math.sin(env.yaw)), "ahead"
        else:
            x0, x1, y0, y1 = fp
            corners = {"SW": (x0 - SURVEY_OFF, y0 - SURVEY_OFF), "SE": (x1 + SURVEY_OFF, y0 - SURVEY_OFF),
                       "NE": (x1 + SURVEY_OFF, y1 + SURVEY_OFF), "NW": (x0 - SURVEY_OFF, y1 + SURVEY_OFF)}
            left = {k: v for k, v in corners.items() if k not in self.visited}
            if not left:
                self._start_return("survey complete: no open entrance found")
                return True
            order = ["SW", "SE", "NE", "NW"]
            if self.ring is None and self.visited:
                first = next(iter(self.visited))
                k0 = order.index(first)
                nb = {+1: order[(k0 + 1) % 4], -1: order[(k0 - 1) % 4]}
                # on along the side looked at least so far (its middle farthest from the trail driven)
                sides = ["S", "E", "N", "W"]          # SW-SE, SE-NE, NE-NW, NW-SW
                mid = {"S": (0.5 * (x0 + x1), y0), "E": (x1, 0.5 * (y0 + y1)), "N": (0.5 * (x0 + x1), y1),
                       "W": (x0, 0.5 * (y0 + y1))}
                tr = np.array([(x, y) for f_, x, y, _ in env.trail if f_ == 0])
                gap = lambda q: float(np.min(np.hypot(tr[:, 0] - mid[q][0], tr[:, 1] - mid[q][1])))  # noqa: E731
                self.ring = max((+1, -1), key=lambda r: gap(sides[k0] if r > 0 else sides[(k0 - 1) % 4]))
            if self.ring is None:
                key = min(left, key=lambda q: math.hypot(left[q][0] - env.x, left[q][1] - env.y))
            else:
                last = [q for q in order if q in self.visited]
                k = order.index(self._last_corner) if getattr(self, "_last_corner", None) else order.index(last[0])
                key = next(order[(k + self.ring * n) % 4] for n in range(1, 5) if order[(k + self.ring * n) % 4] in left)
            target = left[key]
        nb = sum(o["status"] == "BLOCKED" for o in doors)
        self.say = (f"survey round the building ({key} corner): no open entrance seen yet"
                    + (f", {nb} blocked" if nb else ""))
        if math.hypot(target[0] - env.x, target[1] - env.y) < 2.0 or not _approach_step(env, target, plan, max_t=20.0):
            self.visited.add(key)
            self._last_corner = key
        return True

    def _return(self):
        env = self.env
        if env.floor == 1:
            self.say = "fly down to floor G (the way back)"
            if env.fly(0):
                return True
            self.fly_fail += 1
            if self.fly_fail >= 3:
                self.say = "cannot get down to floor G: waits for the team (position sent)"
                self.log(f"t={env.t:4.0f}s RETURN failed: no way down from floor 1")
                self.phase = "DONE"
                return False
            env.t += 2.0
            env.sense(spin=False)
            return True
        if math.hypot(env.x - self.base[0], env.y - self.base[1]) <= 0.5:
            self.phase, self.t_home = "DONE", env.t
            self.exit = self._exit_door()
            self.say = "back at the base"
            self.log(f"t={env.t:4.0f}s BACK AT BASE" + (f" (out through the {self.exit['name']})" if self.exit else ""))
            return False
        plan = env.distances()
        T = plan[0]
        bi, bj = env.cell_of(*self.base)
        self.say = ("drive back to the base" + (f" ({self.why_return})" if self.why_return else ""))[:110]
        x0, y0 = env.x, env.y
        if np.isfinite(T[bi, bj]):
            env.goto(bi, bj, plan=plan)
        elif not _approach_step(env, self.base, plan):
            self.stuck += 1
        if math.hypot(env.x - x0, env.y - y0) < 0.05:
            self.stuck += 1
            env.t += 1.0
            env.sense(spin=False)
        if self.stuck >= 5:
            self.say = "no known way back to the base: waits for the team (position sent)"
            self.log(f"t={env.t:4.0f}s RETURN failed: no known way back")
            self.phase = "DONE"
            return False
        return True

    def _exit_door(self):
        """The door the way back went out through: the nearest door to where the trail left the building."""
        if self.finder is None or self.i_return is None:
            return None
        fp = self.finder.footprint(self.env)
        if fp is None:
            return None
        x0, x1, y0, y1 = fp
        for f, x, y, _ in self.env.trail[self.i_return:]:
            if f == 0 and not (x0 - 0.3 < x < x1 + 0.3 and y0 - 0.3 < y < y1 + 0.3):
                if self.finder.doors:
                    d = min(self.finder.doors, key=lambda o: math.hypot(o["x"] - x, o["y"] - y))
                    if math.hypot(d["x"] - x, d["y"] - y) < 1.5:
                        return d
                # out through an opening only seen from inside: named by the wall it crossed
                side = min({"W": abs(x - x0), "E": abs(x - x1), "S": abs(y - y0), "N": abs(y - y1)}.items(),
                           key=lambda kv: kv[1])[0]
                return {"name": f"opening in the {side} wall (seen from inside)", "x": x, "y": y}
        return None

    # -------------------------------------------------------------------------------------- results
    def summary(self, true_xy=None, base_r=1.2):
        """Scoring and report fields. true_xy: where the robot really ended (truth, scoring only)."""
        env = self.env
        if self.finder is not None:
            self.finder.find(env, new=False)     # the entrances' status as last seen
        home = self.t_home is not None
        if true_xy is not None:
            home = home and math.hypot(true_xy[0] - self.base[0], true_xy[1] - self.base[1]) <= base_r
        d = lambda o: None if o is None else {"name": o["name"], "x": round(o["x"], 2), "y": round(o["y"], 2)}  # noqa: E731
        return {"returned_to_base": bool(home), "return_reason": self.why_return, "search_complete": self.complete,
                "t_entered": self.t_in, "t_return_start": self.t_return, "t_home": self.t_home,
                "return_s": None if self.t_return is None or self.t_home is None else self.t_home - self.t_return,
                "entry": d(self.entry), "exit": d(self.exit),
                "doors": [{"name": o["name"], "status": o["status"], "why": o["why"], "x": round(o["x"], 2),
                           "y": round(o["y"], 2), "w": round(o["w"], 2), "t_seen": o["t_seen"]}
                          for o in (self.finder.doors if self.finder else [])],
                "final_floor": env.floor, "phase": self.phase}
