"""Multi-modal, multi-level path planner ("knowing the path").

Search space: state s = (level k, cell i, j, mode m),  m in {drive, crouch, crawl, fly},
on a 10 cm grid built from the heatmap layers.  Edge costs are ENERGY in joules,
from the sim's battery model (idle 25 W, 9 g/W hover efficiency, 3.9 kg):

    move  (same k, m)    : E = d * P_m / v_m                 (J per metre: drive ~90,
                                                              crouch ~125, crawl ~3 200,
                                                              fly ~1 530)
    switch m -> m' (same cell) : E = t_switch * P            (servo time at 60 deg/s,
                                                              + prop spin-up for fly)
    climb k -> k+1 (fly only, where open_up) : E = 3 m / 0.4 m/s * P_fly
    unknown cells (optimistic) : cost x unknown_cost_factor

Feasibility of a cell for a mode is exactly the heatmap's ok_<mode>
(drive/crouch/crawl), air_ok (fly) and open_up (vertical).  Taking off needs a
cell where the robot can stand (ok_drive); landing needs ok_drive too (the sim's
"FLOOR 1 FLAT -> LAND" check).  A* uses an admissible heuristic: straight-line
distance times the cheapest J/m of any mode, plus the climb energy per level.

Output: the path as (x, y, z, level, mode) samples, segmented by mode with
length, time and energy per segment -- the mode schedule the mission executes.
"""

from __future__ import annotations

import heapq
from dataclasses import dataclass

import numpy as np

MODES = ["drive", "crouch", "crawl", "fly"]
DRIVE, CROUCH, CRAWL, FLY = range(4)


@dataclass
class Segment:
    mode: str
    level: int
    start: tuple
    end: tuple
    length_m: float
    time_s: float
    energy_j: float


@dataclass
class Plan:
    found: bool
    points: list            # (x, y, z, level, mode)
    segments: list
    energy_j: float
    time_s: float
    expanded: int

    def schedule(self) -> str:
        if not self.found:
            return "NO PATH"
        return " -> ".join(f"{s.mode.upper()}[L{s.level}] {s.length_m:.1f} m" for s in self.segments)


def _reduce(a, f, how):
    nx, ny = a.shape[0] // f, a.shape[1] // f
    b = a[: nx * f, : ny * f].reshape(nx, f, ny, f)
    return getattr(b, how)(axis=(1, 3))


class MultiModalPlanner:
    def __init__(self, mlm, cfg, roi=None):
        self.cfg = cfg
        p = cfg.planning
        self.res = p.resolution
        L0 = mlm[0]
        self.f = max(1, int(round(self.res / L0.res)))
        self.origin = L0.origin
        self.levels = []
        for L in mlm.levels:
            f = self.f
            # a coarse cell is usable for a mode if some fine cell was seen usable
            # and no fine cell is known to be unusable (conservative at edges)
            ok = {}
            for mname in ("drive", "crouch", "crawl"):
                bad = L.ground_known & ~L.ok[mname]
                ok[mname] = _reduce(L.ok[mname], f, "any") & ~_reduce(bad, f, "any")
            ok["fly"] = _reduce(L.air_ok, f, "any") & ~_reduce(L.ground_known & ~L.air_ok, f, "any")
            lay = {
                "ok": ok,
                "known": _reduce(L.ground_known, f, "any"),
                "blocked": _reduce(L.mode_map == 5, f, "any"),
                "open_up": _reduce(L.open_up, f, "any"),
                "elev": _reduce(np.nan_to_num(L.elevation, nan=L.base), f, "max"),
                "base": L.base,
            }
            self.levels.append(lay)
        self.nx, self.ny = self.levels[0]["known"].shape
        self.roi = np.ones((self.nx, self.ny), bool)
        if roi is not None:
            xs = self.origin[0] + (np.arange(self.nx) + 0.5) * self.res
            ys = self.origin[1] + (np.arange(self.ny) + 0.5) * self.res
            X, Y = np.meshgrid(xs, ys, indexing="ij")
            self.roi = (X >= roi[0]) & (X <= roi[1]) & (Y >= roi[2]) & (Y <= roi[3])

        self.speed = dict(vars(p.speed_m_s))
        pw = dict(vars(p.power_w))
        self.jpm = np.array([pw[m] / self.speed[m] for m in MODES])
        self.power = np.array([pw[m] for m in MODES])
        self.unknown_factor = p.unknown_cost_factor
        st = p.switch_time_s
        self.switch = np.full((4, 4), np.inf)
        for a in range(4):
            self.switch[a, a] = 0.0
        pairs = {(DRIVE, CROUCH): "drive>crouch", (CROUCH, DRIVE): "crouch>drive", (DRIVE, CRAWL): "drive>crawl",
                 (CRAWL, DRIVE): "crawl>drive", (DRIVE, FLY): "drive>fly", (FLY, DRIVE): "fly>drive"}
        for (a, b), key in pairs.items():
            self.switch[a, b] = float(st[key]) * max(self.power[a], self.power[b])
        self.climb_j = cfg.building.floor_height / 0.4 * self.power[FLY]
        # search cost = energy x risk weight on every flight edge (drive-first policy);
        # the reported energy is always the unweighted physical estimate
        self.risk = float(getattr(p, "fly_risk_factor", 1.0))
        self.energy_jpm = self.jpm.copy()
        self.energy_switch = self.switch.copy()
        self.energy_climb = self.climb_j
        self.jpm = self.jpm * np.array([1, 1, 1, self.risk])
        self.switch[DRIVE, FLY] *= self.risk
        self.switch[FLY, DRIVE] *= self.risk
        self.climb_j *= self.risk

    # ------------------------------------------------------------------ helpers
    def xy_to_ij(self, x, y):
        return int((x - self.origin[0]) / self.res), int((y - self.origin[1]) / self.res)

    def ij_to_xy(self, i, j):
        return self.origin[0] + (i + 0.5) * self.res, self.origin[1] + (j + 0.5) * self.res

    def feasible(self, k, i, j, m, allow_unknown=True):
        if not (0 <= i < self.nx and 0 <= j < self.ny) or not self.roi[i, j]:
            return None
        lay = self.levels[k]
        if lay["ok"][MODES[m]][i, j]:
            return 1.0
        if allow_unknown and not lay["known"][i, j] and m != FLY:
            return self.unknown_factor
        return None

    # ------------------------------------------------------------------ search
    def plan(self, start_xy, start_level, goal_xy, goal_level, allow_unknown=True, modes=MODES,
             max_expand=600_000, start_mode="drive") -> Plan:
        allowed = [MODES.index(m) for m in modes]
        si, sj = self.xy_to_ij(*start_xy)
        gi, gj = self.xy_to_ij(*goal_xy)
        if not (0 <= si < self.nx and 0 <= sj < self.ny and 0 <= gi < self.nx and 0 <= gj < self.ny):
            return Plan(False, [], [], np.inf, np.inf, 0)
        nl = len(self.levels)
        INF = np.inf
        g = np.full((nl, self.nx, self.ny, 4), INF)
        parent = {}
        h_jpm = float(min(self.jpm[a] for a in allowed))

        def h(k, i, j):
            return np.hypot(i - gi, j - gj) * self.res * h_jpm + abs(k - goal_level) * self.climb_j

        start = (start_level, si, sj, MODES.index(start_mode))
        g[start] = 0.0
        pq = [(h(start_level, si, sj), 0.0, start)]
        nbrs = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]
        expanded = 0
        goal_state = None
        while pq:
            f, gc, s = heapq.heappop(pq)
            if gc > g[s]:
                continue
            k, i, j, m = s
            expanded += 1
            if k == goal_level and abs(i - gi) <= 1 and abs(j - gj) <= 1 and m != FLY:
                goal_state = s
                break
            if expanded > max_expand:
                break

            def relax(ns, cost):
                ng = gc + cost
                if ng < g[ns]:
                    g[ns] = ng
                    parent[ns] = s
                    heapq.heappush(pq, (ng + h(ns[0], ns[1], ns[2]), ng, ns))

            # planar moves
            for di, dj in nbrs:
                ni, nj = i + di, j + dj
                fac = self.feasible(k, ni, nj, m, allow_unknown)
                if fac is None:
                    continue
                relax((k, ni, nj, m), np.hypot(di, dj) * self.res * self.jpm[m] * fac)
            # mode switches in place
            for m2 in allowed:
                if m2 == m or not np.isfinite(self.switch[m, m2]):
                    continue
                if m2 == FLY or m == FLY:   # take-off / landing need a standing cell + airspace
                    lay = self.levels[k]
                    if not (lay["ok"]["drive"][i, j] and lay["ok"]["fly"][i, j]):
                        continue
                elif self.feasible(k, i, j, m2, allow_unknown) is None:
                    continue
                relax((k, i, j, m2), self.switch[m, m2])
            # vertical flight through an opening
            if m == FLY:
                if k + 1 < nl and self.levels[k]["open_up"][i, j] and self.levels[k + 1]["ok"]["fly"][i, j]:
                    relax((k + 1, i, j, FLY), self.climb_j)
                if k > 0 and self.levels[k - 1]["open_up"][i, j] and self.levels[k - 1]["ok"]["fly"][i, j]:
                    relax((k - 1, i, j, FLY), self.climb_j * 0.6)

        if goal_state is None:
            return Plan(False, [], [], np.inf, np.inf, expanded)
        path = [goal_state]
        while path[-1] in parent:
            path.append(parent[path[-1]])
        path.reverse()
        return self._summarise(path, g, expanded)

    def _summarise(self, path, g, expanded) -> Plan:
        pts = []
        for k, i, j, m in path:
            x, y = self.ij_to_xy(i, j)
            lay = self.levels[k]
            z = lay["elev"][i, j] + (self.cfg.planning.cruise_clearance + 0.35 if m == FLY else 0.0)
            pts.append((x, y, float(z), k, MODES[m]))
        segs, cur = [], None
        for a, b, sa, sb in zip(pts[:-1], pts[1:], path[:-1], path[1:]):
            mode, lvl = b[4], b[3]
            if sa[3] != sb[3]:                                  # mode switch in place
                e, d, t = self.energy_switch[sa[3], sb[3]], 0.0, self.energy_switch[sa[3], sb[3]] / max(self.power[sa[3]], self.power[sb[3]])
            elif sa[0] != sb[0]:                                # climb / descend
                e, d, t = self.energy_climb, abs(b[2] - a[2]), self.cfg.building.floor_height / 0.4
            else:
                d = float(np.hypot(b[0] - a[0], b[1] - a[1]))
                e, t = d * self.energy_jpm[sb[3]], d / self.speed[mode]
            if cur is None or cur.mode != mode or cur.level != lvl:
                cur = Segment(mode, lvl, a[:3], b[:3], 0.0, 0.0, 0.0)
                segs.append(cur)
            cur.end = b[:3]
            cur.length_m += d
            cur.time_s += t
            cur.energy_j += e
        segs = [s for s in segs if s.length_m > 0.05 or s.energy_j > 1]
        return Plan(True, pts, segs, float(sum(s.energy_j for s in segs)), float(sum(s.time_s for s in segs)), expanded)

    def ascii_row(self, level: int, y: float = 0.0) -> str:
        """One-line view of a grid row: D drive, u crouch, c crawl, O opening, f fly, # blocked, ' ' unknown."""
        j = self.xy_to_ij(0.0, y)[1]
        lay = self.levels[level]
        out = []
        for i in range(self.nx):
            o = lay["ok"]
            out.append("D" if o["drive"][i, j] else "u" if o["crouch"][i, j] else "c" if o["crawl"][i, j]
                       else "O" if lay["open_up"][i, j] else "f" if o["fly"][i, j]
                       else "#" if lay["known"][i, j] else " ")
        return "".join(out)
