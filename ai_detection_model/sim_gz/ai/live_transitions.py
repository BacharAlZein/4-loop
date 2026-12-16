"""Live in Gazebo: would the REAL robot (v1.6, kneel & flip) change mode here? Decided from the Airy clouds.

transitions.py answers "where must the real robot transition" from the exact building geometry. This module asks
the sensor question during a live mission: at every scan the robot takes while driving, measure the ground ahead
along its planned path from both Airy clouds, and apply the v3.1 decision tree (transitions.classify: step 5 cm,
crawl <= 12 cm, fly over if >= 0.8 m clear, crouch / drive gaps from the real robot's heights). The real robot
halts STOP_AT = 0.85 m from its front LiDAR before it transforms, so a decision counts once the obstacle is that
close or closer.

It is passive: the Gazebo brain still drives the larger Gazebo robot (decision 12/12/2026, no retraining) and is
not told. At the end, evaluate() compares the live decisions with the geometry along the robot's TRUE path
(transitions.analyse) and reports how many fly-over / crawl / crouch / blocked places the LiDAR caught in time,
and how many it called that are not there.

Measurement (robot frame, x ahead): the path ahead is cut into 10 cm bins of the real robot's 0.32 m track. In each
bin the cloud points above the floor are stacked as in transitions.column_profile (a solid less than 15 cm above
the stack is part of it); the obstacle height is the second highest point of the stack (one noisy return is not
an obstacle) and needs >= 2 returns. Bins the LiDAR did not hit stay unknown; the decision uses what it saw.
"""

from __future__ import annotations

import math

import numpy as np

from common import BASE_Z, LIDAR_Z, world_to_base
from transitions import (AIR, WALL_H, CRAWL_MAX, FLY_OVER_CLEAR, H_CROUCH, H_DRIVE, HALF_TRACK, MARGIN, NOSE, STEP,
                         STOP_AT, UNDER, analyse, classify)

LOOK = 2.0          # m of path ahead of the front LiDAR (v3.1 RULES.look)
BIN = 0.10          # m along the path
FLOOR_TOL = 0.03    # m: returns below this are the floor (LiDAR noise 2 cm)
MIN_PTS = 2         # returns needed before a bin counts as an obstacle
MATCH_R = 0.6       # m: a live decision and a geometry event this close are the same place
# Blind band of the two-dome design [A] (each Airy covers 0-90 deg, sim_gz/models/morphobot_airy): the lower dome
# looks down from 0.20 m, the upper one up from 0.42 m, so nothing between those heights is ever hit at range.
BAND_LO = BASE_Z + 0.01 - LIDAR_Z
BAND_HI = BASE_Z + 0.01 + LIDAR_Z
# [A] A height within the LiDAR noise (v3.1 lidarSigma 2 cm) above the crawl limit is not taken as proof that the
# robot must fly: it crawls, and the physical check at contact still makes it hop if the rubble is really higher.
# (Without this, a 13 cm reading after an 8 cm one turned a crawl into a full kneel-flip-fly at t=13 s, s137.)
CRAWL_BAND = 0.02
WALL_GAP = 0.35     # m: on a wall 1-2 m away the upper dome's rings (2.8 deg apart) land up to ~0.3 m apart


def _bins_along(path_b, n_bins):
    """Centres and headings of n_bins along a polyline in the robot frame, starting at the front LiDAR."""
    seg = np.diff(path_b, axis=0)
    L = np.hypot(seg[:, 0], seg[:, 1])
    s = np.r_[0, np.cumsum(L)]
    out = []
    for k in range(n_bins):
        d = NOSE + (k + 0.5) * BIN
        i = min(np.searchsorted(s, d) - 1, len(seg) - 1)
        i = max(i, 0)
        u = (d - s[i]) / max(L[i], 1e-9)
        c = path_b[i] + u * seg[i]
        out.append((c[0], c[1], math.atan2(seg[i, 1], seg[i, 0]), d - NOSE))
    return out


class TransitionMonitor:
    def __init__(self):
        self.now = {"action": "DRIVE", "dist": None, "h": 0.0}
        self.events = []          # live decisions (t, floor, action, obstacle world x, y, h, gap, clear, dist)
        self.n_checks = 0
        self._last = None

    def update(self, env, obs, path_world):
        """One scan while driving. path_world: the planned path [(x, y), ...] in the robot's map frame."""
        pose = obs["pose"]
        x, y, _, yaw = pose
        # path ahead in the robot frame (straight ahead if there is no plan left)
        pts = np.array(path_world, float).reshape(-1, 2) if path_world else np.zeros((0, 2))
        if len(pts):
            k = int(np.argmin(np.hypot(pts[:, 0] - x, pts[:, 1] - y)))
            pts = pts[k:]
        pb = world_to_base(np.c_[pts, np.zeros(len(pts))], pose)[:, :2] if len(pts) else np.zeros((0, 2))
        pb = pb[np.hypot(pb[:, 0], pb[:, 1]) > 0.05] if len(pb) else pb
        if len(pb) == 0 or np.hypot(*(pb[-1])) < NOSE + 0.3:    # at the goal: nothing ahead to drive over
            self.now = {"action": "DRIVE", "dist": None, "h": 0.0, "idle": True}
            return self.now
        pb = np.vstack([[0.0, 0.0], pb])
        if np.hypot(*pb[-1]) < NOSE + LOOK:                      # the plan ends sooner: hold its last heading
            d = pb[-1] - pb[-2] if len(pb) > 1 else np.array([1.0, 0.0])
            pb = np.vstack([pb, pb[-1] + d / max(np.hypot(*d), 1e-9) * (NOSE + LOOK)])
        n_bins = int(LOOK / BIN)
        bins = _bins_along(pb, n_bins)

        cloud = np.concatenate([obs["top"], obs["bottom"]])
        hz = cloud[:, 2] + BASE_Z + 0.01                     # height above this floor
        keep = (hz > -0.2) & (hz < 3.5)
        cloud, hz = cloud[keep], hz[keep]
        rows = []                                            # (dist ahead, h, gap, clear, seen)
        for cx, cy, hd, dist in bins:
            c, s = math.cos(hd), math.sin(hd)
            dx, dy = cloud[:, 0] - cx, cloud[:, 1] - cy
            along, across = c * dx + s * dy, -s * dx + c * dy
            m = (np.abs(along) <= BIN / 2) & (np.abs(across) <= HALF_TRACK)
            z = np.sort(hz[m])
            if len(z) == 0:
                rows.append((dist, None, None, None, False))
                continue
            floor_seen = bool((z <= FLOOR_TOL).any())
            z = z[z > FLOOR_TOL]
            # a wall (or a pile taller than the robot): returns from the blind band up past WALL_H with no big
            # gap. The planner goes around it and nothing behind it is seen: stop here, like the geometry does.
            run = z[z >= BAND_LO - 0.06]
            if len(run) and run[0] <= BAND_HI + 0.15:
                brk = np.nonzero(np.diff(run) > WALL_GAP)[0]
                if (run[brk[0]] if len(brk) else run[-1]) > WALL_H:
                    break
            top, above, stack = 0.0, math.inf, []
            if not floor_seen:
                # only returns above the lower dome's height and no floor: an overhang (a beam right ahead, the floor
                # under it hidden by the robot's own body), not something standing on the floor, whose lower part
                # the lower dome would see [A] (since 16/12: a 0.50 m beam read as a 50 cm obstacle -> FLY OVER)
                if not len(z) or z[0] >= H_DRIVE + MARGIN or z[0] > BAND_LO + 0.06:
                    rows.append((dist, None, None, None, False))
                    continue
                top, stack = float(z[0]), [float(z[0])]     # floor hidden: the lowest return stands on it
            for v in z:                                      # walk up the stack from the floor
                bridged = top >= BAND_LO - 0.06 and v <= BAND_HI + UNDER     # continues through the blind band
                if v <= top + UNDER or bridged:
                    stack.append(v)
                    top = max(top, v)
                else:
                    above = v
                    break
            st = np.sort(np.array(stack))                    # highest return with a second one within 3 cm:
            ok = np.r_[np.diff(st) <= 0.03, False] | np.r_[False, np.diff(st) <= 0.03]   # one stray return is noise
            h = float(st[ok].max()) if len(stack) >= MIN_PTS and ok.any() else 0.0
            if above < BAND_HI + 0.06:                       # first seen at the band's top: may start lower, unseen
                above = min(above, max(BAND_LO, h + 0.01))
            if h > WALL_H:
                break
            rows.append((dist, h, above, above - h, True))
        self.n_checks += 1

        # nearest thing that is not plain driving, as perception.js decide() does
        act, info = "DRIVE", None
        for k, (dist, h, gap, clear, seen) in enumerate(rows):
            if not seen:
                continue
            a = classify(h, gap, clear)
            if a == "DRIVE":
                continue
            if a in ("CRAWL", "FLY OVER", "BLOCKED") and h > STEP:   # the whole obstacle: its highest bin
                j = k
                while j + 1 < len(rows) and rows[j + 1][4] and rows[j + 1][1] > STEP:
                    j += 1
                hs = [r[1] for r in rows[k:j + 1]]
                cl = min(r[3] for r in rows[k:j + 1])
                gp = min(r[2] for r in rows[k:j + 1])
                h = max(hs)
                a = classify(h, gp, cl)
                if a == "FLY OVER" and h <= CRAWL_MAX + CRAWL_BAND:
                    a = "CRAWL"
                gap, clear = gp, cl
            act, info = a, (dist, h, gap, clear, bins[k])
            break
        if info is None:
            self.now = {"action": "DRIVE", "dist": None, "h": 0.0}
            return self.now
        dist, h, gap, clear, (bx, by, _, _) = info
        wx = x + math.cos(yaw) * bx - math.sin(yaw) * by
        wy = y + math.sin(yaw) * bx + math.cos(yaw) * by
        self.now = {"action": act, "dist": round(dist, 2), "h": round(float(h), 3),
                    "gap": None if not np.isfinite(gap) else round(float(gap), 3),
                    "clear": None if not np.isfinite(clear) else round(float(clear), 3), "triggered": dist <= STOP_AT}
        if dist <= STOP_AT:                                  # the real robot halts here and changes mode
            e = {"t": round(env.t, 1), "floor": env.floor, "action": act, "x": round(wx, 2), "y": round(wy, 2),
                 "h": round(float(h), 3), "gap": self.now["gap"], "clear": self.now["clear"], "dist": round(dist, 2)}
            same = self._last and self._last["action"] == act and self._last["floor"] == env.floor and \
                math.hypot(self._last["x"] - wx, self._last["y"] - wy) < MATCH_R
            if not same:
                self.events.append(e)
                if env.log:
                    env.log(f"  t={env.t:5.0f}s REAL ROBOT (v3.1 rules): {act} - obstacle {100 * h:.0f} cm, "
                            f"{dist:.2f} m ahead" + (" -> switch to the air (kneel & flip)" if act in AIR else ""))
            self._last = e
        return self.now

    def evaluate(self, seed, true_trail):
        """Live decisions vs the geometry along the TRUE path. Positions in the robot's map frame and the truth
        frame differ by the position error (~0.1-0.2 m), well inside MATCH_R."""

        class _T:                                            # transitions.analyse only needs .trail
            trail = true_trail

        g = analyse(seed, _T)
        truth = [e for e in g["events"] if e["action"] in ("CROUCH", "CRAWL", "FLY OVER", "BLOCKED")]
        live = list(self.events)
        out = {"geometry_events": len(truth), "live_events": len(live)}
        hit_t = [False] * len(truth)
        hit_l = [False] * len(live)
        for i, e in enumerate(truth):
            for j, d in enumerate(live):
                if d["floor"] == e["floor"] and math.hypot(d["x"] - e["x"], d["y"] - e["y"]) < MATCH_R + e["length_m"] / 2:
                    hit_t[i] = hit_l[j] = True
        for a in ("FLY OVER", "CRAWL", "CROUCH", "BLOCKED"):
            ti = [i for i, e in enumerate(truth) if e["action"] == a]
            li = [j for j, d in enumerate(live) if d["action"] == a]
            same = sum(1 for i in ti if any(live[j]["action"] == a and live[j]["floor"] == truth[i]["floor"] and
                                            math.hypot(live[j]["x"] - truth[i]["x"], live[j]["y"] - truth[i]["y"])
                                            < MATCH_R + truth[i]["length_m"] / 2 for j in range(len(live))))
            out[a] = {"geometry": len(ti), "live": len(li), "caught_same_mode": same,
                      "caught_any_mode": sum(hit_t[i] for i in ti), "live_not_in_geometry": sum(not hit_l[j] for j in li)}
        fo = [e for e in truth if e["action"] == "FLY OVER"]
        out["first_aerial_geometry_t"] = fo[0]["t"] if fo else None
        la = [d for d in live if d["action"] in AIR]
        out["first_aerial_live_t"] = la[0]["t"] if la else None
        out["geometry_distance_by_mode_m"] = g["distance_by_mode_m"]
        return out
