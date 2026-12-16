"""Search policies: where should the robot look next?

FrontierPolicy (baseline, classic exploration)
    Drive to the nearest frontier (edge of the known map) inside the building; fly up through the slab hole
    when the floor is explored. The camera only sees what happens to be in front of it on the way.

AISearchPolicy (the AI search brain)
    Keeps a survivor-belief map per floor: the probability that an unseen survivor is still in each cell.
    Every camera frame lowers the belief in the cells it saw, by the detector's measured recall at that
    distance (Bayesian "negative evidence"). Each decision:
      1. VERIFY: an unconfirmed detection gets a second viewpoint 1.5-3.5 m away from a different angle
         (multi-view confirmation, so the robot reports quickly and never on a single false alarm);
      2. NEXT BEST VIEW: among reachable viewpoints and headings, maximise
             (expected survivors seen + exploration value of unknown space) / (travel time + overhead),
         optionally with a 360 deg scan when that sees more per second;
      3. FLOOR CHANGE: fly up through the hole when the other floor's expected yield per second is higher;
      4. stop when nothing is worth the time.
    Everything it uses is the robot's own map and the networks' outputs; the truth is never read.
    A learned policy (reinforcement learning) can later replace step 2 with the same inputs and the same
    safety layer (paths only through known-traversable cells).
"""

from __future__ import annotations

import math

import numpy as np

from ceiling import edge_dist
from common import HFOV
from geometry import BLOCKED
from search_env import CAM_R, LIDAR_R, RES, SAME_PERSON_M, T_FLY, T_SPIN, UNKNOWN, p_detect


class FrontierPolicy:
    name = "frontier"

    def __init__(self, spin: bool = False):
        self.failed = set()
        self.spin = spin
        self.last = "start"           # the current decision in words, for the mission dashboard

    def act(self, env) -> bool:
        plan = env.distances()
        T = plan[0]
        F = env.frontier() & np.isfinite(T) & self._building(env)
        for c in self.failed:
            F[c] = False
        if F.any():
            cand = np.argwhere(F)
            t = T[F]
            far = t > 2.0 / 0.4                   # prefer frontiers at least ~2 m away (fewer tiny moves)
            k = int(np.argmin(np.where(far, t, t + 1e3)))
            i, j = cand[k]
            gx, gy = env.cell_xy(i, j)
            self.last = f"explore the nearest unknown area at ({gx:.1f}, {gy:.1f})" + (" + 360 scan" if self.spin else "")
            x0, y0 = env.x, env.y
            env.goto(i, j, plan=plan, spin=self.spin)
            if math.hypot(env.x - x0, env.y - y0) < 0.2:
                self.failed.add((i, j))
            return True
        self.last = "floor explored: fly up through the opening"
        if env.floor == 0 and env.hole_known and env.fly_up():
            return True
        self.last = "nothing left to explore: search complete"
        return False

    @staticmethod
    def _building(env):
        # the building as the robot's upper Airy has seen it so far (under a ceiling), no plan given
        return env.search_area()


class FrontierScanPolicy(FrontierPolicy):
    """Stronger hand-designed baseline: frontier exploration with a 360 deg camera scan at every stop."""

    name = "frontier_scan"

    def __init__(self):
        super().__init__(spin=True)


class AISearchPolicy:
    name = "ai_search"
    FAR_REF = 20.0                  # s of travel at which far_pow changes nothing

    def __init__(self, n_rays: int = 72, n_cand: int = 160, explore_w: float = 0.02, rng_seed: int = 0,
                 done_fraction: float = 0.10, min_rate: float = 0.05, stop_s: float = 6.0, min_move: float = 1.0,
                 verify_max: int = 2, turn_s: float = 4.0, spin_bias: float = 2.5, verify_nearest: bool = True,
                 clear_confirmed: bool = True, far_pow: float = 1.5, fly_far: bool = True,
                 revisit: float = 3.0, verify_strong: tuple = (5, 4),
                 skip_searched: bool = True):
        # Defaults tuned 13/12/2026 on 100 unseen buildings (300-399) for natural motion: a stop costs 6 s, a half
        # turn before setting off 4 s, no 0.1-1 m shuffles, 2 second looks per detection, a 360 deg scan only if it
        # is 2.5x better than one look (in practice: none), stop with < 6 % of the belief left. Against the v3.1
        # settings (2 s, 0, 3, 0, 1.0, 3 %): same survivors found (97.2 %, all found 93 %), everyone found 175 s
        # instead of 197 s, missions 555 s instead of 725 s, 0.1 instead of 19 scans; success 88 % vs 90 %.
        self.n_rays, self.n_cand, self.explore_w = n_rays, n_cand, explore_w
        # stop_s: time charged per stop (brake, turn, settle); min_move: viewpoints closer than this (m) are not
        # driven to (turning on the spot is still allowed); verify_max: second-look attempts per detection;
        # turn_s: time charged for a half turn before setting off (0 = turning is free, as before)
        self.stop_s, self.min_move, self.verify_max, self.turn_s = stop_s, min_move, verify_max, turn_s
        self.verify_nearest = verify_nearest    # open detections: the nearest one is checked first
        self.clear_confirmed = clear_confirmed  # no belief left within SAME_PERSON_M of a confirmed survivor
        self.far_pow = far_pow                  # > 1: views far away count less than their travel time alone
        self._cleared = set()
        # fly_far: the floor-change value gets the same distance discount as the views (it is far by nature);
        # revisit: after two floor changes, another one must beat the best view here by this factor
        self.fly_far, self.revisit = fly_far, revisit
        # a candidate seen >= verify_strong[0] times gets verify_strong[1] second-look tries instead of verify_max
        # (a survivor lying half hidden scores ~0.75 per frame: it needs more views to pass the score gate)
        self.verify_strong = verify_strong
        self.skip_searched = skip_searched      # no flight to a floor that already counts as searched
        self.spin_bias = spin_bias      # a 360 deg scan is chosen only when it beats the best single view by this factor
        # stop when < done_fraction of the survivor belief is left on every reachable floor, or when the best
        # view gains < min_rate belief cells per second (re-searching is worth it while the budget lasts)
        self.done_fraction, self.min_rate = done_fraction, min_rate
        self.rng = np.random.default_rng(rng_seed)
        self.belief = None
        self.seen_frames = 0
        self.verify_tries = {}
        self.last = "start"           # the current decision in words, for the mission dashboard
        # A real detector looking at the same scene from the same spot makes the same mistake again: frames
        # from a viewpoint already used (same 0.4 m cell, same 30 deg heading) carry no new information.
        self.used_views = set()

    @staticmethod
    def _view_key(f, x, y, yaw):
        return (f, int(round(x / 0.4)), int(round(y / 0.4)), int(round(yaw / (math.pi / 6))) % 12)

    # ------------------------------------------------------------------------------------------ belief
    def _init(self, env):
        # "not yet checked" everywhere; only cells the robot has seen to be inside the building (under a
        # ceiling, ceiling.py) count as places a survivor could be, so the search area grows as it explores
        self.belief = np.ones((2, env.nx, env.ny))
        self.pd_mean = lambda d: p_detect(env.model, d, False) * (0.6 + 0.4 * env.model["buried_factor"])

    def _rays(self, env, f, x, y, angles, rmax, air=None):
        """Cells along each ray through the robot's map (unknown = transparent), up to 0.3 m past the first
        known obstacle (the visible surface of a body is a few cells deep). Returns i, j, dist, ray id.
        air: per viewpoint (or one bool), in the air over a low obstacle (live mode layer): it sees over the
        obstacles it may fly over."""
        d = np.arange(0.05, rmax, 0.05)
        px = x[..., None, None] + np.cos(angles)[..., :, None] * d if np.ndim(x) else x + np.cos(angles)[:, None] * d
        py = y[..., None, None] + np.sin(angles)[..., :, None] * d if np.ndim(y) else y + np.sin(angles)[:, None] * d
        i = ((px - env.x0) / RES).astype(int)
        j = ((py - env.y0) / RES).astype(int)
        ok = env.in_grid(i, j)
        ic, jc = np.clip(i, 0, env.nx - 1), np.clip(j, 0, env.ny - 1)
        blocked = env.known[f][ic, jc] == BLOCKED
        fly = env.fly_cells(f) if air is not None else None
        if fly is not None and np.any(air):
            a = np.asarray(air, bool)
            blocked &= ~(fly[ic, jc] & (a[..., None, None] if a.ndim else a))
        blocked |= ~ok
        first = np.where(blocked.any(-1), blocked.argmax(-1), blocked.shape[-1] - 1)
        k = np.arange(len(d))
        vis = (k <= first[..., None] + int(0.3 / 0.05)) & ok
        vis &= (k <= first[..., None]) | blocked
        return ic, jc, np.broadcast_to(d, vis.shape), vis

    def _update(self, env):
        # around a confirmed survivor nothing new can be reported (sightings within SAME_PERSON_M are the same
        # person): no belief left there, so the search does not keep coming back to look behind the body
        for tr in env.tracks:
            if tr.confirmed and self.clear_confirmed and id(tr) not in self._cleared:
                self._cleared.add(id(tr))
                gx, gy = env.cell_xy(np.arange(env.nx)[:, None], np.arange(env.ny)[None, :])
                self.belief[tr.floor][np.hypot(gx - tr.pos[0], gy - tr.pos[1]) < SAME_PERSON_M] = 0.0
        for n, (f, x, y, yaw) in enumerate(env.frames[self.seen_frames:], start=self.seen_frames):
            air = n in env.air_frames
            key = self._view_key(f, x, y, yaw) + (("air",) if air else ())
            if key in self.used_views:
                continue
            self.used_views.add(key)
            ang = yaw + np.linspace(-HFOV / 2, HFOV / 2, 24)
            i, j, d, vis = self._rays(env, f, x, y, ang, CAM_R, air=air if air else None)
            ii, jj, dd = i[vis], j[vis], d[vis]
            # each cell once per frame, with its nearest distance
            key = ii * env.ny + jj
            order = np.argsort(dd)
            key, ii, jj, dd = key[order], ii[order], jj[order], dd[order]
            _, first = np.unique(key, return_index=True)
            pd = np.array([self.pd_mean(v) for v in dd[first]])
            self.belief[f][ii[first], jj[first]] *= (1.0 - pd)
        self.seen_frames = len(env.frames)

    def floor_mass(self, env, f):
        """Expected 'unchecked survivor area' on floor f: the belief over its seen indoor area, plus the part of
        the floor not seen yet (estimated as the larger floor's seen area: storeys share a footprint)."""
        a = env.indoor[f]
        area = max(env.indoor[0].sum(), env.indoor[1].sum(), 1)
        return float(self.belief[f][a].sum() + max(0, area - a.sum()))

    def fraction_left(self, env, f):
        return self.floor_mass(env, f) / max(env.indoor[0].sum(), env.indoor[1].sum(), 1)

    # ------------------------------------------------------------------------------------------ decide
    def act(self, env) -> bool:
        if self.belief is None:
            self._init(env)
        self._update(env)
        f = env.floor
        plan = env.distances()
        T = plan[0]
        reach = np.isfinite(T)

        # 1. verify an unconfirmed detection from a second viewpoint: the nearest one first (by travel time), so
        #    several open detections are checked in one sweep instead of crossing the building back and forth
        cand = np.argwhere(reach)
        cx, cy = env.cell_xy(cand[:, 0], cand[:, 1])
        options = []
        # test site (a yard round the building): a sighting outside the building's search area (the base's tent,
        # vehicle...) is not a survivor to verify; going back out for it turned the robot round in a doorway
        # (16/12, s3138) [A] survivors are inside
        area = env.search_area(f) if getattr(env, "site", None) else None
        for tr in env.tracks:
            vmax = self.verify_max
            if self.verify_strong and tr.hits >= self.verify_strong[0]:
                vmax = max(vmax, self.verify_strong[1])
            if tr.floor != f or tr.confirmed or self.verify_tries.get(id(tr), 0) >= vmax:
                continue
            if area is not None:
                ti, tj = env.cell_of(tr.pos[0], tr.pos[1])
                if not (env.in_grid(ti, tj) and area[ti, tj]):
                    continue
            r = np.hypot(cx - tr.pos[0], cy - tr.pos[1])
            seen_from = np.array(tr.views[-1])
            a_prev = math.atan2(seen_from[1] - tr.pos[1], seen_from[0] - tr.pos[0])
            a_new = np.arctan2(cy - tr.pos[1], cx - tr.pos[0])
            dang = np.abs((a_new - a_prev + np.pi) % (2 * np.pi) - np.pi)
            moved = np.hypot(cx - seen_from[0], cy - seen_from[1])
            ok = (r > 1.5) & (r < 3.5) & ((dang > 0.5) | (moved > 0.8))
            if not ok.any():
                self.verify_tries[id(tr)] = self.verify_tries.get(id(tr), 0) + 1    # no viewpoint: one try used
                continue
            tt = np.where(ok, T[reach], np.inf)
            k = int(np.argmin(tt))
            options.append((float(tt[k]) if self.verify_nearest else len(options), k, tr))
        if options:
            _, k, tr = min(options, key=lambda o: o[0])
            self.verify_tries[id(tr)] = self.verify_tries.get(id(tr), 0) + 1
            face = math.atan2(tr.pos[1] - cy[k], tr.pos[0] - cx[k])
            self.last = (f"VERIFY possible survivor at ({tr.pos[0]:.1f}, {tr.pos[1]:.1f}) "
                         f"from a new angle ({tr.hits} sighting{'s' if tr.hits > 1 else ''} so far)")
            env.goto(*cand[k], plan=plan, face=face, dwell=4)
            return True

        # 2. next best view
        best_u, best = 0.0, None
        cand = np.argwhere(reach)
        if len(cand):
            pick = self.rng.choice(len(cand), min(self.n_cand, len(cand)), replace=False)
            F = env.frontier() & reach
            fr = np.argwhere(F)
            if len(fr):
                fr = fr[self.rng.choice(len(fr), min(40, len(fr)), replace=False)]
            C = np.unique(np.concatenate([cand[pick], fr]), axis=0) if len(fr) else cand[pick]
            cx, cy = env.cell_xy(C[:, 0], C[:, 1])
            ang = np.linspace(-math.pi, math.pi, self.n_rays, endpoint=False)
            L = env.layer(f)
            air = L["air"][C[:, 0], C[:, 1]] if L is not None else None
            i, j, d, vis = self._rays(env, f, cx, cy, np.broadcast_to(ang, (len(C), self.n_rays)), max(CAM_R, 6.0),
                                      air=air)
            pdv = np.interp(d, [0, 2, 4, 6, 8], [self.pd_mean(1), self.pd_mean(1), self.pd_mean(3), self.pd_mean(5), self.pd_mean(7)])
            dom = env.indoor[f]
            gain_ray = (self.belief[f][i, j] * dom[i, j] * pdv * vis).sum(-1)              # [C, rays]
            # exploration value: floor not mapped yet under a seen ceiling (never the street outside)
            unk_ray = ((env.known[f][i, j] == UNKNOWN) & dom[i, j] & vis & (d < LIDAR_R)).sum(-1) * 1.0
            w = int(round(self.n_rays * HFOV / (2 * math.pi)))
            pad = np.concatenate([gain_ray, gain_ray[:, :w]], 1)
            cs = np.concatenate([np.zeros((len(C), 1)), pad.cumsum(1)], 1)
            window = cs[:, w:w + self.n_rays] - cs[:, :self.n_rays]                   # [C, start ray]
            h = window.argmax(1)
            g_single = window[np.arange(len(C)), h]
            g_spin = gain_ray.sum(1)
            # no expected gain from a viewpoint already used (see used_views)
            for k in range(len(C)):
                face_k = ang[(h[k] + w // 2) % self.n_rays]
                tag = ("air",) if air is not None and air[k] else ()
                if self._view_key(f, cx[k], cy[k], face_k) + tag in self.used_views:
                    g_single[k] = 0.0
                n_used = sum(self._view_key(f, cx[k], cy[k], a) + tag in self.used_views for a in ang[::self.n_rays // 12])
                g_spin[k] *= 1.0 - n_used / 12.0
            explore = self.explore_w * unk_ray.sum(1)
            t = T[C[:, 0], C[:, 1]] + self.stop_s
            dist = np.hypot(cx - env.x, cy - env.y)
            if self.turn_s > 0:
                # turning to set off costs time too (turn_s per half turn): no back-and-forth zig-zag
                hd = np.arctan2(cy - env.y, cx - env.x)
                dturn = np.abs((hd - env.yaw + np.pi) % (2 * np.pi) - np.pi)
                t = t + np.where(dist > RES * 1.5, dturn / np.pi * self.turn_s, 0.0)
            u_single = (g_single + explore) / t
            u_spin = (g_spin + explore) / (t + T_SPIN)
            if self.far_pow != 1.0:
                # far views lose more than their travel time: finish the part of the building it is in before
                # crossing it for a corner (no back-and-forth); unchanged for views ~FAR_REF s away
                f_far = (self.FAR_REF / t) ** (self.far_pow - 1.0)
                u_single, u_spin = u_single * f_far, u_spin * f_far
            if self.min_move > 0:
                # no short shuffles: a viewpoint closer than min_move is used only as a turn on the spot, unless
                # nothing farther is worth the time (then the short one is allowed, so the search never stops early)
                short = (dist < self.min_move) & (dist > RES * 1.5)
                ms, mp = np.where(short, 0.0, u_single), np.where(short, 0.0, u_spin)
                if max(ms.max(), mp.max()) >= self.min_rate:
                    u_single, u_spin = ms, mp
            k1, k2 = int(np.argmax(u_single)), int(np.argmax(u_spin))
            if u_spin[k2] > self.spin_bias * u_single[k1]:
                best_u, best = u_spin[k2], (C[k2], None, True)
            else:
                face = ang[(h[k1] + w // 2) % self.n_rays]
                best_u, best = u_single[k1], (C[k1], face, False)

        # 3. change floor (fly through a detected opening) if the other floor promises more per second
        if env.hole_known:
            other = 1 - f
            sub = np.argwhere(reach)
            # a floor with < done_fraction of its belief left counts as searched (the stop rule): no flight there
            if self.skip_searched and self.fraction_left(env, other) < self.done_fraction:
                sub = sub[:0]
            if len(sub):
                xs, ys = env.cell_xy(sub[:, 0], sub[:, 1])
                edge = np.min([edge_dist(o, xs, ys) for o in env.openings], 0)
                if edge.min() <= 1.0:
                    t_hole = T[tuple(sub[edge.argmin()])]
                    t_fly = t_hole + T_FLY + 60.0
                    u_fly = 0.5 * self.floor_mass(env, other) * self.pd_mean(3) / t_fly
                    if self.fly_far and self.far_pow != 1.0:
                        u_fly *= (self.FAR_REF / t_fly) ** (self.far_pow - 1.0)
                    # hysteresis: just after a flight, going straight back must be clearly better
                    last = max((e[1] for e in env.events if e[0] == "floor"), default=-1e9)
                    need = 2.0 if env.t - last < 90.0 else 1.0
                    # both floors visited and left once already (up and down): a third flight must be clearly better
                    # than searching on here (no up-down-up at the end of the search)
                    if sum(e[0] == "floor" for e in env.events) >= 2:
                        need = max(need, self.revisit)
                    if u_fly > best_u * need:
                        self.last = f"FLY to floor {other}: more survivors expected there per second"
                        if env.fly(other):
                            return True

        # 4. go, or stop when nothing is worth it (search complete)
        floors_left = [self.fraction_left(env, f)] + ([self.fraction_left(env, 1 - f)] if env.hole_known else [])
        # unexplored indoor space left (frontier under a seen ceiling): the search area may still grow
        open_front = (env.frontier() & reach & env.search_area()).any()
        if best is None or best_u < self.min_rate or (max(floors_left) < self.done_fraction and not open_front):
            self.last = "SEARCH COMPLETE: nothing left worth the time"
            return False
        (i, j), face, spin = best
        gx, gy = env.cell_xy(i, j)
        self.last = (f"best next view: go to ({gx:.1f}, {gy:.1f}) and "
                     + ("do a 360 scan" if spin else "look where a survivor is most likely"))
        x0, y0, t0 = env.x, env.y, env.t
        env.goto(i, j, plan=plan, spin=spin, face=face)
        if math.hypot(env.x - x0, env.y - y0) < 0.05 and not spin:
            env.t += 1.0          # turned on the spot (and avoids a stuck loop)
            env.sense(spin=False)
        return env.t > t0
