"""The real robot's v3.1 mode rules on every map cell near the robot, from both Airy clouds (live in Gazebo only).

live_transitions.py applies the v3.1 decision tree (transitions.classify) to the ground ALONG the planned path, for
the real robot's own mode switches. This module applies the same column analysis to each 10 cm cell within COL_R of
the robot at every scan, and keeps votes, so the AI's PLANNER knows beforehand where the real robot can go, where it
must crouch and where it can fly over (decision 12/12/2026 stands: the Gazebo robot, its networks and TravNet are
unchanged; this layer only adds to the map what the real robot's rules say):

    per cell, the returns above the floor are stacked exactly as in live_transitions.TransitionMonitor (a solid less
    than UNDER above the stack is part of it; the stack is bridged across the blind band between the two domes;
    the obstacle height is the highest return with a second within 3 cm), then transitions.classify:

    DRIVE    nothing above the 5 cm wheel step under 0.565 m
    CROUCH   overhang 0.473-0.565 m over the floor (the real robot crouches under it)
    CRAWL    5-12 cm rubble (+2 cm sensor noise band, as live)
    FLY      an obstacle with >= 0.8 m free above it (v3.1 FLY OVER), taller than the Gazebo robot's 16 cm step
    FLY_LO   the same, 12-16 cm: the Gazebo robot drives it (TravNet free), the real robot flies it (as in s1137)
    NOGO     v3.1 BLOCKED: an obstacle > 12 cm with < 0.8 m above it (rubble under a beam), or an overhang lower
             than the crouch (0.473 m). TravNet (labels for the larger Gazebo robot) may call these free / crouch
    WALL     a run of returns from the blind band past 1.0 m (WALL_H), or any return 1.0-2.0 m up in the cell

A cell has a class when >= 2 scans and >= 30 % of the scans that measured it agree [A]. A cell whose floor was
never seen and whose lowest return is above the bottom dome (an overhang, or the far side of something) gets no
vote. Fly cells near a possible survivor (any detection track, 1.0 m) are never flown over [A].
"""

from __future__ import annotations

import numpy as np
from scipy import ndimage

from common import SLAB
from geometry import BLOCKED as BLOCKED_, CROUCH as CROUCH_, DROP as DROP_, FREE as FREE_
from live_transitions import CRAWL_BAND, FLOOR_TOL, MIN_PTS, WALL_GAP
from search_env import RES
from transitions import CRAWL_MAX, FLY_OVER_CLEAR, H_CROUCH, H_DRIVE, MARGIN, STEP, UNDER, WALL_H

DRIVE, CROUCH, CRAWL, FLY, FLY_LO, NOGO, WALL = range(7)
NAMES = ["DRIVE", "CROUCH", "CRAWL", "FLY", "FLY_LO", "NOGO", "WALL"]
UNK = -1
COL_R = 3.5            # [A] m: cells analysed per scan (dense enough: the rubble map uses 4 m)
STEP_GZ = 0.16         # m: the Gazebo robot's step (geometry.STEP_MAX): lower obstacles are TravNet "free"
VOTE_MIN, VOTE_FRAC = 2, 0.3
TALL_BAND = (WALL_H, 2.0)     # m: returns here mark a cell as part of something tall (never flown over)
FLY_EXT_R = 0.35       # [A] m: blocked cells this close to measured fly cells belong to the same obstacle (its top
                       # and far side are not seen from the ground: blind band)
AIR_R = 0.30           # [A] m: within this of a fly cell the robot is in the air (its body would touch the obstacle)
LAND_R = 0.60          # [A] m: once up, it lands only this far past the obstacle (the real robot needs ~0.7 m from it
                       # to transform; 16/12: landing 0.1-0.2 m past the ridge left it no room)
TRACK_R = 1.0          # [A] m: never fly over a possible survivor


def classify_cells(P, floor_z, s_lo, s_hi, floor_known, x0, y0, nx, ny, res):
    """One scan. P: world points (N, 3) of both Airy clouds; s_lo / s_hi: heights of the lower / upper dome above
    this floor (the blind band between them is bridged as live). floor_known: (nx, ny) cells whose floor was seen
    before. Returns (i, j, cls, h, gap) for every cell with returns, and the cells whose floor is seen now."""
    hz = P[:, 2] - floor_z
    i = np.floor((P[:, 0] - x0) / res).astype(int)
    j = np.floor((P[:, 1] - y0) / res).astype(int)
    ok = (i >= 0) & (i < nx) & (j >= 0) & (j < ny) & (hz > -0.1) & (hz < 3.5)
    fl = ok & (hz <= FLOOR_TOL)
    floor_now = np.zeros((nx, ny), bool)
    floor_now[i[fl], j[fl]] = True
    ob = ok & (hz > FLOOR_TOL)
    cid = i[ob] * ny + j[ob]
    z = hz[ob]
    out_f = np.nonzero(floor_now)
    if not len(z):                                   # floor only: plain driving
        return out_f[0], out_f[1], np.full(len(out_f[0]), DRIVE), np.zeros(len(out_f[0])), \
            np.full(len(out_f[0]), np.inf), floor_now
    o = np.lexsort((z, cid))
    cid, z = cid[o], z[o]
    start = np.r_[True, cid[1:] != cid[:-1]]
    gid = np.cumsum(start) - 1
    gs = np.nonzero(start)[0]
    G = len(gs)
    gi, gj = cid[gs] // ny, cid[gs] % ny
    floor = floor_now[gi, gj] | floor_known[gi, gj]
    same_prev = np.r_[False, ~start[1:]]
    same_next = np.r_[~start[1:], False]
    dz = np.diff(z)
    dz_prev = np.r_[np.inf, dz]
    dz_next = np.r_[dz, np.inf]

    # walk up the stack from the floor (floor hidden: the lowest return stands on it)
    prev = np.r_[0.0, z[:-1]]
    prev_top = np.where(start, np.where(floor[gid], 0.0, z), prev)
    cont = (z <= prev_top + UNDER) | ((prev_top >= s_lo - 0.06) & (z <= s_hi + UNDER))
    brk = ~cont
    cs = np.cumsum(brk)
    cb = cs - (cs[gs] - brk[gs])[gid]
    stack = cb == 0
    above = np.full(G, np.inf)
    fb = brk & (cb == 1)
    np.minimum.at(above, gid[fb], z[fb])
    st_prev = np.r_[False, stack[:-1]]
    st_next = np.r_[stack[1:], False]
    pair = stack & ((same_next & st_next & (dz_next <= 0.03)) | (same_prev & st_prev & (dz_prev <= 0.03)))
    pair |= stack & start & ~floor[gid]              # live: the hidden-floor first return is counted twice
    nst = np.bincount(gid, weights=stack.astype(float), minlength=G) + (~floor)
    h = np.zeros(G)
    np.maximum.at(h, gid[pair], z[pair])
    h = np.where(nst >= MIN_PTS, h, 0.0)
    adj = above < s_hi + 0.06                        # first seen at the band's top: may start lower, unseen
    above = np.where(adj, np.minimum(above, np.maximum(s_lo, h + 0.01)), above)

    # a wall: returns from the blind band up past WALL_H with no big gap (as live), or anything 1-2 m up
    run = z >= s_lo - 0.06
    rf = np.full(G, np.inf)
    np.minimum.at(rf, gid[run], z[run])
    rbrk = run & same_prev & np.r_[False, run[:-1]] & (dz_prev > WALL_GAP)
    rc = np.cumsum(rbrk)
    rcb = rc - (rc[gs] - rbrk[gs])[gid]
    top_run = np.full(G, -np.inf)
    sel = run & (rcb == 0)
    np.maximum.at(top_run, gid[sel], z[sel])
    tall = np.zeros(G, bool)
    tb = (z > TALL_BAND[0]) & (z < TALL_BAND[1])
    tall[gid[tb]] = True
    # floor hidden and the lowest return above the bottom dome: an overhang, or the far side of something (behind
    # a low obstacle only the ceiling is seen: that is no 3 m obstacle; 16/12, s3138)
    unseen = ~floor & (z[gs] > s_lo + 0.06)
    wall = ((rf <= s_hi + 0.15) & (top_run > WALL_H)) | ((h > WALL_H) & ~unseen) | tall

    gap, clear = above, above - h
    cls = np.full(G, UNK)
    small = h <= STEP
    cls[small & (gap >= H_DRIVE + MARGIN)] = DRIVE
    cls[small & (gap < H_DRIVE + MARGIN) & (gap >= H_CROUCH + MARGIN)] = CROUCH
    cls[small & (gap < H_CROUCH + MARGIN)] = NOGO
    cls[(h > STEP) & (h <= CRAWL_MAX)] = CRAWL
    big = h > CRAWL_MAX
    cls[big & (clear >= FLY_OVER_CLEAR)] = FLY
    cls[big & (clear < FLY_OVER_CLEAR)] = NOGO
    cls[(cls == FLY) & (h <= CRAWL_MAX + CRAWL_BAND)] = CRAWL
    cls[(cls == FLY) & (h <= STEP_GZ)] = FLY_LO
    cls[wall] = WALL
    cls[unseen & ~wall] = UNK                        # not measured
    # cells with floor returns only: plain driving
    only_f = floor_now.copy()
    only_f[gi, gj] = False
    fi, fj = np.nonzero(only_f)
    return (np.r_[gi, fi], np.r_[gj, fj], np.r_[cls, np.full(len(fi), DRIVE)], np.r_[h, np.zeros(len(fi))],
            np.r_[gap, np.full(len(fi), np.inf)], floor_now)


class ModeLayer:
    """Votes per cell and floor; masks for the planner."""

    def __init__(self, shape):
        self.n = np.zeros(shape, np.int16)                    # scans that measured the cell
        self.v = np.zeros((len(NAMES),) + tuple(shape), np.int16)
        self.floor = np.zeros(shape, bool)                    # floor seen at least once
        self.tall = np.zeros(shape, bool)                     # a return 1-2 m up seen in it (any range)
        self.ver = 0                                          # bumps on every update (planner cache key)
        self.last = None                                      # this scan's (floor, i, j, cls, floor first seen)

    def update(self, env, f, P, s_lo, s_hi, sensor_xy):
        """P: both clouds in the world frame; s_lo / s_hi: dome heights above the floor; sensor_xy: robot (x, y)."""
        zf = f * SLAB
        hz = P[:, 2] - zf
        tb = (hz > TALL_BAND[0]) & (hz < TALL_BAND[1])
        ti = ((P[tb, 0] - env.x0) / RES).astype(int)
        tj = ((P[tb, 1] - env.y0) / RES).astype(int)
        k = env.in_grid(ti, tj)
        self.tall[f][ti[k], tj[k]] = True
        r = np.hypot(P[:, 0] - sensor_xy[0], P[:, 1] - sensor_xy[1])
        i, j, cls, h, gap, floor_now = classify_cells(P[r < COL_R], zf, s_lo, s_hi, self.floor[f], env.x0, env.y0,
                                                      env.nx, env.ny, RES)
        first = floor_now & ~self.floor[f]                    # floor seen for the first time (e.g. from the air)
        self.floor[f] |= floor_now
        good = cls >= 0
        self.n[f][i[good], j[good]] += 1
        for c in range(len(NAMES)):
            s = good & (cls == c)
            self.v[c, f][i[s], j[s]] += 1
        self.last = (f, i, j, cls, first)
        self.ver += 1

    def mask(self, f, c):
        v, n = self.v[c, f], self.n[f]
        return (v >= VOTE_MIN) & (v >= VOTE_FRAC * n)

    def planner(self, env, f):
        """{fly, nogo, air, land} boolean maps for floor f (see the module notes): air = where the robot is in the
        air over a low obstacle, land = where, once up, it stays up (it lands past this)."""
        known = env.known[f]
        wall = self.mask(f, WALL) | self.tall[f]
        core = self.mask(f, FLY) & ~wall
        tracks = [t.pos for t in env.tracks if t.floor == f]
        if tracks:
            gx, gy = env.cell_xy(np.arange(env.nx)[:, None], np.arange(env.ny)[None, :])
            for p in tracks:
                core &= np.hypot(gx - p[0], gy - p[1]) >= TRACK_R
        fly = core.copy()
        if core.any():
            n = int(round(FLY_EXT_R / RES))
            di, dj = np.mgrid[-n:n + 1, -n:n + 1]
            near = ndimage.binary_dilation(core, di ** 2 + dj ** 2 <= n * n)
            fly |= near & (known == BLOCKED_) & ~wall & ~self.mask(f, NOGO)
            fly &= known != DROP_
        nogo = self.mask(f, NOGO) & ~fly & ~env.driven[f] & (known != BLOCKED_)
        air = np.zeros_like(fly)
        land = np.zeros_like(fly)
        if fly.any():
            n = int(round(AIR_R / RES))
            di, dj = np.mgrid[-n:n + 1, -n:n + 1]
            air = ndimage.binary_dilation(fly, di ** 2 + dj ** 2 <= n * n)
            n = int(round(LAND_R / RES))
            di, dj = np.mgrid[-n:n + 1, -n:n + 1]
            land = ndimage.binary_dilation(fly, di ** 2 + dj ** 2 <= n * n) & ~nogo & (known != BLOCKED_)
        return {"fly": fly, "nogo": nogo, "air": air, "land": land}


TO_MAP = {DRIVE: FREE_, CRAWL: FREE_, FLY_LO: FREE_, CROUCH: CROUCH_, FLY: BLOCKED_, NOGO: BLOCKED_, WALL: BLOCKED_}
