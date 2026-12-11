"""Voxel map -> multi-level 2.5-D surface map -> traversability heatmaps.

A collapsed building has several floors, so a single elevation map (one
height per x-y cell, as in ETH's elevation_mapping) cannot represent it.  We
use a Multi-Level Surface map (Triebel, Pfaff & Burgard, IROS 2006): one 2.5-D
layer per floor k, with the floor's nominal height  base_k = k * 3.0 m  coming
from barometric floor counting (sim: "LIDAR: FLAT FLOOR · LAND ... barometer +3 m").

Per level and per x-y cell (5 cm) we extract, scanning each voxel column upward:

  elevation  -- top of the highest occupied run that *starts* within
                [base_k - 0.30, base_k + 0.15]: the floor, or anything standing
                on it and observed as one contiguous run (blocks, a step)
  ceiling    -- first occupied voxel above the ground run.  If that voxel was
                hit by an upward beam it is a ceiling / beam underside;
                otherwise it is a slice of a wall seen side-on (TOP LiDAR) and
                the cell is treated as blocked
  clearance  -- ceiling - elevation

then the heatmap layers (all computed with NaN for "never observed"):

  step       -- max - min elevation inside the robot footprint      [m]
  slope      -- gradient of the elevation, degrees
  roughness  -- std-dev of elevation inside a 25 cm window           [m]
  traversability (Wermelinger et al., ICRA 2016; ETH traversability_estimation):
                t = 1 - (w_s s/s_crit + w_h h/h_crit + w_r r/r_crit), t = 0 if
                any term exceeds its critical value
  ok_drive / ok_crouch / ok_crawl -- the sim's thresholds, applied over the footprint:
                step <= 5 cm and clearance >= 0.535+0.03   (DRIVE)
                step <= 5 cm and clearance >= 0.443+0.03   (CROUCH)
                step <= 12 cm and clearance >= 0.535+0.03  (CRAWL)
  air_ok     -- no occupied voxel 0.35-1.05 m above the surface over the
                flight footprint (FLY at cruise height)
  open_up    -- the whole column from this floor to the next one is free over
                the flight footprint and was actually seen through (FLY UP)
  mode_map   -- cheapest feasible mode per cell: drive < crouch < crawl < fly-only
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy import ndimage

MODE_UNKNOWN, MODE_DRIVE, MODE_CROUCH, MODE_CRAWL, MODE_FLY, MODE_BLOCKED = range(6)
MODE_NAMES = {MODE_UNKNOWN: "unknown", MODE_DRIVE: "drive", MODE_CROUCH: "crouch",
              MODE_CRAWL: "crawl", MODE_FLY: "fly only", MODE_BLOCKED: "blocked"}


@dataclass
class LevelLayers:
    level: int
    base: float
    origin: np.ndarray          # (x0, y0) of cell [0, 0] corner
    res: float
    elevation: np.ndarray
    clearance: np.ndarray
    wall_above: np.ndarray
    side_obstacle: np.ndarray   # occupied in the body band but no ground observed
    step: np.ndarray = None
    slope: np.ndarray = None
    roughness: np.ndarray = None
    traversability: np.ndarray = None
    ok: dict = field(default_factory=dict)      # mode -> bool grid
    air_ok: np.ndarray = None
    open_up: np.ndarray = None
    mode_map: np.ndarray = None
    observed: np.ndarray = None
    elevation_filtered: np.ndarray = None
    elevation_raw: np.ndarray = None
    inpainted: np.ndarray = None
    ground_known: np.ndarray = None

    def xy_to_ij(self, x, y):
        return int((x - self.origin[0]) / self.res), int((y - self.origin[1]) / self.res)

    def ij_to_xy(self, i, j):
        return self.origin[0] + (i + 0.5) * self.res, self.origin[1] + (j + 0.5) * self.res

    @property
    def extent(self):  # for imshow with origin="lower" after transposing
        nx, ny = self.elevation.shape
        return [self.origin[0], self.origin[0] + nx * self.res, self.origin[1], self.origin[1] + ny * self.res]


def _disk(radius_cells):
    r = int(np.ceil(radius_cells))
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    return (xx ** 2 + yy ** 2) <= radius_cells ** 2 + 1e-9


def _nanmax_filter(a, fp):
    b = ndimage.maximum_filter(np.nan_to_num(a, nan=-np.inf), footprint=fp)
    return np.where(np.isinf(b), np.nan, b)


def _nanmin_filter(a, fp):
    b = ndimage.minimum_filter(np.nan_to_num(a, nan=np.inf), footprint=fp)
    return np.where(np.isinf(b), np.nan, b)


def _nanmedian3(a, keep_nan=True):
    p = np.pad(a, 1, constant_values=np.nan)
    win = np.lib.stride_tricks.sliding_window_view(p, (3, 3)).reshape(a.shape + (9,))
    with np.errstate(all="ignore"):
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)
            m = np.nanmedian(win, axis=-1)
    return np.where(np.isnan(a), np.nan, m) if keep_nan else m


def _nanstd_filter(a, size):
    m = ~np.isnan(a)
    v = np.where(m, a, 0.0)
    n = ndimage.uniform_filter(m.astype(float), size)
    s1 = ndimage.uniform_filter(v, size)
    s2 = ndimage.uniform_filter(v * v, size)
    with np.errstate(invalid="ignore", divide="ignore"):
        mean = s1 / n
        var = s2 / n - mean ** 2
    out = np.sqrt(np.clip(var, 0, None))
    out[(n * size * size) < 3] = np.nan
    out[~m] = np.nan
    return out


def extract_level(vm, level: int, floor_height: float) -> LevelLayers:
    occ = vm.occupied()
    free = vm.free()
    # An overhang is usually seen from below only along the FRONT LiDAR's
    # line, while the TOP LiDAR sees its vertical face side-on.  Spreading the
    # "seen from below" evidence +-10 cm horizontally and one voxel up joins the
    # face to its underside, so a beam is a beam (crouch under it) and not a wall.
    below = ndimage.binary_dilation(vm.seen_from_below() & occ, structure=np.ones((5, 5, 3), bool)) & occ
    zmean = vm.mean_hit_z()
    vs, z0 = vm.vs, vm.lo[2]
    nx, ny, nz = vm.shape
    base = level * floor_height

    def zi(z):
        return int(np.clip(np.floor((z - z0) / vs), 0, nz - 1))

    b0, b1 = zi(base - 0.30), zi(base + 0.15)
    top = zi(base + floor_height + 0.5)

    ground_top = np.full((nx, ny), -1)
    cand = np.zeros((nx, ny), bool)
    ceil_idx = np.full((nx, ny), -1)
    prev = occ[:, :, b0 - 1] if b0 > 0 else np.zeros((nx, ny), bool)
    for z in range(b0, top + 1):
        o = occ[:, :, z]
        start = o & ~prev
        if z <= b1:
            new_run = start
            ground_top[new_run] = z
            ceil_idx[new_run] = -1          # a higher ground run resets the ceiling search
            cand = (cand & o) | new_run
            ground_top[cand & o] = z
        else:
            cont = cand & o
            ground_top[cont] = z
            cand = cont
            first_above = start & (ground_top >= 0) & (ceil_idx < 0) & ~cand
            ceil_idx[first_above] = z
        prev = o

    has_ground = ground_top >= 0
    ii, jj = np.nonzero(has_ground)
    elev = np.full((nx, ny), np.nan)
    zt = ground_top[ii, jj]
    zm = zmean[ii, jj, zt]
    elev[ii, jj] = np.where(np.isnan(zm), z0 + (zt + 1) * vs, zm)

    clear = np.full((nx, ny), np.inf)
    wall = np.zeros((nx, ny), bool)
    ci, cj = np.nonzero(ceil_idx >= 0)
    cz = ceil_idx[ci, cj]
    czm = zmean[ci, cj, cz]
    ceil_z = np.where(np.isnan(czm), z0 + cz * vs, czm)
    clear[ci, cj] = ceil_z - elev[ci, cj]
    # free space observed between the ground and that voxel means it is an
    # overhang (we have seen under it), whatever direction it was hit from
    cum_free = np.cumsum(free, axis=2, dtype=np.int32)
    gt = ground_top[ci, cj]
    seen_under = (cum_free[ci, cj, np.maximum(cz - 1, 0)] - cum_free[ci, cj, gt]) > 0
    wall[ci, cj] = ~below[ci, cj, cz] & ~seen_under
    clear[~has_ground] = np.nan

    # occupied voxels in the body band of cells where no ground was observed and
    # with no observed free space beneath them: walls, columns, piles
    z_lo, z_hi = zi(base + 0.10), zi(base + 0.60)
    free_beneath = (cum_free[:, :, z_lo:z_hi + 1] - cum_free[:, :, [max(z_lo - 3, 0)]]) > 0
    band = occ[:, :, z_lo:z_hi + 1] & ~free_beneath & ~below[:, :, z_lo:z_hi + 1]
    side = band.any(2) & ~has_ground

    # observed: ground seen, or the cell's body band has observed free space
    seen_free = free[:, :, zi(base + 0.10):zi(base + 0.60) + 1].any(2)
    observed = has_ground | side | seen_free

    return LevelLayers(level, base, vm.lo[:2].copy(), vs, elev, clear, wall, side, observed=observed)


def compute_layers(L: LevelLayers, vm, cfg) -> LevelLayers:
    r, d, m, tcfg = cfg.robot, cfg.decision, cfg.mapping, cfg.traversability
    res = L.res
    fp = _disk(0.5 * r.ground_wid / res)        # wheel track half-width, orientation-agnostic
    win = max(3, int(round(m.roughness_window / res)) | 1)

    # Inpainting (as elevation_mapping_cupy's inpainting layer): each nod angle
    # lays one full-width line of floor hits, 0.2-0.9 m apart, so cells between
    # lines stay empty.  Fill holes up to `inpaint_radius` from observed ground
    # with the median of observed neighbours; clearance takes the neighbours'
    # minimum (conservative).  Inpainted cells are flagged in L.inpainted.
    raw = L.elevation.copy()
    elev_f, clear_f = raw.copy(), L.clearance.copy()
    clear_f[L.wall_above & (L.clearance < 1.0)] = 0.0
    for _ in range(int(round(getattr(m, "inpaint_radius", 0.15) / res))):
        hole = np.isnan(elev_f) & ~L.side_obstacle
        cand = _nanmedian3(np.where(np.isnan(elev_f), np.nan, elev_f), keep_nan=False)
        fill = hole & ~np.isnan(cand)
        cmin = _nanmin_filter(clear_f, np.ones((3, 3), bool))
        elev_f[fill] = cand[fill]
        clear_f[fill] = cmin[fill]
    L.inpainted = np.isnan(raw) & ~np.isnan(elev_f)
    L.elevation_raw = raw
    L.elevation = elev_f
    L.clearance = clear_f
    L.ground_known = ~np.isnan(elev_f) | L.side_obstacle

    # 3x3 NaN-median removes single-cell LiDAR noise (+-1 cm) before the step
    # test; otherwise max-min over the footprint is biased upward by ~2 sigma
    elev = _nanmedian3(L.elevation)
    L.elevation_filtered = elev
    L.step = _nanmax_filter(elev, fp) - _nanmin_filter(elev, fp)
    filled = np.where(np.isnan(elev), np.nanmedian(elev) if np.isfinite(elev).any() else 0.0, elev)
    gx, gy = np.gradient(ndimage.uniform_filter(filled, 3), res)
    L.slope = np.degrees(np.arctan(np.hypot(gx, gy)))
    L.slope[np.isnan(elev)] = np.nan
    L.roughness = _nanstd_filter(elev, win)

    s = L.slope / tcfg.slope_crit_deg
    h = L.step / tcfg.step_crit
    rr = np.nan_to_num(L.roughness, nan=0.0) / tcfg.roughness_crit
    w = tcfg.weights
    t = 1 - (w.slope * s + w.step * h + w.roughness * rr)
    t[(s > 1) | (h > 1) | (rr > 1)] = 0.0
    L.traversability = np.clip(t, 0, 1)

    has = ~np.isnan(elev)
    # Overhead limits apply to the tallest part -- chassis + TOP LiDAR, ~0.3 m wide
    # -- not to the wheel track (the arms sit below the body), and use the
    # median-filtered clearance so +-1 cm range noise does not fail a 7 mm margin.
    body_fp = _disk(r.body_half_width / res)
    clear_fp = _nanmin_filter(_nanmedian3(L.clearance), body_fp)
    blocked_fp = ndimage.maximum_filter(L.side_obstacle.astype(np.uint8), footprint=fp).astype(bool)
    slope_ok = np.nan_to_num(L.slope, nan=90) <= tcfg.slope_crit_deg
    base_ok = has & ~blocked_fp
    step = np.nan_to_num(L.step, nan=np.inf)
    clr = np.nan_to_num(clear_fp, nan=np.inf)
    L.ok = {
        "drive": base_ok & slope_ok & (step <= d.step_max) & (clr >= r.height_drive + d.height_margin),
        "crouch": base_ok & slope_ok & (step <= d.step_max) & (clr >= r.height_crouch + d.height_margin),
        # crawling exists to step over edges, so the slope test does not apply
        "crawl": base_ok & (step <= d.crawl_max) & (clr >= r.height_crawl + d.height_margin),
    }

    # --- airspace for flight on this level, and vertical openings to the next level
    occ = vm.occupied()
    free = vm.free()
    vs, z0, nz = vm.vs, vm.lo[2], vm.shape[2]

    def zi(z):
        return int(np.clip(np.floor((z - z0) / vs), 0, nz - 1))

    fly_fp = np.ones((int(round((r.footprint_len + 2 * d.open_margin) / res)) | 1,
                      int(round((r.footprint_wid + 2 * d.open_margin_lateral) / res)) | 1), bool)
    cruise = cfg.planning.cruise_clearance
    lo, hi = zi(L.base + 0.35), zi(L.base + cruise + 0.35)
    air_col = occ[:, :, lo:hi + 1].any(2)
    air_free_seen = free[:, :, lo:hi + 1].any(2)
    L.air_ok = ~ndimage.maximum_filter(air_col.astype(np.uint8), footprint=fly_fp).astype(bool) & air_free_seen

    nxt = L.base + cfg.building.floor_height
    col = occ[:, :, zi(L.base + 0.6):zi(nxt + cruise + 0.35) + 1].any(2)
    slab_seen_through = free[:, :, zi(nxt - 0.20):zi(nxt + 0.05) + 1].all(2)
    # an opening is a hole IN a ceiling: slab must be observed within 1 m on at
    # least 3 of the 4 sides (+x, -x, +y, -y); open sky next to a facade is not
    slab = occ[:, :, zi(nxt - 0.25):zi(nxt + 0.10) + 1].any(2)
    n = int(round(1.0 / res))
    sides = np.zeros(slab.shape, np.uint8)
    for axis in (0, 1):
        for sign in (1, -1):
            seen = np.zeros_like(slab)
            for k in range(1, n + 1):
                seen |= np.roll(slab, -sign * k, axis=axis)
            sides += seen
    L.open_up = (~ndimage.maximum_filter(col.astype(np.uint8), footprint=fly_fp).astype(bool)
                 & slab_seen_through & (sides >= 3))

    mm = np.full(elev.shape, MODE_UNKNOWN, np.uint8)
    mm[L.ground_known] = MODE_BLOCKED
    mm[L.air_ok & L.ground_known] = MODE_FLY
    mm[L.ok["crawl"]] = MODE_CRAWL
    mm[L.ok["crouch"]] = MODE_CROUCH
    mm[L.ok["drive"]] = MODE_DRIVE
    L.mode_map = mm
    return L


class MultiLevelMap:
    def __init__(self, vm, cfg, levels=(0, 1)):
        self.levels = [compute_layers(extract_level(vm, k, cfg.building.floor_height), vm, cfg) for k in levels]

    def __getitem__(self, k):
        return self.levels[k]

    def summary(self):
        out = {}
        for L in self.levels:
            n = L.mode_map.size
            out[f"level_{L.level}"] = {MODE_NAMES[c]: round(float((L.mode_map == c).sum()) / n, 4) for c in MODE_NAMES}
            out[f"level_{L.level}"]["opening_cells"] = int(L.open_up.sum())
        return out
