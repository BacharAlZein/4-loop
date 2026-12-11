"""From two 2-D LiDARs to a 3-D map.

A 2-D LiDAR measures one plane.  The 3-D environment is recovered by moving
that plane through space and stacking the scans with the robot's pose (the
`laser_assembler` / "push-broom" principle).  The morphobot sweeps its two
planes in five ways, none of which needs extra hardware:

  1. push-broom   -- FRONT (vertical) plane swept forward by driving
  2. body nod     -- TOP plane tilted 0..10 deg by the hip-pitch servos while
                     driving, so it cuts the floor 3-10 m ahead across the full width
  3. yaw spin     -- in-place 360 deg turn (skid steer, or yaw in hover): the
                     vertical FRONT plane becomes a full 3-D rotating scanner
  4. altitude     -- climbing / descending in UAV mode sweeps the horizontal
                     TOP plane through every height (a vertical stack of slices)
  5. body poses   -- crouch / crawl / wheelie change sensor height and pitch

Each beam endpoint p_map = T_map_base(t) . T_base_sensor . [r cos a, r sin a, 0]^T
is inserted into a log-odds occupancy grid (OctoMap-style, Hornung et al. 2013):

    L(v) <- clamp(L(v) + l_hit)        voxel containing an endpoint
    L(v) <- clamp(L(v) + l_miss)       voxels the beam passed through

A voxel is occupied if L > l_occ, free if L < l_free, otherwise unknown.
Each voxel also accumulates the mean z of its hits so surface heights are
not quantised to the 5 cm voxel size.
"""

from __future__ import annotations

import numpy as np

from morphobot.geometry import transform_points


def scan_to_map_points(scan, T_map_sensor):
    """Return (origin(3,), hit_points(K,3), noreturn_dirs(J,3)) in the map frame."""
    ok = np.isfinite(scan.ranges)
    r = scan.ranges[ok]
    a = scan.angles[ok]
    pts_s = np.stack([r * np.cos(a), r * np.sin(a), np.zeros_like(r)], 1)
    hits = transform_points(T_map_sensor, pts_s)
    an = scan.angles[~ok]
    dirs = np.stack([np.cos(an), np.sin(an), np.zeros_like(an)], 1) @ T_map_sensor[:3, :3].T
    return T_map_sensor[:3, 3].copy(), hits, dirs


class VoxelMap:
    def __init__(self, mcfg):
        self.vs = float(mcfg.voxel_size)
        self.lo = np.array(mcfg.bounds_min, float)
        self.hi = np.array(mcfg.bounds_max, float)
        self.shape = tuple(np.ceil((self.hi - self.lo) / self.vs).astype(int))
        n = int(np.prod(self.shape))
        self.L = np.zeros(n, np.float32)
        self.zsum = np.zeros(n, np.float32)
        self.zcnt = np.zeros(n, np.uint32)
        # hits produced by an upward-pointing beam: the surface was seen from
        # below, i.e. it is a ceiling / beam underside, not a wall slice
        self.up_cnt = np.zeros(n, np.uint32)
        self.l_hit, self.l_miss = mcfg.log_odds_hit, mcfg.log_odds_miss
        self.l_min, self.l_max = mcfg.log_odds_min, mcfg.log_odds_max
        self.l_occ, self.l_free = mcfg.occupied_threshold, mcfg.free_threshold
        self.step = mcfg.free_space_step
        self.free_max = mcfg.free_space_max_range
        self.max_hit_range = getattr(mcfg, "max_hit_range", 6.0)
        self.n_scans = 0
        self.n_points = 0
        self.cloud: list[np.ndarray] = []      # raw assembled cloud (for export / plots)

    # --------------------------------------------------------------- indexing
    def index(self, pts):
        ijk = np.floor((pts - self.lo) / self.vs).astype(np.int64)
        ok = np.all((ijk >= 0) & (ijk < self.shape), 1)
        flat = np.ravel_multi_index(ijk[ok].T, self.shape)
        return flat, ok

    def centers(self, flat):
        ijk = np.stack(np.unravel_index(flat, self.shape), 1)
        return self.lo + (ijk + 0.5) * self.vs

    # --------------------------------------------------------------- insertion
    def insert(self, origin, hits, noreturn_dirs=None, noreturn_range=2.0, keep_cloud=True):
        self.n_scans += 1
        # Height error grows with range (0.2 deg attitude error = 3.5 cm at 10 m),
        # enough to fake a 5 cm step, so only near returns enter the map; far
        # surfaces are mapped later from closer.  (ICP still uses the full range.)
        if len(hits):
            near = np.linalg.norm(hits - origin, axis=1) <= self.max_hit_range
            far = hits[~near]
            hits = hits[near]
            if len(far):   # far returns still prove the space in front of them is free
                d = (far - origin) / np.linalg.norm(far - origin, axis=1, keepdims=True)
                noreturn_dirs = d if noreturn_dirs is None or not len(noreturn_dirs) else np.vstack([noreturn_dirs, d])
                noreturn_range = max(noreturn_range, self.max_hit_range)
        if keep_cloud and len(hits):
            self.cloud.append(hits.astype(np.float32))
        self.n_points += len(hits)

        # free space: sample each beam from the origin up to one voxel short of its endpoint
        segs = [hits - origin]
        if noreturn_dirs is not None and len(noreturn_dirs):
            segs.append(noreturn_dirs * noreturn_range)
        vec = np.concatenate(segs) if segs else np.zeros((0, 3))
        if len(vec):
            length = np.linalg.norm(vec, axis=1)
            stop = np.minimum(length - self.vs, self.free_max)
            n_s = np.maximum(0, np.floor(stop / self.step)).astype(int)
            if n_s.sum():
                ray_id = np.repeat(np.arange(len(vec)), n_s)
                s = (np.arange(n_s.sum()) - np.repeat(np.cumsum(n_s) - n_s, n_s)) * self.step
                pts = origin + vec[ray_id] / length[ray_id, None] * s[:, None]
                free_idx, _ = self.index(pts)
                free_idx = np.unique(free_idx)
            else:
                free_idx = np.zeros(0, np.int64)
        else:
            free_idx = np.zeros(0, np.int64)

        hit_idx, ok = self.index(hits)
        if len(free_idx):
            free_idx = np.setdiff1d(free_idx, hit_idx, assume_unique=False)
            self.L[free_idx] = np.maximum(self.L[free_idx] + self.l_miss, self.l_min)
        if len(hit_idx):
            uniq, inv = np.unique(hit_idx, return_inverse=True)
            self.L[uniq] = np.minimum(self.L[uniq] + self.l_hit, self.l_max)
            np.add.at(self.zsum, hit_idx, hits[ok, 2].astype(np.float32))
            np.add.at(self.zcnt, hit_idx, 1)
            beam = hits[ok] - origin
            up = beam[:, 2] / np.maximum(np.linalg.norm(beam, axis=1), 1e-9) > 0.3
            if up.any():
                np.add.at(self.up_cnt, hit_idx[up], 1)

    def insert_scan(self, scan, T_map_sensor, **kw):
        o, h, d = scan_to_map_points(scan, T_map_sensor)
        self.insert(o, h, d, **kw)

    # --------------------------------------------------------------- views
    def grid(self):
        return self.L.reshape(self.shape)

    def occupied(self):
        return (self.L > self.l_occ).reshape(self.shape)

    def free(self):
        return (self.L < self.l_free).reshape(self.shape)

    def known(self):
        return (self.L != 0).reshape(self.shape)

    def seen_from_below(self):
        return (self.up_cnt > 0).reshape(self.shape)

    def mean_hit_z(self):
        z = np.where(self.zcnt > 0, self.zsum / np.maximum(self.zcnt, 1), np.nan)
        return z.reshape(self.shape)

    def occupied_points(self):
        flat = np.where(self.L > self.l_occ)[0]
        c = self.centers(flat)
        mz = (self.zsum[flat] / np.maximum(self.zcnt[flat], 1))
        c[:, 2] = np.where(self.zcnt[flat] > 0, mz, c[:, 2])
        return c

    def assembled_cloud(self):
        return np.concatenate(self.cloud) if self.cloud else np.zeros((0, 3), np.float32)

    def stats(self):
        return {
            "scans": self.n_scans, "points": self.n_points,
            "voxels_occupied": int((self.L > self.l_occ).sum()),
            "voxels_free": int((self.L < self.l_free).sum()),
            "voxels_known_fraction": float((self.L != 0).mean()),
            "voxel_size_m": self.vs, "grid_shape": list(self.shape),
        }


def save_ply(path, pts, colors=None):
    """ASCII PLY (opens in CloudCompare / MeshLab / Open3D / RViz via pcl)."""
    pts = np.asarray(pts, np.float32)
    with open(path, "w") as f:
        f.write("ply\nformat ascii 1.0\n")
        f.write(f"element vertex {len(pts)}\nproperty float x\nproperty float y\nproperty float z\n")
        if colors is not None:
            f.write("property uchar red\nproperty uchar green\nproperty uchar blue\n")
        f.write("end_header\n")
        if colors is None:
            np.savetxt(f, pts, fmt="%.3f")
        else:
            np.savetxt(f, np.hstack([pts, colors.astype(np.float32)]), fmt="%.3f %.3f %.3f %d %d %d")
