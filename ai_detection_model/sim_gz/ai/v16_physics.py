"""Physical interaction of the REAL robot (v1.6) with the building: collision, support and clearance.

The Gazebo robot the AI drives is a 1.04 x 0.68 m box (the size TravNet was trained with). The real robot drawn in
the follow view (v16.py) has its own exact shape in every mode, so it is checked against the building on its own:

  World      every collision box of the world file (walls, slabs, beam, pile, tilted slab, rubble), as oriented
             boxes: the same geometry Gazebo collides with. Ground truth, used ONLY for physics / scoring:
             nothing here reaches the AI.
  Robot      points sampled every ~2 cm over the surface of every mesh of the v1.6 model (models/morphobot_v16,
             exported from morphobot-v3.1/robot.js), plus the swept disc of each propeller while it spins.
  contact    a robot point inside a box by more than TOL (1.5 cm) is a collision.
  support    the floor under each wheel / foot (vertical rays): the body height, pitch and roll are fitted so
             the supports rest on it (terrain following over rubble), and nothing may hang over an opening.

Dimensions of every mode are measured from the same points (dims()), not typed in.
"""

from __future__ import annotations

import math
import struct
import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

import numpy as np

import v16

ROOT = Path(__file__).resolve().parents[1]
TOL = 0.015                 # m: deeper than this inside a box = collision (mesh sampling ~2 cm)
SPACING = 0.025             # m between surface samples
TILT_SPACING = 0.025       # m between surface samples of tilted boxes (flight bands)
SUPPORT_MAX = 0.16          # m: a surface at most this high above the floor can carry a wheel / foot (crawlMax
                            # 0.12 + rubble tilt); anything taller is an obstacle, never a support
SUPPORT_BAND = 0.16          # m: the lowest 16 cm of a tyre / arm can rest on (and climb over) what is under it
OVER_HOLE = 0.5             # m: a support whose floor is this far below the floor level hangs over an opening


# ------------------------------------------------------------------------------------------------------ world
def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _pose6(txt):
    v = [float(t) for t in (txt or "0 0 0 0 0 0").split()]
    return np.array(v[:3]), _rpy(*v[3:6])


class World:
    """Static collision boxes of a Gazebo world (models -> links -> box collisions, nested poses)."""

    def __init__(self, sdf: Path):
        w = ET.parse(sdf).getroot().find("world")
        names, cen, rot, half = [], [], [], []
        for m in w.findall("model"):
            if (m.findtext("static") or "").strip() != "true":
                continue
            mp, mr = _pose6(m.findtext("pose"))
            for ln in m.findall("link"):
                lp, lr = _pose6(ln.findtext("pose"))
                for c in ln.findall("collision"):
                    box = c.find("geometry/box")
                    if box is None:
                        continue
                    cp, cr = _pose6(c.findtext("pose"))
                    R = mr @ lr @ cr
                    names.append(m.get("name"))
                    cen.append(mp + mr @ (lp + lr @ cp))
                    rot.append(R)
                    half.append(np.array([float(t) for t in box.findtext("size").split()]) / 2)
        self.names = names
        self.c, self.R, self.h = np.array(cen), np.array(rot), np.array(half)
        self.r = np.linalg.norm(self.h, axis=1)                       # bounding sphere radius per box
        sg = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)], float)
        self.corners = self.c[:, None, :] + np.einsum("bjk,bnk->bnj", self.R, sg[None] * self.h[:, None, :])
        self.zmin, self.zmax = self.corners[:, :, 2].min(axis=1), self.corners[:, :, 2].max(axis=1)
        self.bmin, self.bmax = self.corners.min(axis=1), self.corners.max(axis=1)      # world AABB per box
        # 2-D outline of each box seen from above: separating axes = normals of its 12 projected edges
        E = [(a, b) for a in range(8) for b in range(a + 1, 8) if np.sum(sg[a] != sg[b]) == 1]
        d = np.stack([self.corners[:, b, :2] - self.corners[:, a, :2] for a, b in E], axis=1)      # (B,12,2)
        n = np.stack([-d[..., 1], d[..., 0]], axis=-1)
        ln = np.linalg.norm(n, axis=-1, keepdims=True)
        self.axes2 = np.where(ln > 1e-9, n / np.maximum(ln, 1e-12), 0.0)
        # tilted boxes (no axis vertical): their height under a given footprint varies; surface samples every
        # TILT_SPACING refine the flight bands near them (blocked())
        self.tilted = {}
        for i in range(len(self.c)):
            if np.max(np.abs(self.R[i][2, :])) < 0.999:
                u = [np.arange(-h, h + 1e-9, TILT_SPACING) if h > TILT_SPACING else np.array([-h, h]) for h in self.h[i]]
                pts = []
                for ax in range(3):                        # the 6 faces
                    o = [k for k in range(3) if k != ax]
                    a, b = np.meshgrid(u[o[0]], u[o[1]])
                    for sgn in (-1, 1):
                        q = np.zeros((a.size, 3))
                        q[:, o[0]], q[:, o[1]], q[:, ax] = a.ravel(), b.ravel(), sgn * self.h[i][ax]
                        pts.append(q)
                self.tilted[i] = np.concatenate(pts) @ self.R[i].T + self.c[i]

    @classmethod
    @lru_cache(maxsize=4)
    def of_seed(cls, seed: int):
        return cls(ROOT / "worlds" / f"building_s{seed}.sdf")

    def near(self, p, rad):
        """Indices of boxes whose bounding sphere comes within rad of point p."""
        return np.nonzero(np.linalg.norm(self.c - p, axis=1) < self.r + rad)[0]

    def depth(self, pts, idx=None, margin=0.0):
        """For every point: (deepest penetration into any box, that box's index); depth <= 0 = outside all.
        Only points inside a box's world bounding box (+ margin) are tested exactly."""
        idx = np.arange(len(self.c)) if idx is None else np.asarray(idx)
        best, who = np.full(len(pts), -np.inf), np.full(len(pts), -1)
        if not len(idx) or not len(pts):
            return best, who
        lo, hi = pts.min(axis=0) - margin, pts.max(axis=0) + margin
        idx = idx[np.all((self.bmin[idx] <= hi) & (self.bmax[idx] >= lo), axis=1)]
        for i in idx:
            m = np.all((pts >= self.bmin[i] - margin) & (pts <= self.bmax[i] + margin), axis=1)
            if not m.any():
                continue
            k = np.nonzero(m)[0]
            q = (pts[k] - self.c[i]) @ self.R[i]
            d = np.min(self.h[i] - np.abs(q), axis=1)
            u = d > best[k]
            best[k[u]], who[k[u]] = d[u], i
        return best, who

    def blocked(self, x, y, yaw, L, W, H, clear, idx=None):
        """Altitude bands (of the robot's underside) in which a box of L x W x H at (x, y, yaw) would come
        within `clear` of a world box: (B, 2) array [lo, hi], exact in plan view, conservative in height."""
        idx = np.arange(len(self.c)) if idx is None else np.asarray(idx)
        c, s = math.cos(yaw), math.sin(yaw)
        ux, uy = np.array([c, s]), np.array([-s, c])
        hx, hy = L / 2 + clear, W / 2 + clear
        rect = np.array([[x, y]]) + np.array([[1, 1], [1, -1], [-1, 1], [-1, -1]]) @ np.array([hx * ux, hy * uy])
        cor = self.corners[idx][:, :, :2]                                                # (B,8,2)
        axes = np.concatenate([self.axes2[idx], np.broadcast_to(np.array([ux, uy]), (len(idx), 2, 2))], axis=1)
        pb = np.einsum("bnj,baj->ban", cor, axes)                                        # (B,A,8)
        pr = np.einsum("nj,baj->ban", rect, axes)                                        # (B,A,4)
        sep = (pb.max(axis=2) < pr.min(axis=2) - 1e-9) | (pr.max(axis=2) < pb.min(axis=2) - 1e-9)
        sep &= np.linalg.norm(axes, axis=2) > 0.5
        over = ~sep.any(axis=1)
        k = idx[over]
        lo, hi = self.zmin[k].copy(), self.zmax[k].copy()
        for m, i in enumerate(k):                      # tilted: only the part of the box over the footprint
            if i in self.tilted:
                p = self.tilted[i]
                d = p[:, :2] - np.array([x, y])
                inside = (np.abs(d @ ux) <= hx + TILT_SPACING) & (np.abs(d @ uy) <= hy + TILT_SPACING)
                if inside.any():                       # + 1 cm: never narrower than the true band (validated)
                    lo[m], hi[m] = p[inside, 2].min() - 0.01, p[inside, 2].max() + 0.01
                # (no sample inside: the plan overlap is a sliver within TILT_SPACING; keep the whole box)
        return np.column_stack([lo - H - clear, hi + clear])

    def ray_down(self, xy, z_from, z_to, idx=None, from_above=False):
        """Highest box surface hit by vertical rays at xy from z_from down to z_to (z_to if none). from_above: only
        surfaces the ray meets from above (a box it starts inside, e.g. a wall the point grazes, is not one)."""
        xy = np.atleast_2d(np.asarray(xy, float))
        idx = np.arange(len(self.c)) if idx is None else np.asarray(idx)
        top = np.full(len(xy), float(z_to))
        if len(idx) and len(xy):          # only boxes whose world bounding box the rays can reach (exact result)
            lo, hi = xy.min(axis=0), xy.max(axis=0)
            idx = idx[(self.bmin[idx, 0] <= hi[0]) & (self.bmax[idx, 0] >= lo[0]) &
                      (self.bmin[idx, 1] <= hi[1]) & (self.bmax[idx, 1] >= lo[1]) &
                      (self.bmin[idx, 2] <= z_from) & (self.bmax[idx, 2] >= z_to)]
        if not len(idx):
            return top
        R, c, h = self.R[idx], self.c[idx], self.h[idx]            # (B,3,3) (B,3) (B,3)
        # point on the ray at height z, in box frame: a + z * b
        p0 = np.concatenate([xy, np.zeros((len(xy), 1))], axis=1)
        a = p0 @ R - (c[:, None, :] @ R)                                                # (B,N,3)
        bz = R[:, 2, :][:, None, :]                                                     # (B,1,3) = R^T e_z
        with np.errstate(divide="ignore", invalid="ignore"):
            z1, z2 = (-h[:, None] - a) / bz, (h[:, None] - a) / bz
        flat = np.abs(bz) < 1e-9
        inside = np.abs(a) <= h[:, None]
        zlo = np.where(flat, np.where(inside, -np.inf, np.inf), np.minimum(z1, z2))
        zhi = np.where(flat, np.where(inside, np.inf, -np.inf), np.maximum(z1, z2))
        lo, hi = zlo.max(axis=2), zhi.min(axis=2)                                       # (B,N) z interval
        hit = (hi >= lo) & (lo <= z_from) & (hi >= z_to)
        if from_above:
            hit &= hi <= z_from
        z = np.where(hit, np.minimum(hi, z_from), -np.inf)
        return np.maximum(top, z.max(axis=0))


# ------------------------------------------------------------------------------------------------------ robot
def _read_stl(path: Path) -> np.ndarray:
    b = path.read_bytes()
    n = struct.unpack("<I", b[80:84])[0]
    a = np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("x", "<u2")]))
    return a["v"].astype(float)


@lru_cache(maxsize=1)
def surface_points():
    """{part: (N, 3) points in the part's own frame}: vertices + area-weighted samples every ~SPACING."""
    rng = np.random.default_rng(0)
    out = {}
    for part, meshes in v16.META["parts"].items():
        pts = []
        for m in meshes:
            tri = _read_stl(v16.MODEL / "meshes" / m["mesh"])
            area = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
            k = np.maximum(0, np.ceil(area / SPACING ** 2).astype(int))
            rep = np.repeat(np.arange(len(tri)), k)
            u, v = rng.random((2, len(rep)))
            f = u + v > 1
            u[f], v[f] = 1 - u[f], 1 - v[f]
            t = tri[rep]
            pts += [tri.reshape(-1, 3), t[:, 0] + u[:, None] * (t[:, 1] - t[:, 0]) + v[:, None] * (t[:, 2] - t[:, 0])]
        p = np.concatenate(pts)
        out[part] = np.unique(np.round(p / 0.01) * 0.01, axis=0)        # 1 cm de-duplication
    ang = np.linspace(0, 2 * math.pi, 48, endpoint=False)
    r = v16.P["propR"]
    disc = np.concatenate([np.column_stack([rr * np.cos(ang), rr * np.sin(ang), np.zeros_like(ang)])
                           for rr in (0.25 * r, 0.5 * r, 0.75 * r, r)])
    out["disc"] = disc                                                 # swept prop disc (cylinder axis z)
    return out


def robot_points(st, mats, stride=1):
    """World points of the robot (and part labels) for part matrices from v16.part_mats. stride > 1: every
    stride-th point (planning checks; the scored check uses every point)."""
    sp = surface_points()
    pts, lab = [], []
    for k, M in mats.items():
        if k.startswith("disc_"):
            if st.thr <= 0.05:
                continue
            loc = sp["disc"]
        else:
            loc = sp[k][::stride]
        pts.append(loc @ M[:3, :3].T + M[:3, 3])
        lab += [k] * len(loc)
    return np.concatenate(pts), np.array(lab)


def dims(st):
    """Measured extent of a mode: length (x), width (y), height (z), ground clearance of the body, in m."""
    mats = v16.part_mats(st, 0.0, 0.0, 0.0, 0.0)
    p, lab = robot_points(st, mats)
    body = p[lab == "body"]
    return {"length": float(np.ptp(p[:, 0])), "width": float(np.ptp(p[:, 1])), "height": float(p[:, 2].max()),
            "lowest": float(p[:, 2].min()), "body_clearance": float(body[:, 2].min()),
            "body_top": float(body[:, 2].max())}


# ------------------------------------------------------------------------------------------- support / contact
def _support_groups(st, mats, stride=6):
    """Low points of each support (4 wheels / tyres, the body's 4 landing feet), world frame, by group."""
    sp = surface_points()
    groups = []
    for lg in v16.LEGS:
        M = mats["roll_" + lg["name"]]
        w = sp["roll_" + lg["name"]][::stride] @ M[:3, :3].T + M[:3, 3]
        groups.append(w[w[:, 2] < w[:, 2].min() + SUPPORT_BAND])
    M = mats["body"]
    feet = np.array([(x, y, z) for x, y, z in v16.FOOT])            # three.js robot frame (y up)
    b = sp["body"][::stride] @ M[:3, :3].T + M[:3, 3]               # the belly rests on what is under it too
    groups.append(np.concatenate([feet @ M[:3, :3].T + M[:3, 3], b[b[:, 2] < b[:, 2].min() + SUPPORT_BAND]]))
    return groups


def _ground_under(world, groups, z_floor, idx):
    """Per group: ground height under each point (one batched ray cast)."""
    allp = np.concatenate(groups)
    # a support stands on surfaces up to SUPPORT_MAX high; a taller box it touches from the side (a wall, a door
    # jamb, the pile) is not ground under it: the contact check measures how far it goes in
    g = world.ray_down(allp[:, :2], z_floor + SUPPORT_MAX, z_floor - 4.0, idx, from_above=True)
    out, k = [], 0
    for q in groups:
        out.append(g[k:k + len(q)])
        k += len(q)
    return out


def fit_to_ground(world, st, x, y, z_floor, yaw, idx=None):
    """Body height, pitch and roll that put the robot's supports on the ground under it (rays against the world
    boxes no higher than SUPPORT_MAX above the floor): (lift, pitch, roll, info). info['over_hole'] = number of
    supports with no floor under them (an opening), info['step'] = height of the highest support surface."""
    lift0 = v16.ground_height(st)
    groups = _support_groups(st, v16.part_mats(st, x, y, z_floor, yaw))
    gz = _ground_under(world, groups, z_floor, idx)
    need = np.array([float(np.max(g - q[:, 2])) for q, g in zip(groups, gz)])
    lows = np.array([q.mean(axis=0) for q in groups])
    under = np.array([float(np.max(g)) for g in gz])
    floor_ok = under > z_floor - OVER_HOLE
    info = {"over_hole": int((~floor_ok).sum()), "step": float(max(0.0, under[floor_ok].max() - z_floor))
            if floor_ok.any() else 0.0}
    if not floor_ok.any():
        return lift0, 0.0, 0.0, info
    # plane through the supports, in the body's yaw frame; tilt only from real supports
    c, s = math.cos(yaw), math.sin(yaw)
    fx = (lows[:, 0] - x) * c + (lows[:, 1] - y) * s
    fy = -(lows[:, 0] - x) * s + (lows[:, 1] - y) * c
    use = floor_ok & (np.abs(fx) + np.abs(fy) > 1e-6)
    pitch = roll = 0.0
    if use.sum() >= 3 and np.ptp(need[use]) > 0.004:
        A = np.column_stack([np.ones(use.sum()), fx[use], fy[use]])
        a, b, cc = np.linalg.lstsq(A, need[use], rcond=None)[0]
        pitch, roll = -math.atan(b), math.atan(cc)
        pitch, roll = max(-0.35, min(0.35, pitch)), max(-0.35, min(0.35, roll))
    # with that tilt, raise until no support is below its ground
    lift = lift0
    for _ in range(2):
        g = _support_groups(st, v16.part_mats(st, x, y, z_floor, yaw, pitch, roll, lift))
        gz = _ground_under(world, g, z_floor, idx)
        d = max(float(np.max(h - q[:, 2])) for q, h, ok in zip(g, gz, floor_ok) if ok)
        lift += d
        if abs(d) < 1e-3:
            break
    return lift, pitch, roll, info


def collisions(world, st, mats, idx=None, clear=0.0, stride=1):
    """Robot points inside world boxes deeper than TOL (or closer than `clear` to one, clear > 0: planning with
    a safety distance): list of (part, box name, depth m)."""
    p, lab = robot_points(st, mats, stride)
    d, who = world.depth(p, idx, margin=max(0.0, clear))
    hit = d > (TOL if clear <= 0 else -clear)
    out = {}
    for k in np.nonzero(hit)[0]:
        key = (lab[k], world.names[who[k]])
        out[key] = max(out.get(key, 0.0), float(d[k]))
    return [(a, b, dd) for (a, b), dd in sorted(out.items(), key=lambda kv: -kv[1])]
