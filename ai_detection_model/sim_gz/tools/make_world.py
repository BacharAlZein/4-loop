"""Generate a randomised two-storey collapsed building for Gazebo Harmonic.

Each seed gives a different building: openings, rubble, beams, debris piles, survivors and lighting
all move. Training data is captured over many seeds (domain randomisation), and evaluation uses
seeds never seen in training.

    python3 tools/make_world.py --seed 7                 # -> worlds/building_s7.sdf (+ .json ground truth)
    python3 tools/make_world.py --seed 7 --full-res      # Airy at 96 x 900 instead of 32 x 450

Layout (world frame, metres; x into the building, y left, z up):
    interior x 0..16, y -4..4; floor 0: z 0..3; slab 3.0..3.2; floor 1: z 3.2..6.2; roof above.
    door in the west wall (x = 0) on floor 0, window in the west wall on floor 1,
    one partition wall per floor with a doorway, one hole in the slab (1.2-1.6 m), rubble
    3-15 cm, one low beam, one debris pile, one tilted slab, 2-4 survivors.
The robot spawns on the street at x = -2.5, facing the door.

The ground truth (survivor positions, hole, beam, window ...) is written next to the world as JSON,
for labelling and for scoring the search.
"""

from __future__ import annotations

import argparse
import json
import math
import random
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FLOOR_H, SLAB_T, WALL_T = 3.0, 0.2, 0.2
X0, X1, Y0, Y1 = 0.0, 16.0, -4.0, 4.0
FUEL = "https://fuel.gazebosim.org/1.0/OpenRobotics/models/"
# Survivor models (public, Gazebo Fuel), all modelled standing, z up, with their mesh bounds in metres
# (x0, x1, y0, y1, z0, z1) measured from the meshes. Models whose bounds could not be measured
# reliably (Survivor Male, Rescue Randy Sitting, Male visitor, MaleVisitorPhone) or that come with
# furniture (ElderMalePatient, MaleVisitorSit) are left out.
PEOPLE = {
    "Rescue Randy": (-0.68, 0.68, -0.18, 0.18, 0.00, 1.82),
    "Survivor Female": (-0.36, 0.49, -0.13, 0.30, -0.88, 0.89),
    "FemaleVisitor": (-0.32, 0.23, -0.34, 0.14, 0.00, 1.64),
    "Nurse": (-0.10, 0.47, -0.24, 0.19, 0.00, 1.61),
    "Scrubs": (-0.13, 0.19, -0.26, 0.30, 0.00, 1.61),
}
# how survivors are found: mostly lying, some standing or leaning; roll, pitch in radians
POSTURES = [("lying on back", 0.0, -math.pi / 2, 0.25), ("lying face down", 0.0, math.pi / 2, 0.2),
            ("lying on side", math.pi / 2, 0.0, 0.15), ("lying on side", -math.pi / 2, 0.0, 0.15),
            ("standing", 0.0, 0.0, 0.15), ("slumped", 0.0, -0.45, 0.10)]
PERSON_LABEL = 1


TEX = "model://morphobot_textures/materials/textures/"
TEXTURES = {
    "wall": ["plaster_0", "plaster_1", "plaster_2", "brick_0", "brick_1", "concrete_0", "concrete_1"],
    "slab": ["concrete_0", "concrete_1", "concrete_2", "concrete_3"],
    "floor": ["tiles_0", "tiles_1", "concrete_2", "concrete_3", "dust_0", "dust_2"],
    "rubble": ["concrete_0", "concrete_1", "concrete_2", "concrete_3", "dust_0", "dust_1", "dust_2", "brick_0", "brick_1"],
    "wood": ["wood_0", "wood_1"],
}


def box(name, x, y, z, sx, sy, sz, rgb, roll=0.0, pitch=0.0, yaw=0.0, collide=True, tex=None):
    """Static box. With `tex`, `rgb` tints the texture (keep it near 1); without, it is the colour."""
    r, g, b = (min(1.0, max(0.0, c)) for c in rgb)     # SDF rejects colour channels outside 0..1
    col = (f"<collision name='c'><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>"
           if collide else "")
    pbr = (f"<pbr><metal><albedo_map>{TEX}{tex}.png</albedo_map><roughness>0.9</roughness><metalness>0.0</metalness>"
           f"</metal></pbr>" if tex else "")
    return (f"<model name='{name}'><static>true</static><pose>{x:.3f} {y:.3f} {z:.3f} {roll:.3f} {pitch:.3f} {yaw:.3f}</pose>"
            f"<link name='l'>{col}<visual name='v'><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>"
            f"<material><ambient>{r*.6:.3f} {g*.6:.3f} {b*.6:.3f} 1</ambient><diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>"
            f"<specular>0.05 0.05 0.05 1</specular>{pbr}</material></visual></link></model>")


def wall_with_opening(prefix, axis, at, lo, hi, z0, z1, op, rgb, tex=None):
    """A wall along `axis` ('x' or 'y') at coordinate `at`, spanning lo..hi and z0..z1,
    with a rectangular opening op = (a0, a1, b0, b1) (along-wall range, height range) or None."""
    parts = []
    t = WALL_T

    def seg(name, a0, a1, b0, b1):
        if a1 - a0 < 1e-3 or b1 - b0 < 1e-3:
            return
        ca, cb, la, lb = (a0 + a1) / 2, (b0 + b1) / 2, a1 - a0, b1 - b0
        if axis == "y":   # wall runs along y at x = at
            parts.append(box(f"{prefix}_{name}", at, ca, cb, t, la, lb, rgb, tex=tex))
        else:             # wall runs along x at y = at
            parts.append(box(f"{prefix}_{name}", ca, at, cb, la, t, lb, rgb, tex=tex))

    if op is None:
        seg("full", lo, hi, z0, z1)
    else:
        a0, a1, b0, b1 = op
        seg("left", lo, a0, z0, z1)
        seg("right", a1, hi, z0, z1)
        seg("below", a0, a1, z0, b0)
        seg("above", a0, a1, b1, z1)
    return parts


def slab_with_hole(prefix, z, hole, rgb, tex=None):
    """Floor slab over the whole interior with a rectangular hole (hx0, hx1, hy0, hy1)."""
    hx0, hx1, hy0, hy1 = hole
    cz = z + SLAB_T / 2
    out = []
    pieces = [(X0, hx0, Y0, Y1), (hx1, X1, Y0, Y1), (hx0, hx1, Y0, hy0), (hx0, hx1, hy1, Y1)]
    for i, (a0, a1, b0, b1) in enumerate(pieces):
        if a1 - a0 > 1e-3 and b1 - b0 > 1e-3:
            out.append(box(f"{prefix}_{i}", (a0 + a1) / 2, (b0 + b1) / 2, cz, a1 - a0, b1 - b0, SLAB_T, rgb, tex=tex))
    return out


def rpy_matrix(roll, pitch, yaw):
    """SDF pose rotation: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def person(i, rng, x, y, z):
    """A survivor in a random posture, resting on the floor at (x, y, z). Returns (sdf, ground truth)."""
    name = rng.choice(sorted(PEOPLE))
    x0, x1, y0, y1, z0, z1 = PEOPLE[name]
    posture, roll, pitch, _ = rng.choices(POSTURES, weights=[p[3] for p in POSTURES])[0]
    yaw = rng.uniform(-math.pi, math.pi)
    R = rpy_matrix(roll, pitch, yaw)
    corners = [(a, b, c) for a in (x0, x1) for b in (y0, y1) for c in (z0, z1)]
    world = [[sum(R[r][k] * p[k] for k in range(3)) for r in range(3)] for p in corners]
    dz = -min(w[2] for w in world)                      # lift so the lowest point touches the floor
    cx = sum(w[0] for w in world) / 8                    # body centre, for the ground truth
    cy = sum(w[1] for w in world) / 8
    top = max(w[2] for w in world) + dz
    uri = FUEL + name.replace(" ", "%20")
    xml = (f"<include><uri>{uri}</uri><name>person_{i}</name><static>true</static>"
           f"<pose>{x:.3f} {y:.3f} {z + dz:.3f} {roll:.3f} {pitch:.3f} {yaw:.3f}</pose>"
           f"<plugin filename='gz-sim-label-system' name='gz::sim::systems::Label'><label>{PERSON_LABEL}</label></plugin>"
           f"</include>")
    return xml, {"id": f"person_{i}", "model": name, "posture": posture, "x": round(x + cx, 3), "y": round(y + cy, 3),
                 "z": round(z, 3), "height_above_floor": round(top, 2), "floor": int(z // FLOOR_H), "yaw": round(yaw, 3)}


# Test scenarios (disclosed as such): an existing building plus one added structure, under a seed of its own.
#   1137: test building 137 + a wall-to-wall debris ridge across the entrance room, 14-15 cm high: too high for the
#         real robot's wheels (5 cm) and crawl gait (12 cm), still drivable for the search robot (<= 16 cm, TravNet
#         "free"), in open floor with room to fly: the only way on is a same-floor flight (v3.1 FLY OVER).
SCENARIOS = {1137: (137, "ridge", 5.1)}
# Test sites (disclosed as such): an existing building inside an outdoor yard, for a mission that starts and ends at
# the rescue team's base outside, with several ways in and out:
#   2137: test building 137; base pad 6.5 m west of it (operators' tent, generator, a parked vehicle); the west
#         door is buried by collapsed masonry (0.5-1.0 m: not passable); two new doors in the south wall (1.2 m,
#         like the west one): A into the entrance room, B into the east room beside the slab opening; outdoors a
#         row of road barriers and a patch of 3-12 cm rubble in front of door B.
SITES = {2137: 137}
SITE_MARGIN = 8.0             # m of yard around the building on the robot's map (default buildings: 4.5)


def wall_with_openings(prefix, axis, at, lo, hi, z0, z1, ops, rgb, tex=None):
    """Like wall_with_opening, with several openings [(a0, a1, b0, b1), ...] along the wall (sorted, apart)."""
    out, a = [], lo
    for k, (a0, a1, b0, b1) in enumerate(sorted(ops)):
        nxt = sorted(ops)[k + 1][0] if k + 1 < len(ops) else hi
        mid = 0.5 * (a1 + nxt)                       # split the wall between this opening and the next one
        out += wall_with_opening(f"{prefix}{k}", axis, at, a, mid if k + 1 < len(ops) else hi, z0, z1,
                                 (a0, a1, b0, b1), rgb, tex)
        a = mid
    return out


def build_site(seed: int, people: bool = True):
    base = SITES[seed]
    models, lights, truth = build(base, people)
    rng = random.Random(seed)
    top = 2 * FLOOR_H + SLAB_T
    wall_tex = truth["textures"]["wall"]
    wall_rgb = (0.9, 0.9, 0.88)
    # south wall: replace the plain wall by one with two doors on floor 0 (same height as the west door)
    models = [m for m in models if "name='south_full'" not in m]
    door_a, door_b = (1.6, 2.8), (8.4, 9.6)
    models += wall_with_openings("south0_", "x", Y0 - WALL_T / 2, X0, X1, 0, FLOOR_H + SLAB_T,
                                 [(door_a[0], door_a[1], 0.0, 2.2), (door_b[0], door_b[1], 0.0, 2.2)], wall_rgb, wall_tex)
    models += wall_with_opening("south1", "x", Y0 - WALL_T / 2, X0, X1, FLOOR_H + SLAB_T, top, None, wall_rgb, wall_tex)
    wd = truth["door"]
    entries = [
        {"name": "west door", "side": "W", "x": X0, "y": 0.5 * (wd["y0"] + wd["y1"]), "w": wd["y1"] - wd["y0"],
         "open": False, "why": "buried by collapsed masonry 0.5-1.0 m high"},
        {"name": "south door A", "side": "S", "x": 0.5 * sum(door_a), "y": Y0, "w": door_a[1] - door_a[0], "open": True},
        {"name": "south door B", "side": "S", "x": 0.5 * sum(door_b), "y": Y0, "w": door_b[1] - door_b[0], "open": True},
    ]
    # collapsed masonry in front of the west door: a heap 0.5-1.0 m high, 0.2-1.6 m out, over the whole doorway
    k = 0
    for xo in (-0.45, -0.85, -1.25):
        for yo in (wd["y0"] - 0.3 + q * (wd["y1"] - wd["y0"] + 0.6) / 3 for q in range(4)):
            h = rng.uniform(0.5, 1.0) * (1.0 - 0.25 * (xo < -1.0))
            s = rng.uniform(0.45, 0.7)
            models.append(box(f"heap_{k}", xo + rng.uniform(-0.08, 0.08), yo + rng.uniform(-0.1, 0.1), h / 2, s, s * 1.1, h,
                              (lambda v: (v, v, v * 0.95))(rng.uniform(0.55, 0.85)), rng.uniform(-0.15, 0.15),
                              rng.uniform(-0.15, 0.15), rng.uniform(-0.6, 0.6), tex=rng.choice(TEXTURES["rubble"])))
            k += 1
    # the rescue team's base: landing / parking pad (flat, 1 cm), operators' tent, generator, a vehicle
    bx, by = -6.5, -1.0
    models.append(box("base_pad", bx, by, 0.006, 2.4, 2.4, 0.012, (0.95, 0.62, 0.12), collide=False))
    for nm, (cx, cy, sx, sy) in {"base_h1": (bx, by - 0.45, 1.2, 0.14), "base_h2": (bx, by + 0.45, 1.2, 0.14),
                                 "base_h3": (bx, by, 0.14, 0.9)}.items():
        models.append(box(nm, cx, cy, 0.0125, sx, sy, 0.001, (0.97, 0.97, 0.97), collide=False))
    models.append(box("tent", -6.6, 3.6, 1.05, 2.4, 2.0, 2.1, (0.85, 0.35, 0.15)))     # under 2.3 m: not "a building"
    models.append(box("generator", -7.2, 1.6, 0.35, 0.9, 0.6, 0.7, (0.25, 0.4, 0.25)))
    models.append(box("vehicle", -5.0, -8.6, 0.8, 4.6, 1.9, 1.6, (0.85, 0.85, 0.88)))
    # road barriers south of the building (0.8 m), with gaps
    for k, x in enumerate((3.9, 5.9, 11.6, 13.6)):
        models.append(box(f"barrier_{k}", x, -6.9, 0.4, 1.9, 0.5, 0.8, (0.8, 0.8, 0.78), yaw=rng.uniform(-0.05, 0.05)))
    # 3-12 cm rubble in front of door B (crawled by the real robot, driven by the search robot)
    for k in range(14):
        h, s = rng.uniform(0.03, 0.12), rng.uniform(0.1, 0.3)
        models.append(box(f"yard_rubble_{k}", 9.0 + rng.gauss(0, 0.6), -5.1 + rng.gauss(0, 0.35), h / 2, s,
                          s * rng.uniform(0.5, 1.0), h, (lambda v: (v, v, v * 0.95))(rng.uniform(0.5, 0.9)),
                          yaw=rng.uniform(-3, 3), tex=rng.choice(TEXTURES["rubble"])))
    truth = dict(truth, seed=seed, base_seed=base, margin=SITE_MARGIN,
                 scenario=f"test site: building {base} in a yard, base station outside, 3 entrances (1 blocked)")
    truth["site"] = {"base": {"x": bx, "y": by, "r": 1.2}, "entries": entries}
    truth["robot_spawn"] = [bx, by, 0.32, 0.0]
    return models, lights, truth


def build(seed: int, people: bool = True):
    if seed in SITES:
        return build_site(seed, people)
    if seed in SCENARIOS:
        base, kind, rx = SCENARIOS[seed]
        models, lights, truth = build(base, people)
        truth = dict(truth, seed=seed, base_seed=base,
                     scenario=f"test building {base} + a debris ridge across the room (14-15 cm, x = {rx} m)")
        rng = random.Random(seed)
        y, k = Y0, 0
        while y < Y1:                       # overlapping blocks: no gap anywhere along the ridge
            L = rng.uniform(0.8, 1.1)
            h = rng.uniform(0.142, 0.150)
            yc = min(y + L / 2, Y1 - L / 2 + 0.02)
            models.append(box(f"ridge_{k}", rx + rng.uniform(-0.04, 0.04), yc, h / 2, rng.uniform(0.28, 0.36), L, h,
                              (lambda v: (v, v, v * 0.95))(rng.uniform(0.55, 0.8)), yaw=rng.uniform(-0.04, 0.04),
                              tex=rng.choice(TEXTURES["rubble"])))
            y += L - 0.15
            k += 1
        truth["ridge"] = {"x": rx, "h": [0.142, 0.150], "floor": 0}
        return models, lights, truth
    rng = random.Random(seed)
    grey = lambda lo=0.45, hi=0.75: (lambda v: (v, v * rng.uniform(0.95, 1.02), v * rng.uniform(0.9, 1.0)))(rng.uniform(lo, hi))
    wall_rgb, slab_rgb, floor_rgb = grey(0.8, 1.0), grey(0.75, 1.0), grey(0.75, 1.0)   # tints over the textures
    wall_tex, slab_tex, floor_tex = (rng.choice(TEXTURES[k]) for k in ("wall", "slab", "floor"))
    truth_tex = {"wall": wall_tex, "slab": slab_tex, "floor": floor_tex}
    models, truth = [], {"seed": seed, "floor_height": FLOOR_H, "interior": [X0, X1, Y0, Y1], "textures": truth_tex}

    # ground outside and inside
    models.append(box("ground", 4, 0, -0.05, 40, 30, 0.1, (0.32, 0.31, 0.29)))
    models.append(box("floor0", (X0 + X1) / 2, 0, 0.005, X1 - X0, Y1 - Y0, 0.01, floor_rgb, collide=False, tex=floor_tex))

    # slab between floors, with a hole the robot could fly up through
    hw, hl = rng.uniform(1.2, 1.6), rng.uniform(1.2, 1.6)
    hx = rng.uniform(9.5, 13.5)
    hy = rng.uniform(-2.2, 2.2)
    hole = (hx - hl / 2, hx + hl / 2, hy - hw / 2, hy + hw / 2)
    models += slab_with_hole("slab1", FLOOR_H, hole, slab_rgb, slab_tex)
    models += slab_with_hole("roof", 2 * FLOOR_H + SLAB_T, (X1, X1, 0, 0), slab_rgb, slab_tex)   # no hole
    truth["hole"] = {"x0": hole[0], "x1": hole[1], "y0": hole[2], "y1": hole[3], "z": FLOOR_H}

    top = 2 * FLOOR_H + SLAB_T
    door_y = rng.uniform(-2.5, 2.5)
    door = (door_y - 0.6, door_y + 0.6, 0.0, 2.2)
    win_y = rng.uniform(-2.5, 2.5)
    win_w, win_h = rng.uniform(1.1, 1.8), rng.uniform(0.9, 1.4)
    win_z0 = FLOOR_H + SLAB_T + rng.uniform(0.6, 1.0)
    truth["door"] = {"x": X0, "y0": door[0], "y1": door[1], "h": 2.2}
    truth["window"] = {"x": X0, "y0": win_y - win_w / 2, "y1": win_y + win_w / 2, "z0": win_z0, "z1": win_z0 + win_h}
    # west wall: door on floor 0, window on floor 1
    models += wall_with_opening("west0", "y", X0 - WALL_T / 2, Y0 - WALL_T, Y1 + WALL_T, 0, FLOOR_H + SLAB_T, door, wall_rgb, wall_tex)
    models += wall_with_opening("west1", "y", X0 - WALL_T / 2, Y0 - WALL_T, Y1 + WALL_T, FLOOR_H + SLAB_T, top,
                                (win_y - win_w / 2, win_y + win_w / 2, win_z0, win_z0 + win_h), wall_rgb, wall_tex)
    models += wall_with_opening("east", "y", X1 + WALL_T / 2, Y0 - WALL_T, Y1 + WALL_T, 0, top, None, wall_rgb, wall_tex)
    models += wall_with_opening("south", "x", Y0 - WALL_T / 2, X0, X1, 0, top, None, wall_rgb, wall_tex)
    models += wall_with_opening("north", "x", Y1 + WALL_T / 2, X0, X1, 0, top, None, wall_rgb, wall_tex)

    # one partition wall per floor, each with a doorway
    truth["partitions"] = []
    for f in (0, 1):
        px = rng.uniform(6.0, 8.5) if f == 0 else rng.uniform(5.0, 8.0)
        dy = rng.uniform(-2.8, 2.8)
        z0 = f * (FLOOR_H + SLAB_T)
        models += wall_with_opening(f"part{f}", "y", px, Y0, Y1, z0, z0 + FLOOR_H, (dy - 0.6, dy + 0.6, z0, z0 + 2.1), wall_rgb, wall_tex)
        truth["partitions"].append({"floor": f, "x": px, "door_y0": dy - 0.6, "door_y1": dy + 0.6})

    # low beam across floor 0 (crouch-under or blocked): underside 0.46-0.75 m
    bx, bz = rng.uniform(2.0, 4.5), rng.uniform(0.46, 0.75)
    models.append(box("beam", bx, 0, bz + 0.09, 0.18, Y1 - Y0, 0.18, grey(0.8, 1.0), yaw=rng.uniform(-0.15, 0.15),
                      tex=rng.choice(TEXTURES["wood"])))
    truth["beam"] = {"x": bx, "underside": bz}

    # debris pile (tall, impassable) and a tilted slab
    px, py = rng.uniform(9.0, 14.0), rng.choice([-1, 1]) * rng.uniform(1.0, 2.8)
    for k in range(rng.randint(5, 9)):
        s = rng.uniform(0.3, 0.9)
        models.append(box(f"pile_{k}", px + rng.uniform(-0.6, 0.6), py + rng.uniform(-0.6, 0.6), rng.uniform(0.1, 0.8),
                          s, s * rng.uniform(0.5, 1.2), s * rng.uniform(0.4, 1.0), grey(0.6, 1.0),
                          rng.uniform(-0.4, 0.4), rng.uniform(-0.4, 0.4), rng.uniform(-3, 3), tex=rng.choice(TEXTURES["rubble"])))
    truth["pile"] = {"x": px, "y": py}
    sx_, sy_ = rng.uniform(10, 15), rng.uniform(-3, 3)
    models.append(box("tilted_slab", sx_, sy_, 0.55, 2.2, 1.4, 0.15, slab_rgb, pitch=rng.uniform(0.35, 0.6), yaw=rng.uniform(-3, 3),
                      tex=slab_tex))
    truth["tilted_slab"] = {"x": sx_, "y": sy_}

    # rubble: 3-15 cm pieces on both floors, denser in random patches
    k = 0
    for f in (0, 1):
        z0 = f * (FLOOR_H + SLAB_T)
        for _ in range(rng.randint(3, 6)):
            cx, cy = rng.uniform(1.0, 15.0), rng.uniform(-3.4, 3.4)
            for _ in range(rng.randint(6, 18)):
                h = rng.uniform(0.03, 0.15)
                s = rng.uniform(0.08, 0.35)
                rx, ry = cx + rng.gauss(0, 0.5), cy + rng.gauss(0, 0.5)
                sw, rgb, ryaw, rtex = s * rng.uniform(0.4, 1.0), grey(0.5, 1.0), rng.uniform(-3, 3), rng.choice(TEXTURES["rubble"])
                # nothing rests on the open air of the slab opening (same random draws either way, so the rest of
                # the building is unchanged): a piece whose footprint reaches over the opening is left out
                r = 0.5 * math.hypot(s, sw)
                if f == 1 and hole[0] - r < rx < hole[1] + r and hole[2] - r < ry < hole[3] + r:
                    continue
                models.append(box(f"rubble_{k}", rx, ry, z0 + h / 2, s, sw, h, rgb, yaw=ryaw, tex=rtex))
                k += 1

    # survivors: 2-4, on either floor, often next to debris or walls (partly hidden)
    truth["people"] = []
    for i in range(rng.randint(2, 4)):
        f = rng.choice([0, 0, 1])
        x = rng.uniform(1.5, 15.0)
        y = rng.uniform(-3.3, 3.3)
        z = f * (FLOOR_H + SLAB_T)
        xml, gt = person(i, rng, x, y, z)
        # partly buried: a few slabs and blocks dropped over part of the body (40 % of survivors)
        gt["buried"] = rng.random() < 0.4
        if people:
            models.append(xml)
            truth["people"].append(gt)
            if gt["buried"]:
                for k in range(rng.randint(2, 4)):
                    s = rng.uniform(0.25, 0.6)
                    models.append(box(f"cover_{i}_{k}", gt["x"] + rng.uniform(-0.5, 0.5), gt["y"] + rng.uniform(-0.5, 0.5),
                                      z + rng.uniform(0.1, 0.35), s, s * rng.uniform(0.5, 1.0), rng.uniform(0.05, 0.15),
                                      grey(0.6, 1.0), rng.uniform(-0.3, 0.3), rng.uniform(-0.3, 0.3), rng.uniform(-3, 3),
                                      collide=False, tex=rng.choice(TEXTURES["rubble"])))

    # lighting: daylight through the openings plus 2-5 interior lights of random strength
    sun = rng.uniform(0.4, 1.0)
    lights = [f"<light type='directional' name='sun'><cast_shadows>true</cast_shadows><pose>0 0 20 0 0 0</pose>"
              f"<diffuse>{sun:.2f} {sun:.2f} {sun * 0.95:.2f} 1</diffuse><specular>0.2 0.2 0.2 1</specular>"
              f"<direction>{rng.uniform(0.2, 0.8):.2f} {rng.uniform(-0.5, 0.5):.2f} -0.9</direction></light>"]
    for i in range(rng.randint(2, 5)):
        f = rng.choice([0, 1])
        v = rng.uniform(0.2, 0.9)
        lights.append(f"<light type='point' name='lamp_{i}'><pose>{rng.uniform(1, 15):.2f} {rng.uniform(-3, 3):.2f} "
                      f"{f * (FLOOR_H + SLAB_T) + 2.6:.2f} 0 0 0</pose><diffuse>{v:.2f} {v * 0.95:.2f} {v * 0.85:.2f} 1</diffuse>"
                      f"<specular>0.1 0.1 0.1 1</specular><attenuation><range>12</range><constant>0.3</constant>"
                      f"<linear>0.05</linear><quadratic>0.01</quadratic></attenuation><cast_shadows>false</cast_shadows></light>")
    truth["robot_spawn"] = [-2.5, door_y, 0.32, 0.0]
    return models, lights, truth


def world_sdf(seed, models, lights, truth, robot_uri):
    rx, ry, rz, ryaw = truth["robot_spawn"]
    amb = 0.25
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="building">
    <physics name="4ms" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <scene><ambient>{amb} {amb} {amb} 1</ambient><background>0.62 0.68 0.74 1</background><shadows>true</shadows></scene>
    <!-- seed {seed}: generated by tools/make_world.py -->
    {''.join(lights)}
    {chr(10).join('    ' + m for m in models)}
    <include><uri>{robot_uri}</uri><name>morphobot</name><pose>{rx:.3f} {ry:.3f} {rz:.3f} 0 0 {ryaw:.3f}</pose></include>
  </world>
</sdf>
"""


def full_res_model() -> str:
    """Copy of the robot with the Airy at its real resolution (96 x 900)."""
    src = ROOT / "models" / "morphobot_airy"
    dst = ROOT / "models" / "morphobot_airy_full"
    dst.mkdir(parents=True, exist_ok=True)
    sdf = (src / "model.sdf").read_text()
    sdf = sdf.replace("<samples>450</samples>", "<samples>900</samples>").replace("<samples>32</samples>", "<samples>96</samples>")
    sdf = sdf.replace('<model name="morphobot_airy">', '<model name="morphobot_airy_full">')
    (dst / "model.sdf").write_text(sdf)
    (dst / "model.config").write_text((src / "model.config").read_text().replace(
        "<name>morphobot_airy</name>", "<name>morphobot_airy_full</name>"))
    return "model://morphobot_airy_full"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--full-res", action="store_true", help="Airy at 96 x 900 (needs a strong GPU)")
    ap.add_argument("--no-people", action="store_true", help="leave the survivors out (sensor tests)")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    models, lights, truth = build(a.seed, people=not a.no_people)
    robot = full_res_model() if a.full_res else "model://morphobot_airy"
    out = Path(a.out) if a.out else ROOT / "worlds" / f"building_s{a.seed}.sdf"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(world_sdf(a.seed, models, lights, truth, robot))
    out.with_suffix(".json").write_text(json.dumps(truth, indent=1))
    print(f"{out}  ({len(models)} models, {len(truth['people'])} survivors: "
          + ", ".join(f"{p['model']} floor {p['floor']}" for p in truth["people"]) + ")")


if __name__ == "__main__":
    main()
