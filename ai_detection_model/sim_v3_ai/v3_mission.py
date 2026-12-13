"""Check 4: the Gazebo AI search brain, unchanged, driving a mission in the v3 simulator's building.

What runs is sim_gz/ai/gz_mission.py's GzSearchEnv + the ai_search policy, exactly as in the live Gazebo missions
(TravNet on both Airy clouds, ceiling map + openings from the upper Airy, odometry drift + LiDAR scan matching,
multi-view survivor confirmation, flying between floors through openings it found itself, INSARAG report).
Only the "bridge" is different: instead of Gazebo over a socket, V3Bridge answers observe(pose) from the v3
building (v3_world.py boxes, airy_v3.py Airy ray casting). Nothing in sim_gz/ is modified: the building is
plugged in by replacing search_env's two geometry hooks (BuildingLabels, world_boxes) inside this process.

The brain handles two floors joined by openings in a slab, so the v3 building is run as two missions:
    upper   storeys 2 + 3 (holes A and B between them): start inside the floor-2 window, survivors V2 and V3
    ground  storeys 0 + 1 (storey 1 is pancaked; no opening): start inside the door, survivor V1 behind the beam

Limits of this check (see README.md): the camera is not rendered (no browser here), so survivor sightings come
from the brain's own detector model (search_env.camera_frame: PersonNet v4's measured recall by distance + a
false-alarm rate, here the rate measured on v3 frames by check_person.py); motion is kinematic, as in Gazebo.

    python sim_v3_ai/v3_mission.py --part upper      -> outputs/sim_v3_ai/mission_upper.{json,png,txt}
"""

from __future__ import annotations

import argparse
import datetime as dt
import sys
import json
import math
import time

import numpy as np

import common_v3  # noqa: F401
from common_v3 import OUT, ROOT
import v3_world as W
from airy_v3 import scan
from common import BASE_Z, SLAB

PARTS = {
    # brain floors 0 / 1 = these storeys; start pose (x, y); survivors on them
    "upper": {"storeys": (2, 3), "start": (-6.8, 0.0), "victims": ("V2", "V3")},
    "ground": {"storeys": (0, 1), "start": (-6.8, 0.0), "victims": ("V1",)},
}


# ------------------------------------------------------------------------------ the v3 building as a "seed"
class V3Labels:
    """Stands in for geometry.BuildingLabels: the brain's two floors = two v3 storeys."""

    part = PARTS["upper"]

    def __init__(self, seed, cache=True):
        p = V3Labels.part
        lab = W.label_rasters()
        self.raster = lab[list(p["storeys"])]
        self.x0, self.y0 = W.X0, W.Y0
        self.nx, self.ny = self.raster.shape[1:]
        people = []
        for v in W.VICTIMS:
            if v["id"] in p["victims"]:
                f = p["storeys"].index(v["floor"])
                # body centre (torso + legs): the legs run 0.62 m toward the door from the torso
                people.append({"id": v["id"], "x": v["x"] - 0.2, "y": -v["z"], "floor": f, "buried": True})
        self.truth = {"interior": [W.SCN["door"], W.SCN["end"], -W.SCN["half"], W.SCN["half"]],
                      "people": people, "robot_spawn": [*p["start"], 0.0], "door": None}


def v3_world_boxes(seed):
    """Stands in for geometry.world_boxes: one 'person' box per survivor (around torso, head and legs)."""
    p = V3Labels.part
    out = []
    for v in W.VICTIMS:
        if v["id"] in p["victims"]:
            x0, x1, y0, y1 = v["x"] - 0.62, v["x"] + 0.18, -v["z"] - 0.2, -v["z"] + 0.2
            out.append((np.array([(x0 + x1) / 2, (y0 + y1) / 2, 0.38]), np.array([(x1 - x0) / 2, (y1 - y0) / 2, 0.38]),
                        np.eye(3), "person"))
    return tuple(out), None


class V3Bridge:
    """Answers the brain's bridge calls (gz_mission.GzClient protocol) from the v3 building."""

    def __init__(self, storeys, seed=0):
        self.storeys = storeys
        self.rng = np.random.default_rng(seed)
        self._last = None          # (x, y, storey, yaw, top, bottom): a turn on the spot re-uses the scan, rotated
        self.n_cast = 0

    def ping(self):
        return {"ok": True, "sim_time": 0.0, "chase": False, "world": "v3 building (Python ray casting)"}

    def observe(self, pose):
        x, y, z, yaw = pose
        storey = self.storeys[int(round((z - BASE_Z) / SLAB))]
        L = self._last
        if L and abs(L[0] - x) < 1e-3 and abs(L[1] - y) < 1e-3 and L[2] == storey:
            d = yaw - L[3]
            c, s = math.cos(d), math.sin(d)
            rot = lambda p: np.c_[c * p[:, 0] + s * p[:, 1], -s * p[:, 0] + c * p[:, 1], p[:, 2]].astype(np.float32)  # noqa: E731
            top, bot = rot(L[4]), rot(L[5])
        else:
            top, bot = scan(x, y, storey, yaw, self.rng)
            self._last = (x, y, storey, yaw, top, bot)
            self.n_cast += 1
        return {"rgb": None, "top": top, "bottom": bot, "pose": [x, y, z, yaw]}

    def move(self, poses, dt=0.05, every=2):
        return []


def make_env_class(stamp_openings=False, min_stay=0.0, modelled_camera=True):
    import search_env
    from gz_mission import GzSearchEnv
    from search_env import SearchEnv

    search_env.BuildingLabels = V3Labels
    search_env.world_boxes = v3_world_boxes

    class V3SearchEnv(GzSearchEnv):
        def fly(self, to):
            """--min-stay S: after a flight, stay at least S s of mission time on the new floor (the brain's own
            hysteresis is 90 s; in v3 it ping-pongs, see README Check 4)."""
            last = max((e[1] for e in self.events if e[0] == "floor"), default=-1e9)
            if self.t - last < min_stay:
                return False
            return super().fly(to)

        def update_structure(self):
            """--stamp-openings: an opening found from below (exact, Check 3) is a DROP on the floor above in the
            robot's own map, whatever TravNet says from up there (it calls holes free at 2-4 m, Check 2)."""
            super().update_structure()
            if stamp_openings:
                for o in self.openings:
                    self.known[1][o["mask"]] = 3          # DROP

        @property
        def hole_xy(self):
            """The opening the robot is flying through: the one nearest its last point on the other floor (the
            Gazebo brain assumed one opening and used the first)."""
            if not self.openings:
                return (np.nan, np.nan)
            other = [(x, y) for f, x, y, _ in self.trail if f != self.floor]
            x, y = other[-1] if other else (self.x, self.y)
            o = min(self.openings, key=lambda o: math.hypot(o["cx"] - x, o["cy"] - y))
            return (o["cx"], o["cy"])

        def _camera(self, obs, yaw):
            """modelled_camera: no rendered frame, the brain's measured detector model decides what the camera
            reports. Otherwise (v31_live.py) the real detector runs on the rendered v3.1 frame (GzSearchEnv)."""
            if not modelled_camera:
                return GzSearchEnv._camera(self, obs, yaw)
            SearchEnv.camera_frame(self, obs["pose"][3])
            for ev in self.events[len(getattr(self, "_logged", [])):]:
                if ev[0] == "confirmed":
                    self.log(f"  t={ev[1]:5.0f}s SURVIVOR CONFIRMED at ({ev[2].pos[0]:.1f}, {ev[2].pos[1]:.1f}) floor {ev[2].floor}")
                elif ev[0] in ("opening", "floor", "no_landing", "opening_not_clear"):
                    self.log(f"  t={ev[1]:5.0f}s {ev[0]} {ev[2] if ev[0] != 'opening' else (round(ev[2]['cx'], 2), round(ev[2]['cy'], 2))}")
            self._logged = list(self.events)

    return V3SearchEnv


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--part", choices=list(PARTS), default="upper")
    ap.add_argument("--policy", default="ai_search")
    ap.add_argument("--noise", type=float, default=1.0, help="x the v3.1 motion / LiDAR noise (realism.py)")
    ap.add_argument("--no-slam", action="store_true")
    ap.add_argument("--fpr", type=float, default=None,
                    help="detector false alarms per frame (default: measured on v3 frames, check_person.py)")
    ap.add_argument("--max-decisions", type=int, default=300)
    ap.add_argument("--seed", type=int, default=0, help="noise seed")
    ap.add_argument("--stamp-openings", action="store_true",
                    help="mark openings found from below as DROP on the floor above (README item 6)")
    ap.add_argument("--min-stay", type=float, default=0.0, help="s of mission time on a floor before flying back")
    a = ap.parse_args()
    sys.stdout.reconfigure(encoding="utf-8")

    import onnxruntime as ort

    from bench_search import POLICIES
    from report import insarag
    from search_env import BUDGET

    part = PARTS[a.part]
    V3Labels.part = part
    Env = make_env_class(a.stamp_openings, a.min_stay)
    trav = ort.InferenceSession(str(ROOT / "outputs" / "trav_v1" / "onnx" / "travnet.onnx"), providers=["CPUExecutionProvider"])
    lines = []

    def log(*m):
        s = " ".join(str(x) for x in m)
        print(s, flush=True)
        lines.append(s)

    bridge = V3Bridge(part["storeys"], a.seed)
    log(f"v3 building, storeys {part['storeys']} (brain floors 0/1), survivors {part['victims']}, policy {a.policy}, "
        f"near wall for sensors: {W.NEAR_WALL}, openings stamped as drop above: {a.stamp_openings}")
    env = Env(1000 + a.seed, bridge, None, trav, 0.8, log, start="spawn", noise=a.noise, slam=not a.no_slam)
    fpr = a.fpr
    if fpr is None:
        pc = OUT / "person_check.json"
        fpr = json.loads(pc.read_text())["v4 (Gazebo)"]["0.8"]["frame_fpr"] if pc.exists() else env.model["fpr"]
    env.model["fpr"] = fpr
    log(f"detector model: recall by distance {env.model['recall']}, false alarms {fpr:.3f}/frame")
    env.loglines = lines
    pol = POLICIES[a.policy]()
    t_wall, t_start, complete = time.time(), dt.datetime.now(), False
    n, still, last = 0, 0, (env.x, env.y, env.floor)
    while env.t < BUDGET and n < a.max_decisions:
        t0 = env.t
        if not pol.act(env):
            log(f"policy finished the search at t={env.t:.0f}s")
            complete = True
            break
        log(f"t={t0:4.0f}s {getattr(pol, 'last', '')}")
        n += 1
        moved = env.floor != last[2] or math.hypot(env.x - last[0], env.y - last[1]) > 0.05
        still = 0 if moved else still + 1
        last = (env.x, env.y, env.floor)
        if still >= 15:
            log(f"robot has not moved for 15 decisions at ({env.x:.1f}, {env.y:.1f}): mission ended")
            break
    s = env.score()
    pe = np.array(env.pose_err or [0.0])
    s.update({"part": a.part, "storeys": part["storeys"], "policy": a.policy, "decisions": n,
              "observations": env.n_obs, "scans_cast": bridge.n_cast, "wall_time_s": time.time() - t_wall,
              "pose_err_mean_m": float(pe.mean()), "pose_err_max_m": float(pe.max()), "detector_fpr": fpr,
              "near_wall_for_sensors": W.NEAR_WALL, "stamp_openings": a.stamp_openings, "min_stay_s": a.min_stay,
              "openings_found": [{k: round(float(o[k]), 2) for k in ("x0", "x1", "y0", "y1")} for o in env.openings]})
    log(f"RESULT v3 {a.part}: found {s['found']}/{s['survivors']}, false confirmations {s['false_confirmations']}, "
        f"unsafe steps {s['unsafe_steps']}, mission {s['time']:.0f}s, {s['distance']:.0f} m, floor changes "
        f"{s['floor_changes']}, openings {s['openings_found']}, position error mean {s['pose_err_mean_m'] * 100:.0f} cm / "
        f"max {s['pose_err_max_m'] * 100:.0f} cm, {s['wall_time_s'] / 60:.1f} min wall time")
    rep = insarag(env, s, t_start, complete)
    log("INSARAG-style report:\n  " + "\n  ".join(rep))
    s["log"] = lines
    tag = f"{a.part}{'_nearwall' if W.NEAR_WALL else ''}{'_stamp' if a.stamp_openings else ''}{f'_stay{a.min_stay:g}' if a.min_stay else ''}{'' if a.seed == 0 else f'_s{a.seed}'}"
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / f"mission_{tag}.json").write_text(json.dumps(s, indent=1, default=float))
    (OUT / f"mission_{tag}_report.txt").write_text("\n".join(rep) + "\n", encoding="utf-8")
    plot(env, part, OUT / f"mission_{tag}.png")
    print("->", OUT / f"mission_{tag}.json")


def plot(env, part, path):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Rectangle

    cmap = ListedColormap(["#ffffff", "#e9efe6", "#f2c14e", "#555555", "#d1495b"])
    fig, ax = plt.subplots(2, 2, figsize=(16, 6))
    ext = [env.x0, env.x0 + env.nx * 0.1, env.y0, env.y0 + env.ny * 0.1]
    for f in (0, 1):
        for c, (grid, title) in enumerate(((env.known[f], "robot's own map (TravNet)"), (env.T[f], "truth"))):
            a = ax[f, c]
            a.imshow((grid + 1).T, origin="lower", cmap=cmap, vmin=0, vmax=4, extent=ext)
            tr = np.array([(x, y) for fl, x, y, _ in env.trail if fl == f])
            if len(tr):
                a.plot(tr[:, 0], tr[:, 1], color="#2a78d6", lw=1.4)
            for q in env.people:
                if q["floor"] == f:
                    a.plot(q["x"], q["y"], "*", ms=14, color="#d1495b", mec="k")
            for k in env.tracks:
                if k.floor == f and k.confirmed:
                    a.plot(*k.pos, "o", ms=12, mfc="none", mec="#1b9e3e", mew=2.5)
            for o in env.openings:
                a.add_patch(Rectangle((o["x0"], o["y0"]), o["x1"] - o["x0"], o["y1"] - o["y0"], fill=False, ec="#2ca02c", lw=1.5))
            a.set_xlim(-8.5, 9.5)
            a.set_ylim(-2.5, 2.5)
            a.set_title(f"v3 storey {part['storeys'][f]}: {title}; path blue, survivors *, confirmed o, openings green", fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=90)


if __name__ == "__main__":
    main()
