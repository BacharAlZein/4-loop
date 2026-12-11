"""Capture an auto-labelled dataset from a running building world (Gazebo Harmonic, WSL).

The robot is teleported to random poses instead of driven, so one world gives hundreds of
viewpoints in minutes. About half the poses look towards a survivor (1-7 m away, up to +-40 deg
off-centre, so many are partly in view or hidden behind debris); the rest are random.

Per sample i it writes, under --out:
    images/{i:05d}.png     RGB 640 x 360 from the front camera
    labels/{i:05d}.json    person boxes (from the bounding-box camera: visible part only),
                           robot pose (ground truth), floor, nearest survivor and its distance
    lidar/{i:05d}.npz      top and bottom clouds in the robot frame (float16 x, y, z, intensity)

    python3 tools/capture_dataset.py --world worlds/building_s3 --n 300 --out ../data/sim_gz/s3
"""

from __future__ import annotations

import argparse
import json
import math
import random
import struct
import threading
import time
import zlib
from pathlib import Path

import numpy as np
from gz.msgs10.annotated_axis_aligned_2d_box_v_pb2 import AnnotatedAxisAligned2DBox_V
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.image_pb2 import Image
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node

from check_sensors import cloud_to_xyzi

LIDAR_Z = 0.1065          # both Airy mounts, above / below the chassis centre (model.sdf)
BASE_Z = 0.30             # chassis centre above the floor in ground configuration
SLAB = 3.2                # floor-1 surface height (make_world.py: FLOOR_H + SLAB_T)


def write_png(path: Path, rgb: np.ndarray):
    """Minimal PNG writer (no Pillow needed in WSL)."""
    h, w, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[r].tobytes() for r in range(h))

    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                     + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


def to_base(pts: np.ndarray, which: str) -> np.ndarray:
    """Sensor frame -> robot frame. The bottom Airy is rolled 180 deg about x."""
    p = pts.copy()
    if which == "bottom":
        p[:, 1] *= -1
        p[:, 2] *= -1
        p[:, 2] -= LIDAR_Z
    else:
        p[:, 2] += LIDAR_Z
    return p


class Robot:
    def __init__(self, world: str):
        self.node = Node()
        self.lock = threading.Lock()
        self.last = {}
        self.stamp = {}
        self.world = world
        for topic, typ in (("/camera", Image), ("/camera_boxes", AnnotatedAxisAligned2DBox_V),
                           ("/lidar_top/points", PointCloudPacked), ("/lidar_bottom/points", PointCloudPacked),
                           ("/ground_truth", Odometry)):
            self.node.subscribe(typ, topic, self._keep(topic))

    def _keep(self, topic):
        def cb(msg):
            t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nsec
            with self.lock:
                self.last[topic] = msg
                self.stamp[topic] = t
        return cb

    def sim_time(self):
        with self.lock:
            return max(self.stamp.values()) if self.stamp else 0.0

    def teleport(self, x, y, z, yaw):
        req = Pose()
        req.name = "morphobot"
        req.position.x, req.position.y, req.position.z = x, y, z
        req.orientation.w, req.orientation.z = math.cos(yaw / 2), math.sin(yaw / 2)
        ok, _ = self.node.request(f"/world/{self.world}/set_pose", req, Pose, Boolean, 2000)
        return ok

    def fresh(self, after: float, timeout=8.0):
        """Wait until every sensor has a message stamped after `after` (sim seconds) and return them."""
        need = ("/camera", "/camera_boxes", "/lidar_top/points", "/lidar_bottom/points", "/ground_truth")
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self.lock:
                if all(self.stamp.get(k, -1) > after for k in need):
                    return {k: self.last[k] for k in need}
            time.sleep(0.02)
        return None


def free_spot(rng, truth, floor):
    """Random robot position on `floor` that keeps clear of the walls and the big obstacles."""
    x0, x1, y0, y1 = truth["interior"]
    for _ in range(200):
        x, y = rng.uniform(x0 + 0.6, x1 - 0.6), rng.uniform(y0 + 0.6, y1 - 0.6)
        if ok_spot(x, y, truth, floor):
            return x, y
    return None


def ok_spot(x, y, truth, floor):
    x0, x1, y0, y1 = truth["interior"]
    if not (x0 + 0.5 < x < x1 - 0.5 and y0 + 0.5 < y < y1 - 0.5):
        return False
    for p in truth["partitions"]:
        if p["floor"] == floor and abs(x - p["x"]) < 0.55 and not (p["door_y0"] + 0.4 < y < p["door_y1"] - 0.4):
            return False
    if floor == 0:
        if abs(x - truth["beam"]["x"]) < 0.5 or math.hypot(x - truth["pile"]["x"], y - truth["pile"]["y"]) < 1.6 \
                or math.hypot(x - truth["tilted_slab"]["x"], y - truth["tilted_slab"]["y"]) < 1.6:
            return False
    else:
        h = truth["hole"]
        if h["x0"] - 0.6 < x < h["x1"] + 0.6 and h["y0"] - 0.6 < y < h["y1"] + 0.6:
            return False
    for q in truth["people"]:
        if q["floor"] == floor and math.hypot(x - q["x"], y - q["y"]) < 1.0:
            return False
    return True


def sample_pose(rng, truth):
    people = truth["people"]
    if people and rng.random() < 0.55:
        q = rng.choice(people)
        f = q["floor"]
        for _ in range(100):
            d, bearing = rng.uniform(1.2, 7.0), rng.uniform(-math.pi, math.pi)
            x, y = q["x"] + d * math.cos(bearing), q["y"] + d * math.sin(bearing)
            if ok_spot(x, y, truth, f):
                yaw = math.atan2(q["y"] - y, q["x"] - x) + rng.uniform(-0.7, 0.7)
                return x, y, f, yaw, "person"
    f = rng.choice([0, 0, 1])
    spot = free_spot(rng, truth, f)
    if spot is None:
        return None
    return spot[0], spot[1], f, rng.uniform(-math.pi, math.pi), "random"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", required=True, help="path without extension, e.g. worlds/building_s3")
    ap.add_argument("--n", type=int, default=300)
    ap.add_argument("--out", required=True)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    truth = json.loads(Path(a.world + ".json").read_text())
    out = Path(a.out)
    for d in ("images", "labels", "lidar"):
        (out / d).mkdir(parents=True, exist_ok=True)
    rng = random.Random(a.seed * 1000 + truth["seed"])
    bot = Robot("building")
    t_wait = time.time()
    while bot.sim_time() == 0.0 and time.time() - t_wait < 60:
        time.sleep(0.2)
    print("sensors live, capturing", a.n, "samples")

    done = n_pos = fails = 0
    t0 = time.time()
    while done < a.n:
        if fails >= 15:
            print(f"giving up after {fails} failures in a row (simulator stalled?) with {done} samples")
            raise SystemExit(2)
        s = sample_pose(rng, truth)
        if s is None:
            continue
        x, y, f, yaw, why = s
        z = f * SLAB + BASE_Z + 0.01
        before = bot.sim_time()
        if not bot.teleport(x, y, z, yaw):
            print("set_pose failed; is the world running?")
            fails += 1
            time.sleep(1)
            continue
        # let the robot settle and the sensors render two fresh frames after the jump
        first = bot.fresh(before + 0.05)
        msgs = bot.fresh(bot.sim_time() + 0.05) if first else None
        if msgs is None:
            print("timeout waiting for sensors")
            fails += 1
            continue
        fails = 0
        gt = msgs["/ground_truth"].pose
        if math.hypot(gt.position.x - x, gt.position.y - y) > 0.15 or abs(gt.position.z - (z - 0.01)) > 0.1:
            continue          # robot bumped into something on arrival: skip this pose
        cam = msgs["/camera"]
        rgb = np.frombuffer(cam.data, np.uint8).reshape(cam.height, cam.width, -1)[:, :, :3]
        boxes = [{"label": int(b.label),
                  "xyxy": [round(b.box.min_corner.x, 1), round(b.box.min_corner.y, 1),
                           round(b.box.max_corner.x, 1), round(b.box.max_corner.y, 1)]}
                 for b in msgs["/camera_boxes"].annotated_box]
        boxes = [b for b in boxes if (b["xyxy"][2] - b["xyxy"][0]) * (b["xyxy"][3] - b["xyxy"][1]) >= 16]
        top = to_base(cloud_to_xyzi(msgs["/lidar_top/points"]), "top")
        bottom = to_base(cloud_to_xyzi(msgs["/lidar_bottom/points"]), "bottom")
        near = sorted((math.hypot(q["x"] - gt.position.x, q["y"] - gt.position.y), q["id"])
                      for q in truth["people"] if q["floor"] == f)
        name = f"{done:05d}"
        write_png(out / "images" / f"{name}.png", rgb)
        np.savez_compressed(out / "lidar" / f"{name}.npz", top=top.astype(np.float16), bottom=bottom.astype(np.float16))
        (out / "labels" / f"{name}.json").write_text(json.dumps({
            "world_seed": truth["seed"], "floor": f, "aim": why,
            "pose": [round(gt.position.x, 3), round(gt.position.y, 3), round(gt.position.z, 3), round(yaw, 3)],
            "boxes": boxes, "nearest_person": ({"id": near[0][1], "dist": round(near[0][0], 2)} if near else None)}))
        done += 1
        n_pos += any(b["label"] == 1 for b in boxes)
        if done % 25 == 0 or done == a.n:
            print(f"  {done}/{a.n}  with a person in view: {n_pos}  ({(time.time() - t0) / done:.2f} s/sample)")
    print("done:", out)


if __name__ == "__main__":
    main()
