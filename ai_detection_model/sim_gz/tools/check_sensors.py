"""Listen to every robot sensor for a few seconds, report rates, and save one sample of each.

Run inside WSL while the world is running (run_sim.sh does both):
    python3 tools/check_sensors.py --secs 8 --out outputs/check

Saves: camera.ppm (RGB frame), lidar_top.npy / lidar_bottom.npy (N x 4: x, y, z, intensity in the
sensor frame), boxes.json (2-D person boxes from the labelling camera), summary.json.
Exit code 1 if any sensor sent nothing.
"""

from __future__ import annotations

import argparse
import json
import threading
import time
from pathlib import Path

import numpy as np
from gz.msgs10.annotated_axis_aligned_2d_box_v_pb2 import AnnotatedAxisAligned2DBox_V
from gz.msgs10.image_pb2 import Image
from gz.msgs10.imu_pb2 import IMU
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
from gz.transport13 import Node

_F32 = 7  # gz.msgs PointCloudPacked.Field.FLOAT32


def cloud_to_xyzi(msg: PointCloudPacked) -> np.ndarray:
    """Packed cloud -> (N, 4) float32 x, y, z, intensity; drops points with no return (inf / nan)."""
    n = msg.width * msg.height
    if n == 0:
        return np.zeros((0, 4), np.float32)
    raw = np.frombuffer(msg.data, np.uint8).reshape(n, msg.point_step)
    off = {f.name: f.offset for f in msg.field}
    cols = []
    for name in ("x", "y", "z", "intensity"):
        o = off.get(name)
        cols.append(raw[:, o:o + 4].copy().view(np.float32)[:, 0] if o is not None else np.zeros(n, np.float32))
    pts = np.stack(cols, 1)
    return pts[np.isfinite(pts[:, :3]).all(1)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--secs", type=float, default=8.0)
    ap.add_argument("--out", default="outputs/check")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)

    lock = threading.Lock()
    count = {k: 0 for k in ("camera", "camera_boxes", "lidar_top", "lidar_bottom", "imu", "odom", "ground_truth")}
    last = {}

    def keep(name):
        def cb(msg):
            with lock:
                count[name] += 1
                last[name] = msg
        return cb

    node = Node()
    subs = [("/camera", Image), ("/camera_boxes", AnnotatedAxisAligned2DBox_V),
            ("/lidar_top/points", PointCloudPacked), ("/lidar_bottom/points", PointCloudPacked),
            ("/imu", IMU), ("/odom", Odometry), ("/ground_truth", Odometry)]
    for topic, typ in subs:
        name = topic.strip("/").split("/")[0]
        if not node.subscribe(typ, topic, keep(name)):
            print(f"could not subscribe to {topic}")

    time.sleep(a.secs)
    with lock:
        snap = dict(last)
        rates = {k: round(v / a.secs, 1) for k, v in count.items()}

    summary = {"rates_hz": rates}
    if "camera" in snap:
        m = snap["camera"]
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[:, :, :3]
        with open(out / "camera.ppm", "wb") as f:
            f.write(f"P6 {m.width} {m.height} 255\n".encode() + img.tobytes())
        summary["camera"] = {"w": m.width, "h": m.height, "mean_rgb": [round(float(v), 1) for v in img.reshape(-1, 3).mean(0)]}
    for name in ("lidar_top", "lidar_bottom"):
        if name in snap:
            pts = cloud_to_xyzi(snap[name])
            np.save(out / f"{name}.npy", pts)
            r = np.linalg.norm(pts[:, :3], axis=1) if len(pts) else np.zeros(1)
            summary[name] = {"points": int(len(pts)), "of": int(snap[name].width * snap[name].height),
                             "range_m": [round(float(r.min()), 2), round(float(np.median(r)), 2), round(float(r.max()), 2)]}
    if "camera_boxes" in snap:
        boxes = [{"label": b.label, "x0": b.box.min_corner.x, "y0": b.box.min_corner.y,
                  "x1": b.box.max_corner.x, "y1": b.box.max_corner.y} for b in snap["camera_boxes"].annotated_box]
        (out / "boxes.json").write_text(json.dumps(boxes, indent=1))
        summary["person_boxes_in_view"] = len(boxes)
    if "ground_truth" in snap:
        p = snap["ground_truth"].pose.position
        summary["robot_xyz"] = [round(p.x, 3), round(p.y, 3), round(p.z, 3)]
    (out / "summary.json").write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary, indent=1))
    missing = [k for k, v in count.items() if v == 0]
    if missing:
        print("NO DATA from:", ", ".join(missing))
        raise SystemExit(1)


if __name__ == "__main__":
    main()
