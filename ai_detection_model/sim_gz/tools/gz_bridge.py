"""Sensor bridge (WSL side): lets the AI brain on Windows observe the Gazebo world from any robot pose.

The brain sends one JSON line per request; the bridge answers with one JSON header line and raw bytes:

    {"cmd": "observe", "pose": [x, y, z, yaw]}  -> teleport the robot, wait for fresh sensors, reply
        header {"ok": true, "pose": [x, y, z, yaw] (ground truth), "w": 640, "h": 360, "n_top": N, "n_bottom": M}
        then   RGB uint8 h*w*3, top cloud float32 N*3, bottom cloud float32 M*3 (robot frame, as in the dataset)
    {"cmd": "ping"}                              -> {"ok": true, "sim_time": t, "chase": bool}
    {"cmd": "move", "poses": [[x, y, z, yaw], ...], "dt": 0.05, "every": 2,
     "parts": [[[name, x, y, z, qw, qx, qy, qz], ...], ...]   (optional, one list per pose)}
        -> step the robot through the poses (dt seconds apart, wall clock) so the motion looks continuous in
           the Gazebo view; with the demo world (tools/make_demo_world.py) every `every`-th step also grabs
           the 3-D follow camera. Reply header {"ok": true, "n": N, "w": 640, "h": 360} then N RGB frames.
           "parts" also poses the real-robot (v1.6) part models of the demo world in the same step; they are
           invisible to the robot's own camera and LiDARs (visibility flags), so the AI's input is unchanged.

Motion is kinematic (teleport between sensing points every 0.5 m, like the dataset capture), so the mission
tests perception and search decisions with real rendered sensors; wheel/terrain dynamics are out of scope.
"move" only animates the path the brain already planned, for viewing; it adds no sensing.

    python3 tools/gz_bridge.py --port 5599       (started by run_mission_sim.sh)
"""

from __future__ import annotations

import argparse
import json
import math
import socket
import time

import numpy as np
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_v_pb2 import Pose_V

from capture_dataset import Robot, to_base
from check_sensors import cloud_to_xyzi

CHASE = "/chase_camera"


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def has_chase(bot: Robot) -> bool:
    with bot.lock:
        return CHASE in bot.stamp


def chase_after(bot: Robot, after: float, timeout=0.6):
    """The first follow-camera frame rendered after sim time `after` (None if it does not come in time)."""
    t0 = time.time()
    while time.time() - t0 < timeout:
        with bot.lock:
            if bot.stamp.get(CHASE, -1) > after:
                m = bot.last[CHASE]
                return np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[:, :, :3]
        time.sleep(0.01)
    return None


def set_parts(bot: Robot, parts):
    req = Pose_V()
    for name, x, y, z, qw, qx, qy, qz in parts:
        p = req.pose.add()
        p.name = name
        p.position.x, p.position.y, p.position.z = x, y, z
        p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z = qw, qx, qy, qz
    ok, _ = bot.node.request(f"/world/{bot.world}/set_pose_vector", req, Pose_V, Boolean, 2000)
    return ok


def move(bot: Robot, poses, dt=0.05, every=2, parts=None):
    frames = []
    grab = has_chase(bot)
    for k, (x, y, z, yaw) in enumerate(poses):
        t0 = time.time()
        before = bot.sim_time()
        bot.teleport(x, y, z, yaw)
        if parts:
            set_parts(bot, parts[k])
        if grab and (k % every == every - 1 or k == len(poses) - 1):
            img = chase_after(bot, before + 0.01)
            if img is not None:
                frames.append(np.ascontiguousarray(img))
        rest = dt - (time.time() - t0)
        if rest > 0:
            time.sleep(rest)
    return frames


def observe(bot: Robot, pose):
    x, y, z, yaw = pose
    for _ in range(3):
        before = bot.sim_time()
        if not bot.teleport(x, y, z, yaw):
            time.sleep(0.5)
            continue
        first = bot.fresh(before + 0.05)
        msgs = bot.fresh(bot.sim_time() + 0.05) if first else None
        if msgs is not None:
            break
    else:
        return None
    cam = msgs["/camera"]
    rgb = np.frombuffer(cam.data, np.uint8).reshape(cam.height, cam.width, -1)[:, :, :3]
    top = to_base(cloud_to_xyzi(msgs["/lidar_top/points"]), "top")[:, :3].astype(np.float32)
    bot_ = to_base(cloud_to_xyzi(msgs["/lidar_bottom/points"]), "bottom")[:, :3].astype(np.float32)
    g = msgs["/ground_truth"].pose
    head = {"ok": True, "pose": [g.position.x, g.position.y, g.position.z, yaw_of(g.orientation)],
            "w": int(cam.width), "h": int(cam.height), "n_top": len(top), "n_bottom": len(bot_)}
    return head, np.ascontiguousarray(rgb).tobytes() + top.tobytes() + bot_.tobytes()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=5599)
    ap.add_argument("--world", default="building")
    a = ap.parse_args()
    bot = Robot(a.world)
    bot.node.subscribe(Image, CHASE, bot._keep(CHASE))       # only published by the demo world
    t0 = time.time()
    while bot.sim_time() == 0.0 and time.time() - t0 < 90:
        time.sleep(0.2)
    time.sleep(1.0)
    srv = socket.create_server(("0.0.0.0", a.port), reuse_port=False)
    print(f"bridge ready on port {a.port} (sim time {bot.sim_time():.1f} s, "
          f"follow camera {'on' if has_chase(bot) else 'off'})", flush=True)
    while True:
        conn, addr = srv.accept()
        print("brain connected from", addr, flush=True)
        f = conn.makefile("rwb")
        try:
            for line in f:
                req = json.loads(line)
                if req.get("cmd") == "ping":
                    f.write((json.dumps({"ok": True, "sim_time": bot.sim_time(), "chase": has_chase(bot)}) + "\n").encode())
                elif req.get("cmd") == "move":
                    frames = move(bot, req["poses"], float(req.get("dt", 0.05)), int(req.get("every", 2)),
                                  req.get("parts"))
                    h, w = frames[0].shape[:2] if frames else (0, 0)
                    f.write((json.dumps({"ok": True, "n": len(frames), "w": w, "h": h}) + "\n").encode())
                    for fr in frames:
                        f.write(fr.tobytes())
                elif req.get("cmd") == "observe":
                    r = observe(bot, req["pose"])
                    if r is None:
                        f.write(b'{"ok": false}\n')
                    else:
                        f.write((json.dumps(r[0]) + "\n").encode())
                        f.write(r[1])
                else:
                    f.write(b'{"ok": false, "error": "unknown cmd"}\n')
                f.flush()
        except (ConnectionError, OSError) as exc:
            print("connection closed:", exc, flush=True)
        finally:
            conn.close()


if __name__ == "__main__":
    main()
