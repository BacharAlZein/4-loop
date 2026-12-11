"""morphobot stack node (runs on the Raspberry Pi 5).

Wraps morphobot.system.MorphobotStack -- the exact code validated in the Python
simulator -- in ROS 2.  Latest-value subscriptions are fused at a fixed 10 Hz
(the T-mini Plus scan rate).

Subscribes                                   Publishes
  /scan_top      sensor_msgs/LaserScan         /morphobot/cmd_mode      std_msgs/String  (drive|crouch|crawl|wheelie|fly)
  /scan_front    sensor_msgs/LaserScan         /cmd_vel                 geometry_msgs/Twist
  /odom          nav_msgs/Odometry (wheels)    /morphobot/cmd_altitude  std_msgs/Float32 (absolute, m)
  /imu           sensor_msgs/Imu (FC attitude) /morphobot/state         std_msgs/String  (JSON telemetry)
  /baro/altitude std_msgs/Float32              /morphobot/map_cloud     sensor_msgs/PointCloud2 (occupied voxels, 1 Hz)
  /gnss/enu      geometry_msgs/PointStamped    /morphobot/heatmap/L{k}/{traversability,mode_map,clearance}
  /terrain/p_impassable  std_msgs/Float32                               nav_msgs/OccupancyGrid (0.2 Hz)
  /person/p_person       std_msgs/Float32      /morphobot/plan          nav_msgs/Path (0.2 Hz)
  /morphobot/robot_status std_msgs/String (JSON from the mode executor: mode, settled, flying, battery, speed)

NOTE: written against ROS 2 Humble/Jazzy APIs; it has not been run on the
robot yet (no ROS installation on the development PC).  The algorithms it
calls are covered by tests/ and the closed-loop simulator.
"""

from __future__ import annotations

import json
import os
import sys
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path as PathMsg
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan, PointCloud2, PointField
from std_msgs.msg import Float32, Header, String

REPO = Path(os.environ.get("MORPHOBOT_REPO", Path(__file__).resolve().parents[4]))  # repo root
sys.path.insert(0, str(REPO))
from morphobot.config import load_config  # noqa: E402
from morphobot.sim.sensors import LaserScan as Scan, OdomReading  # noqa: E402
from morphobot.system import MorphobotStack  # noqa: E402


def _quat_to_rpy(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def _to_scan(msg: LaserScan, frame: str) -> Scan:
    n = len(msg.ranges)
    ang = msg.angle_min + np.arange(n) * msg.angle_increment
    r = np.asarray(msg.ranges, float)
    r[(r < msg.range_min) | (r > msg.range_max) | ~np.isfinite(r)] = np.inf
    return Scan(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, frame, np.mod(ang, 2 * np.pi), r)


class StackNode(Node):
    def __init__(self):
        super().__init__("morphobot_stack")
        cfg_path = self.declare_parameter("config", str(REPO / "configs" / "morphobot.yaml")).value
        self.cfg = load_config(cfg_path)
        x0, y0 = self.cfg.mission.start
        self.stack = MorphobotStack(self.cfg, x0, y0, 0.0)
        self.latest = {}
        self.prev_odom = None
        self.t = 0.0
        self.tick = 0

        sub = self.create_subscription
        sub(LaserScan, "/scan_top", lambda m: self.latest.__setitem__("top", _to_scan(m, "lidar_top")), 10)
        sub(LaserScan, "/scan_front", lambda m: self.latest.__setitem__("front", _to_scan(m, "lidar_front")), 10)
        sub(Odometry, "/odom", self._odom, 20)
        sub(Imu, "/imu", lambda m: self.latest.__setitem__("rpy", _quat_to_rpy(m.orientation)), 50)
        sub(Float32, "/baro/altitude", lambda m: self.latest.__setitem__("baro", m.data), 10)
        sub(PointStamped, "/gnss/enu", lambda m: self.latest.__setitem__("gnss", (m.point.x, m.point.y, self.t)), 5)
        sub(Float32, "/terrain/p_impassable", lambda m: self.latest.__setitem__("p_imp", m.data), 30)
        sub(Float32, "/person/p_person", lambda m: self.latest.__setitem__("p_person", m.data), 30)
        sub(String, "/morphobot/robot_status", lambda m: self.latest.__setitem__("status", json.loads(m.data)), 10)

        pub = self.create_publisher
        self.pub_mode = pub(String, "/morphobot/cmd_mode", 10)
        self.pub_vel = pub(Twist, "/cmd_vel", 10)
        self.pub_alt = pub(Float32, "/morphobot/cmd_altitude", 10)
        self.pub_state = pub(String, "/morphobot/state", 10)
        self.pub_cloud = pub(PointCloud2, "/morphobot/map_cloud", 1)
        self.pub_plan = pub(PathMsg, "/morphobot/plan", 1)
        self.pub_grids = {}
        self.create_timer(1.0 / self.cfg.sensors.lidar.rate_hz, self._step)

    def _odom(self, m: Odometry):
        p = m.pose.pose.position
        _, _, yaw = _quat_to_rpy(m.pose.pose.orientation)
        if self.prev_odom is not None:
            x0, y0, yaw0 = self.prev_odom
            ds = np.cos(yaw0) * (p.x - x0) + np.sin(yaw0) * (p.y - y0)
            acc = self.latest.get("odom_acc", (0.0, 0.0))
            self.latest["odom_acc"] = (acc[0] + ds, acc[1] + np.arctan2(np.sin(yaw - yaw0), np.cos(yaw - yaw0)))
        self.prev_odom = (p.x, p.y, yaw)

    def _step(self):
        if "top" not in self.latest or "front" not in self.latest:
            return
        dt = 1.0 / self.cfg.sensors.lidar.rate_hz
        self.t += dt
        st = self.latest.get("status", {})
        roll, pitch, _ = self.latest.get("rpy", (0.0, 0.0, 0.0))
        ds, dyaw = self.latest.pop("odom_acc", (0.0, 0.0))
        flying = bool(st.get("flying", False))
        mode = st.get("mode", "drive")
        odom = OdomReading(self.t, 0.0 if flying else ds, dyaw, roll, pitch,
                           "none" if flying else ("legs" if mode == "crawl" else "wheels"))
        gnss = self.latest.get("gnss")
        gnss_xy = np.array(gnss[:2]) if gnss and self.t - gnss[2] < 1.0 else None
        cmd, tel, dec = self.stack.step(
            self.t, dt, top_scan=self.latest["top"], front_scan=self.latest["front"], odom=odom,
            baro=self.latest.get("baro", self.stack.alt.z), gnss=gnss_xy,
            p_imp_raw=None if flying or not st.get("settled", True) else self.latest.get("p_imp"),
            p_person_raw=self.latest.get("p_person", 0.0), robot_mode=mode, settled=bool(st.get("settled", True)),
            flying=flying, battery_frac=float(st.get("battery_frac", 1.0)), speed=float(st.get("speed", 0.0)))

        self.pub_mode.publish(String(data=cmd.mode))
        tw = Twist()
        tw.linear.x, tw.angular.z = float(cmd.v), float(cmd.yaw_rate)
        self.pub_vel.publish(tw)
        if cmd.z_target is not None:
            self.pub_alt.publish(Float32(data=float(cmd.z_target)))
        state = {k: (v if not isinstance(v, float) else round(v, 4)) for k, v in vars(tel).items()}
        state["nod"] = cmd.nod
        self.pub_state.publish(String(data=json.dumps(state, default=float)))

        self.tick += 1
        if self.tick % 10 == 0:
            self._publish_cloud()
        if self.tick % 50 == 0:
            self._publish_map_and_plan()

    def _header(self):
        return Header(stamp=self.get_clock().now().to_msg(), frame_id="map")

    def _publish_cloud(self):
        pts = self.stack.vm.occupied_points().astype(np.float32)
        msg = PointCloud2(header=self._header(), height=1, width=len(pts), is_dense=True, is_bigendian=False,
                          point_step=12, row_step=12 * len(pts),
                          fields=[PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                                  for i, n in enumerate("xyz")])
        msg.data = pts.tobytes()
        self.pub_cloud.publish(msg)

    def _grid(self, name, arr, L, scale):
        if name not in self.pub_grids:
            self.pub_grids[name] = self.create_publisher(OccupancyGrid, f"/morphobot/heatmap/{name}", 1)
        g = OccupancyGrid(header=self._header())
        g.info.resolution = float(L.res)
        g.info.width, g.info.height = arr.shape[0], arr.shape[1]
        g.info.origin.position.x, g.info.origin.position.y = float(L.origin[0]), float(L.origin[1])
        g.info.origin.position.z = float(L.base)
        v = np.where(np.isnan(arr), -1, np.clip(arr * scale, 0, 100)).astype(np.int8)
        g.data = v.T.flatten().tolist()     # row-major, x fastest
        self.pub_grids[name].publish(g)

    def _publish_map_and_plan(self):
        mlm = self.stack.build_map()
        for L in mlm.levels:
            self._grid(f"L{L.level}/traversability", 1 - np.where(np.isnan(L.elevation), np.nan, L.traversability), L, 100)
            self._grid(f"L{L.level}/mode_map", L.mode_map.astype(float), L, 20)
            self._grid(f"L{L.level}/clearance", np.clip(L.clearance, 0, 2), L, 50)
        goal = self.cfg.mission.goal
        plan, _ = self.stack.plan_to(goal[:2], goal[2])
        path = PathMsg(header=self._header())
        for x, y, z, _lvl, _mode in plan.points:
            ps = PoseStamped(header=path.header)
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = float(x), float(y), float(z)
            path.poses.append(ps)
        self.pub_plan.publish(path)
        self.get_logger().info(f"plan: {plan.schedule()}")


def main():
    rclpy.init()
    node = StackNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
