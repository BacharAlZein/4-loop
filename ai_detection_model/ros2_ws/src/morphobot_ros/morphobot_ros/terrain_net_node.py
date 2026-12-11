"""TerrainNet node (Raspberry Pi 5, ONNX Runtime): /camera/image_raw -> /terrain/p_impassable.

Publishes the calibrated per-frame P(impassable); temporal gating happens in the stack node so that every consumer
sees the same gate state.  Parameters: `int8` (default true: the INT8 graph, fastest on the Pi's CPU) or an explicit
`onnx` path.  With a Hailo-8L AI HAT+, compile the same ONNX with the Hailo Dataflow Compiler instead.
"""

import os
import sys
from pathlib import Path

import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32

REPO = Path(os.environ.get("MORPHOBOT_REPO", Path(__file__).resolve().parents[4]))  # repo root
sys.path.insert(0, str(REPO))
from morphobot.perception.terrain_net import TerrainNet, default_onnx  # noqa: E402


class TerrainNetNode(Node):
    def __init__(self):
        super().__init__("terrain_net")
        int8 = bool(self.declare_parameter("int8", True).value)
        path = self.declare_parameter("onnx", "").value or str(default_onnx(int8=int8))
        self.net = TerrainNet(path)
        self.bridge = CvBridge()
        self.pub = self.create_publisher(Float32, "/terrain/p_impassable", 10)
        self.create_subscription(Image, "/camera/image_raw", self._cb, 2)
        self.get_logger().info(f"TerrainNet loaded: {path} ({self.net.session.get_providers()[0]})")

    def _cb(self, msg):
        rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
        self.pub.publish(Float32(data=self.net(rgb)))


def main():
    rclpy.init()
    rclpy.spin(TerrainNetNode())
    rclpy.shutdown()
