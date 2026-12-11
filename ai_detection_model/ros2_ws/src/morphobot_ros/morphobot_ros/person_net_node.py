"""Survivor detector node (Raspberry Pi 5): /camera/image_raw -> /person/p_person (+ /person/detection JSON).

Backend "auto" = the exported ONNX detector (src/export_person_onnx.py) under ONNX Runtime with NumPy
post-processing; parameter `int8` selects the INT8 graph.  "torchvision" and "jetson" remain available.
"""

import json
import os
import sys
from pathlib import Path

import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String

REPO = Path(os.environ.get("MORPHOBOT_REPO", Path(__file__).resolve().parents[4]))  # repo root
sys.path.insert(0, str(REPO))
from morphobot.perception.person_net import PersonNet  # noqa: E402
from PIL import Image as PILImage  # noqa: E402


class PersonNetNode(Node):
    def __init__(self):
        super().__init__("person_net")
        self.net = PersonNet(self.declare_parameter("backend", "auto").value,
                             int8=bool(self.declare_parameter("int8", False).value))
        self.bridge = CvBridge()
        self.pub_p = self.create_publisher(Float32, "/person/p_person", 10)
        self.pub_det = self.create_publisher(String, "/person/detection", 10)
        self.create_subscription(Image, "/camera/image_raw", self._cb, 2)
        self.get_logger().info(f"person detector backend: {self.net.backend}")

    def _cb(self, msg):
        rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
        r = self.net(PILImage.fromarray(rgb) if self.net.backend in ("torchvision", "onnx") else rgb)
        self.pub_p.publish(Float32(data=float(r["p_person"])))
        self.pub_det.publish(String(data=json.dumps(r, default=float)))


def main():
    rclpy.init()
    rclpy.spin(PersonNetNode())
    rclpy.shutdown()
