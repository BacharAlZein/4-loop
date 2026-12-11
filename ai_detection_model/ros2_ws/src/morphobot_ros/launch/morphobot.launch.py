"""Bring up the morphobot autonomy stack.

    export MORPHOBOT_REPO=/home/pi/ai_detection_model
    ros2 launch morphobot_ros morphobot.launch.py

Everything runs on the Raspberry Pi 5: two YDLIDAR T-mini Plus units (ydlidar_ros2_driver, one per USB port),
the Pi camera (camera_ros, publishes /camera/image_raw; camera:=false to use another driver), static transforms
matching configs/morphobot.yaml, the stack node and the two camera nets (ONNX Runtime; run_nets:=false to run them
on another computer on the same ROS domain).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("morphobot_ros")
    lidar_params = os.path.join(share, "config", "tmini_plus.yaml")
    nets = LaunchConfiguration("run_nets")
    cam = LaunchConfiguration("camera")

    def lidar(name, port):
        return Node(package="ydlidar_ros2_driver", executable="ydlidar_ros2_driver_node", name=f"lidar_{name}",
                    parameters=[lidar_params, {"port": port, "frame_id": f"lidar_{name}"}],
                    remappings=[("scan", f"/scan_{name}")])

    def static_tf(child, xyz, rpy):
        return Node(package="tf2_ros", executable="static_transform_publisher", name=f"tf_{child}",
                    arguments=["--x", str(xyz[0]), "--y", str(xyz[1]), "--z", str(xyz[2]),
                               "--roll", str(rpy[0]), "--pitch", str(rpy[1]), "--yaw", str(rpy[2]),
                               "--frame-id", "base_link", "--child-frame-id", child])

    return LaunchDescription([
        DeclareLaunchArgument("run_nets", default_value="true"),
        DeclareLaunchArgument("camera", default_value="true"),
        Node(package="camera_ros", executable="camera_node", name="camera", condition=IfCondition(cam),
             parameters=[{"width": 640, "height": 360}], remappings=[("~/image_raw", "/camera/image_raw")]),
        lidar("top", "/dev/ydlidar_top"),
        lidar("front", "/dev/ydlidar_front"),
        # must match configs/morphobot.yaml -> sensors
        static_tf("lidar_top", (-0.11, 0.0, 0.073), (0.0, 0.0, 0.0)),
        static_tf("lidar_front", (0.20, 0.014, 0.0), (1.5707963, 0.0, 0.0)),
        static_tf("camera", (0.196, -0.035, 0.008), (0.0, 0.1187, 0.0)),
        Node(package="morphobot_ros", executable="stack_node", name="morphobot_stack", output="screen"),
        Node(package="morphobot_ros", executable="terrain_net_node", name="terrain_net", condition=IfCondition(nets)),
        Node(package="morphobot_ros", executable="person_net_node", name="person_net", condition=IfCondition(nets)),
    ])
