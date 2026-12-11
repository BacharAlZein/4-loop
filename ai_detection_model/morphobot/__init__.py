"""Morphobot autonomy stack (FYP2).

Framework-agnostic core used by both the Python simulator (scripts/) and the
ROS 2 nodes (ros2_ws/).  Layers, bottom-up:

    sim/           collapsed-building world (exported from morphobot-sim-v2.0.html),
                   2 x 2-D LiDAR, camera and proprioceptive sensor models
    localization/  2-D ICP scan matching + EKF (odometry, IMU, baro, GNSS)
    mapping/       2-D scans -> 3-D points -> voxel map -> multi-level surface
                   map -> traversability heatmaps
    planning/      multi-modal A* over (cell, level, mode) with energy costs
    perception/    TerrainNet (MobileNetV2, calibrated) + person detector wrappers
    decision/      front-profile analysis, mode decision rules, temporal gates,
                   safety supervisor, mission state machine
    system.py      one-tick pipeline that wires everything together
"""

__version__ = "2.0.0"
