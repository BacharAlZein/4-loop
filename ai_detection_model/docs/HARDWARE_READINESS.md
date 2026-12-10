# Hardware readiness: moving the validated software onto the robot

FYP2 was implemented in simulation because the parts could not be obtained in Lebanon during the project (report
§V.1). This document lists what is ready, the cheapest hardware that runs it, and the steps to bring it up.

## 1. Recommended compute: Raspberry Pi 5 only (+ optional Hailo-8L)

| Option | Runs | Approx. cost | Verdict |
|---|---|---|---|
| **Raspberry Pi 5 (8 GB), CPU, ONNX Runtime** | everything: ROS 2, LiDAR mapping, planning, decision, both networks (INT8) | ~$80 (the Pi is already in the FYP1 architecture) | **recommended baseline**: no extra board, one OS, one power rail |
| Pi 5 + Raspberry Pi AI HAT+ (Hailo-8L, 13 TOPS, PCIe) | the two networks on the NPU, everything else on the CPU | +~$70 | add it only if step 2 below measures < 5 frames/s |
| Pi 5 + NVIDIA Jetson Nano (FYP1 plan) | networks on the Jetson | +$450 | no longer needed: the most expensive item in Table III.1, a second Linux computer to network, power and cool |

Prices are approximate list prices and must be checked with local suppliers. Camera: Raspberry Pi Camera Module 3
(~$25, CSI) or any USB/UVC webcam.

**Why the Pi alone is enough.** TerrainNet is MobileNetV2 at 224 × 224 (~0.3 GMAC), and the detector is
SSDLite320-MobileNetV3 (~0.6 GMAC). Both are exported to ONNX with INT8 copies (static QDQ quantisation, calibrated
on validation frames), the format ONNX Runtime's ARM CPU kernels are optimised for. Measured on the development
laptop CPU (`outputs/reliability/reliability.json` → `deploy`); **re-measure on the Pi 5** with step 2. The decision
logic needs only a few frames per second: at 0.3 m/s the robot moves 6 cm between frames at 5 fps, and the
temporal gate confirms in 4 frames.

## 2. What is ready

| Component | Where | Status |
|---|---|---|
| TerrainNet v3, FP32 + INT8 ONNX, calibration embedded | `outputs/terrain_v3/onnx/` | ready |
| Survivor detector v3, FP32 + INT8 ONNX, anchors, NumPy post-processing | `outputs/person_v3/onnx/`, `morphobot/perception/person_net.py` | ready; parity with PyTorch ≤ 1.2e-6 |
| Runtimes (ONNX Runtime, CPU) | `morphobot/perception/terrain_net.py`, `person_net.py` | ready, default on the robot |
| ROS 2 nodes: terrain net, survivor detector, autonomy stack | `ros2_ws/src/morphobot_ros/` | compile; **not yet run on hardware** |
| Launch: 2 LiDARs, Pi camera (`camera_ros`), static TFs, stack, nets | `launch/morphobot.launch.py` | ready |
| Mapping, localisation, planning, decision, safety, mission | `morphobot/` | validated in simulation + 21 unit tests |
| Mode executor (servo sequences on the Pico, setpoints to the FC) | interface in `docs/ARCHITECTURE.md` §7 | **to write** with the hardware |
| Odometry / IMU / barometer bridges (Pico serial, MSP/MAVLink) | interface in `docs/ARCHITECTURE.md` §7 | **to write** with the hardware |

## 3. Bring-up steps (staged, FYP1 §III.2.5)

1. **Bench (no motors).** Raspberry Pi OS Bookworm 64-bit or Ubuntu 24.04 → ROS 2 Jazzy, `pip install onnxruntime
   numpy scipy pyyaml pillow`, build `ydlidar_ros2_driver` and `camera_ros`, copy the repository, and set
   `MORPHOBOT_REPO`. `ros2 launch morphobot_ros morphobot.launch.py` → both `/scan_*` at 10 Hz, `/camera/image_raw`,
   `/terrain/p_impassable` and `/person/p_person` publishing.
2. **Model timing on the Pi.** `python src/reliability.py --quick --skip robustness,person,temporal` (deployment
   section) or `python src/benchmark.py`. Pass: both networks together ≥ 5 fps on INT8. Otherwise add the AI HAT+,
   compile the ONNX files with the Hailo Dataflow Compiler (x86 Linux PC), and run them with HailoRT.
3. **Real-camera check of the models (most important AI step).** Record 300–500 frames from the robot's camera in
   the test area, label them (driveable / impassable; survivor boxes on a team member or a mannequin lying against
   debris), and run `src/reliability.py` on them. If accuracy is below the simulation results, fine-tune v3 on these
   frames with the same scripts (the photo + sim mixture stays).
4. **Hand-pushed mapping.** Push the robot through a mock corridor (cardboard beam at 0.48 m, 10 cm bricks): the
   heatmaps show crouch and crawl zones.
5. **Ground modes, propellers removed.** Autonomous drive / crouch / crawl; the robot halts at a tall obstacle the
   camera does not confirm.
6. **Transformation, propellers removed.** Servo sequence; every safety check must pass; no motor spin-up when one
   fails.
7. **Tethered hover**, then the **full mission** on a two-level mock course with a mannequin.

## 4. Cost summary

FYP1 Table III.1 total: **$2,145**. FYP2 revision: Jetson Nano removed (−$450), Pi 5 8 GB costed (+$80), camera
costed (+$25), giving **≈ $1,800**, or **≈ $1,870** with the optional AI HAT+.
