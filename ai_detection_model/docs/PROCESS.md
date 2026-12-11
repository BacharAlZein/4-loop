# Process guide: build, train, validate, deploy

Step-by-step procedure for reproducing every result in this repository and taking the system onto the robot. Steps
1–7 run on any laptop (no GPU needed). Steps 8–10 are for the robot.

| Step | What | Command | Time (laptop CPU) |
|---|---|---|---|
| 1 | environment | `pip install -r requirements.txt` | — |
| 2 | dataset v2 | `python src/prepare_dataset.py` | 1–2 min (+ 525 MB download, first time only) |
| 3 | train TerrainNet v2 | `python src/train.py` | ~17 min |
| 4 | calibrate, evaluate, export | `python src/calibrate.py`, `python src/evaluate.py --compare-v1`, `python src/export_onnx.py` | 2 min |
| 5 | person detector check | `python src/person_detector.py --source data/processed_v2/test/driveable --limit 40` | 1 min |
| 6 | tests | `python -m pytest -q tests` | 6 s |
| 6b | live models in the HTML sim | `python scripts/sim_ai_server.py` ([LIVE_SIM.md](LIVE_SIM.md)) | runs until stopped |
| 7 | closed-loop mission sim | `python scripts/run_rescue_mission.py` | ~75 s |
| 8 | benchmark | `python src/benchmark.py` | 30 s |
| 9 | robot software install | §9 | — |
| 10 | staged field tests | §10 | — |

## 1. Environment

```bash
python -m venv .venv && source .venv/bin/activate      # Windows: .venv\Scripts\activate
pip install -r requirements.txt
```

Developed with Python 3.14, torch 2.10 (CPU), torchvision 0.25, onnxruntime 1.29, numpy 2.3, scipy 1.17. Python
3.10+ should work.

## 2. Dataset

```bash
python src/prepare_dataset.py                          # v2 -> data/processed_v2/
TERRAIN_MODEL_VERSION=v1 python src/prepare_dataset.py # FYP1 dataset -> data/processed/ (already present)
```

v2 preserves v1's split for every v1 image (see [AI_MODELS.md §2](AI_MODELS.md#2-dataset-v2)). Check:
`python src/dataset.py` prints the class balance and one batch.

## 3. Train

```bash
python src/train.py          # writes outputs/terrain_v2/{checkpoints,plots,metrics}
```

All hyperparameters are in `src/config.py` (the v2 block). To train on Colab, zip `data/processed_v2/`, upload it
together with `src/`, and run `python src/train.py` in a GPU runtime. `notebooks/train_colab.ipynb` still mirrors v1;
running the scripts is simpler than keeping a second copy in sync.

## 4. Calibrate, evaluate, export

```bash
python src/calibrate.py               # temperature T, ECE, reliability diagram, gate sweep
python src/evaluate.py --compare-v1   # metrics + confusion matrices, v1 scored on the same test set
python src/export_onnx.py             # outputs/terrain_v2/onnx/terrain_model.onnx (+ .json metadata)
python src/infer_demo.py --source data/processed_v2/test/impassable   # Figure 6 demo with the temporal gate
```

Order matters: `calibrate.py` writes `calibration.json`, which `evaluate.py` and `export_onnx.py` read.

## 5. Person detector

```bash
python src/person_detector.py --source <folder of images> --limit 40
```

The first run downloads the COCO weights (~13 MB) into the torch cache.

## 6. Tests

```bash
python -m pytest -q tests
```

21 tests: sim geometry, REP-103 conventions, every branch of the decision tree, "camera alone cannot trigger
flight", the temporal gate, ICP accuracy and corridor degeneracy, beam clearance, block steps and mode classification
from a real scan sequence, and the planner needing crouch and crawl, and the mission halting when the camera does not confirm.

## 7. Closed-loop mission simulation

```bash
python scripts/run_rescue_mission.py                 # outputs/mission/
python scripts/run_rescue_mission.py --no-nod --out outputs/mission_ablation_no_nod
python scripts/run_rescue_mission.py --seed 7        # different sensor noise
```

What it does: the HTML sim's collapsed building, the two LiDARs at their real mounts, noisy odometry/IMU/baro/GNSS,
and the full `MorphobotStack` driving a kinematic robot from **estimated** poses only. The two camera networks are
replaced by the HTML sim's own modelled outputs, because a Python sim renders no images. Replanning runs every 20 s.

How to read the outputs (all in `outputs/mission/`):

1. `summary.json`: did it finish (`final_state: report`, `stage_reached: 11`), the victim report, battery used,
   localisation RMSE, map statistics, the plan from the start and its baselines.
2. `events.json`: every state change with its reason, comparable line by line with the HTML sim's stage list.
3. `map_section.png` and `map_3d.png`: the reconstructed 3-D environment.
4. `heatmaps_level0.png` / `heatmaps_level1.png` and `plan.png`: the heatmaps and the path.
5. `timeline.png`, `localisation.png`.
6. Re-plan offline from a saved map:

```python
from morphobot.config import load_config
from morphobot.mapping.io import load_voxel_map
from morphobot.mapping.multilevel import MultiLevelMap
from morphobot.planning.planner import MultiModalPlanner
cfg = load_config()
vm = load_voxel_map("outputs/mission/voxel_map.npz", cfg.mapping)
mlm = MultiLevelMap(vm, cfg)
planner = MultiModalPlanner(mlm, cfg, roi=cfg.mission.roi)
print(planner.plan(cfg.mission.start, 0, cfg.mission.goal[:2], 1).schedule())
print(planner.ascii_row(0, y=0.0))     # D drive, u crouch, c crawl, O opening, f fly, # blocked
```

Reference results (seed 1): mission completes all 12 stages in 128 s of simulated time; battery 5.7 Wh (5.1 %);
localisation RMSE x 7 cm, y 7 cm, z 1 cm; final planar error 14 cm.

**Tuning.** Every threshold is in `configs/morphobot.yaml`, with the sim variable it came from. The ones most worth
revisiting with real data: `decision.flat_tol`, `mapping.max_hit_range`, `mapping.inpaint_radius`,
`planning.fly_risk_factor`, `planning.power_w` (measure them on the robot).

## 8. Benchmark

```bash
python src/benchmark.py      # outputs/benchmark.json
```

Run it on the Jetson Nano and the Pi 5 and put the numbers in the report. The laptop reference is TerrainNet v2
2.1 ms, person detector 42.6 ms, voxel insertion 3.8 ms per scan.

## 9. Robot software install

**Raspberry Pi 5** (Ubuntu 24.04 + ROS 2 Jazzy, or Ubuntu 22.04 + Humble):

```bash
sudo apt install ros-$ROS_DISTRO-tf2-ros ros-$ROS_DISTRO-cv-bridge
git clone <this repo> ~/ai_detection_model && pip install scipy pyyaml onnxruntime
export MORPHOBOT_REPO=~/ai_detection_model
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/YDLIDAR/YDLidar-SDK && (cd YDLidar-SDK && mkdir build && cd build && cmake .. && make && sudo make install)
git clone https://github.com/YDLIDAR/ydlidar_ros2_driver
ln -s ~/ai_detection_model/ros2_ws/src/morphobot_ros .
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
```

Give the two LiDARs fixed device names, because both enumerate as the same USB-serial chip. Write a udev rule keyed
on the USB port path (`udevadm info -a /dev/ttyUSB0 | grep KERNELS`), e.g.

```
# /etc/udev/rules.d/99-ydlidar.rules
KERNEL=="ttyUSB*", KERNELS=="1-1.1", SYMLINK+="ydlidar_top", MODE="0666"
KERNEL=="ttyUSB*", KERNELS=="1-1.2", SYMLINK+="ydlidar_front", MODE="0666"
```

**Jetson Nano**: JetPack 4.6, build jetson-inference, copy `outputs/terrain_v2/onnx/` and build the TensorRT engine
([AI_MODELS.md §8](AI_MODELS.md#8-deployment-on-the-jetson-nano)). Pi and Jetson share one ROS 2 domain over
Ethernet (`export ROS_DOMAIN_ID=7` on both).

**Launch**:

```bash
ros2 launch morphobot_ros morphobot.launch.py
rviz2   # add PointCloud2 /morphobot/map_cloud, Map /morphobot/heatmap/L0/mode_map, Path /morphobot/plan
```

**Still to write** (interfaces are fixed in [ARCHITECTURE.md §7](ARCHITECTURE.md#7-ros-2-deployment)): the mode
executor that turns `/morphobot/cmd_mode` into servo sequences on the Pico and setpoints on the flight controller,
and publishes `/morphobot/robot_status`; and the wheel-odometry / IMU / barometer bridges (Pico serial,
MSP or MAVLink from the FC).

## 10. Staged field testing

This follows the FYP1 report (III.2.5, V.2.3). Each stage has a pass criterion; do not start the next stage until
the current one passes.

| Stage | Setup | Pass criterion |
|---|---|---|
| A. Sensors on the bench | robot on a stand; both LiDARs, camera, IMU | `/scan_top` and `/scan_front` at 10 Hz; static TFs match a tape measure within 1 cm; `/terrain/p_impassable` responds to a wall / an open floor |
| B. Mapping by hand | push the robot along a corridor with a beam (cardboard at 0.48 m) and a row of 10 cm bricks | RViz heatmap shows crouch under the beam and crawl over the bricks; elevation of the bricks within ±1.5 cm |
| C. Ground modes, props removed | drive / crouch / crawl autonomously through the same course | the right mode at each obstacle, stops ≥ 0.6 m before it, `events` match the sim's order |
| D. Transformation, props removed | trigger FLY UP under a mock opening | all safety checks PASS, servo angles verified, no motor spin-up while any check fails |
| E. Tethered hover | props on, tether, open space | take-off / hover / land with the altitude filter within ±5 cm of a measured height |
| F. Full mission | mock two-level course (scaffold platform + opening) | all 12 stages; victim (person or mannequin) reported with floor and position |

Log every run with `ros2 bag record -a`. The same bags can be replayed through `MorphobotStack` offline to tune
thresholds without moving the robot.

## Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| map looks smeared or doubled | bad `T_base_sensor` or wrong LiDAR assigned to top/front | check the udev names and the static TFs against a tape measure |
| floor heights noisy, crawl/drive flicker | IMU attitude lag or far returns | lower `mapping.max_hit_range`; time-sync IMU and scans |
| robot stops at a beam it could crouch under | clearance margin too tight | check `robot.body_half_width`; inspect `heatmaps_level0.png`, clearance panel |
| never leaves CRAWL | flatness test too strict for this floor | raise `decision.flat_tol` slightly; look at `floor_profile` |
| planner returns NO PATH | goal not observed yet, or ROI too tight | normal early in a mission; otherwise check `mission.roi` and `planner.ascii_row()` |
| preflight HOLD | a safety check failed | `events.json` lists the failed checks by name |

## FYP2 final pipeline (v3 models, v3 simulator)

Supersedes steps 2–5 for the final models; the v1/v2 steps above remain valid for reproducing the history.

| Step | What | Command | Time (laptop CPU) |
|---|---|---|---|
| A | synthetic dataset: 8 missions, domain randomisation, auto-labels | `python scripts/capture_sim_dataset.py --episodes 8` | ~17 min |
| B | splits (by mission) + Penn-Fudan (download `PennFudanPed.zip` to `data/raw/pennfudan_dl/` first) | `python scripts/run_v3_pipeline.py --to 1` | seconds |
| C | TerrainNet v3: train, calibrate, evaluate, export FP32 + INT8 | `python scripts/run_v3_pipeline.py --from 2 --to 2` | ~35 min |
| D | PersonNet v3: fine-tune, export ONNX + INT8 (parity check printed) | `python scripts/run_v3_pipeline.py --from 3 --to 3` | ~60 min |
| E | reliability suite | `python scripts/run_v3_pipeline.py --from 4` | ~25 min |
| F | deliverable test: full mission, networks deciding (+ a degradation run) | `python scripts/test_live_sim.py --mode model` | ~4 min each |
| G | docs + report | `python scripts/write_results_docs.py`, `python scripts/build_fyp2_report.py`, `scriptsinish_report.ps1` | ~2 min |

Every step writes a log to `outputs/pipeline_logs/`. A failing step stops the pipeline; resume with `--from N`.
