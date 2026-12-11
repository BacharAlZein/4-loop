# sim_gz: 3-D LiDAR morphobot in Gazebo (AI search design)

Simulation for the next design: two RoboSense Airy hemispherical 3-D LiDARs (top dome up, bottom dome down),
a front RGB camera and an IMU, in randomised two-storey collapsed buildings. It produces auto-labelled training
data for the AI models, and will run them in the loop.

Runs in WSL Ubuntu 24.04 with Gazebo Harmonic (gz-sim 8) and its Python bindings. No ROS needed yet.

New machine setup (about 30 min, mostly downloads):

```powershell
# Windows: Python packages for the AI side, then WSL + Ubuntu (admin prompt)
python -m pip install torch torchvision pillow numpy matplotlib scikit-learn onnx onnxscript onnxruntime tqdm scipy pyyaml pytest opencv-python
wsl --install -d Ubuntu-24.04 --no-launch
wsl -d Ubuntu-24.04 -u root -- bash /mnt/c/<path>/sim_gz/setup_wsl.sh      # Gazebo Harmonic + Python bindings
wsl -d Ubuntu-24.04 -u root -- bash /mnt/c/<path>/sim_gz/fetch_models.sh   # survivor models into the Fuel cache
```

`gpu_env.sh` (sourced by the launch scripts) makes Gazebo render on the GPU through WSL's D3D12 driver instead of
software (llvmpipe), and picks the discrete GPU by name (`SIM_GPU`, default `5500M`). Check with
`GALLIUM_DRIVER=d3d12 glxinfo -B | grep renderer`.

## Run

```bash
# inside WSL, from this folder
python3 tools/make_textures.py            # once: procedural concrete / plaster / brick / tiles / wood / dust
bash run_sim.sh 3                         # building seed 3, with the Gazebo window
bash run_sim.sh 3 headless                # no window: checks every sensor, saves samples to outputs/check_s3
gz topic -t /cmd_vel -m gz.msgs.Twist -p "linear: {x: 0.3}"      # drive (from another WSL terminal)
```

Capture a dataset (world running headless in the background):

```bash
export GZ_SIM_RESOURCE_PATH=$PWD/models
python3 tools/make_world.py --seed 3
gz sim -s -r --headless-rendering worlds/building_s3.sdf &
cd tools && python3 capture_dataset.py --world ../worlds/building_s3 --n 300 --out ../../data/sim_gz/s3
```

## Files

| Path | What it is |
|---|---|
| `models/morphobot_airy/` | the robot (ground configuration): sensors, skid-steer drive, odometry, ground-truth pose |
| `tools/make_world.py` | random building per seed: door, window, slab hole, partitions, low beam, debris pile, tilted slab, rubble 3-15 cm, 2-4 survivors (lying, standing, slumped, 40% partly buried), random textures and lights. Writes the `.sdf` and a `.json` ground truth |
| `tools/make_textures.py` | procedural textures (NumPy only) |
| `tools/check_sensors.py` | sensor rates and one saved sample of each |
| `tools/capture_dataset.py` | teleports the robot to random poses (55% aimed at a survivor) and saves image, person boxes, both clouds, pose |
| `capture_all.sh` | the full dataset: buildings 100-139 x 300 samples (100-131 train, 132-135 val, 136-139 test) |
| `tools/gz_bridge.py`, `run_mission_sim.sh` | sensor bridge for closed-loop missions: the AI on Windows observes Gazebo from any pose |
| `ai/` | the AI models, their training / testing / export, and the search brain (next section) |

## AI (`ai/`, Windows Python: PyTorch, onnxruntime, SciPy)

```powershell
python sim_gz/ai/run_pipeline.py --wait-capture     # everything, in order, after the capture finishes
```

| Script | What it does | Output |
|---|---|---|
| `common.py` | paths, building-level split, camera model, frames, LiDAR loading (self-hits removed) | |
| `build_index.py` | indexes the captured samples; matches each person box to its survivor (distance, posture, buried); flags slivers as `ignore` | `data/sim_gz/index/` |
| `train_survivor.py` | **PersonNet v4**: SSDLite320-MobileNetV3 from v3 weights, Gazebo buildings + Penn-Fudan real photos, rescue augmentations (zoom, dim light, haze, blur, occluders) | `outputs/person_v4/` |
| `eval_survivor.py` | test buildings: v4 vs v3 vs COCO; gate chosen on validation (<= 1 % false alarms per frame); recall by distance, posture, buried, floor, size; miss / false-alarm galleries | `outputs/person_v4/metrics/test_report.md` |
| `export_survivor.py` | ONNX FP32 + INT8, parity check, TensorRT command for the Jetson | `outputs/person_v4/onnx/` |
| `fusion.py` | camera box + both clouds -> survivor 3-D position; multi-view confirmation map; `--eval` measures the error | `outputs/fusion/` |
| `geometry.py` | exact traversability ground truth from the generator: free / crouch / blocked / drop per 5 cm | `data/sim_gz/trav_cache/` |
| `trav_data.py` | BEV input from both Airy clouds (height bands, overhang, free space from the lower Airy) | |
| `train_trav.py` | **TravNet** (BEV U-Net, 1.2 M parameters): train, test against a height-band rule (unsafe rate, missed hazards), ONNX | `outputs/trav_v1/` |
| `ceiling.py` | upper Airy -> ceiling map: the building's extent (under a ceiling) and the opening between floors, no plan given | |
| `localize.py` | LiDAR scan matching against the robot's own wall map: position from odometry + Airy, no ground truth | |
| `search_env.py` | fast search environment (exact geometry + the networks' measured error rates); `pose_err` = experimental localisation-error model | |
| `policies.py` | frontier baseline, frontier + 360 deg scan baseline, **AI search** (survivor belief map, next best view, multi-view verification, floor changes) | |
| `bench_search.py` | policies over many unseen buildings; `--recall-scale 0.4` for smoke / dust / darkness | `outputs/search/` |
| `gz_mission.py` | closed loop in Gazebo with the real networks (start `run_mission_sim.sh SEED` in WSL first); `--demo` = live dashboard + MP4 + smooth motion; `--odom-drift 0.03` (default) / `--no-slam` | `outputs/search/gz_mission_*` |
| `run_live_eval.ps1` | live missions over several buildings, simulator restarted for each (`stop_sim.sh` stops it) | `outputs/pipeline_logs/gz_auto_s*.log` |
| `dashboard.py` | mission dashboard: 3-D follow view, robot camera with detections, the robot's map, LiDAR + TravNet, survivor belief, status | `..._dashboard.png`, `.mp4` |
| `run_pipeline.py` | runs all of the above in order, one log per step | `outputs/pipeline_logs/sim_gz_*.log` |

Presentation run (after training):

```bash
bash sim_gz/run_mission_sim.sh 137 --demo          # WSL: demo world = same building + follow camera (tools/make_demo_world.py)
python sim_gz/ai/gz_mission.py --seed 137 --demo   # Windows: dashboard window + outputs/search/gz_mission_s137_ai_search.mp4
```

Add `--gui` to the first command to also open the Gazebo 3-D window. The demo world turns gravity off (the robot is moved
kinematically anyway) so the animated flight through the slab hole does not fall; the robot's own sensors are unchanged.

### Fully automatic: what the robot works out for itself

The building plan (`building_s*.json`) is only used to simulate the sensors and to score a mission. The robot
works out everything else from its own sensors:

| What | How | Measured |
|---|---|---|
| where the building is (search area) | `ceiling.py`: cells under a ceiling the upper Airy has seen; outdoors (no return overhead) never becomes search area | 93% of the floor after one pass, 0-6 cells outside |
| the opening between floors | an enclosed, robot-sized patch where upward beams pass the ceiling height and hit the slab / roof above | real Airy scans, 3 test buildings: within 0.1 m of the true opening |
| is the opening still clear (before descending) | TravNet's drop patch over it, seen from the upper floor (too coarse to *find* an opening: up to 1 m too big, one false patch) | safety check only |
| where to land | scan taken while hovering in the opening; a safe spot with >= 1.5 m2 of drivable floor around it | |
| its own position | odometry (3% drift + 1.5 deg/m heading drift in the simulation) corrected by `localize.py` scan matching every 0.5 m; a new floor takes its heading from the outer walls mapped on the other floor | live: 9-23 cm mean, max 47 cm (odometry alone: 5-7 m) |
| is a sighting a real survivor | 3 sightings, 2 viewpoints 0.5 m apart, inside the building's mapped extent (+0.2 m), mean detector score >= 0.8 | live: 0 false reports in 4 buildings |
| safety under position uncertainty | paths keep 0.15 m extra from hazards where they can (a cost, not a hard limit: doorways stay passable) | |

Fusion fix: a LiDAR cluster more than 1 m beyond where the box's bottom edge meets the floor is the wall *behind* a
partly hidden survivor; the locator then takes the cluster at the expected distance or the floor estimate
(test boxes: p90 error 0.90 -> 0.81 m, within 1 m 91.3% -> 92.8%).

### Results

Live closed loop in Gazebo, final code (`run_live_eval.ps1 136 137 138 139`: the 4 test buildings, real
PersonNet / TravNet / fusion / scan matching, 3% odometry drift, no building plan, start inside the door):

| Building | Found | False reports | Unsafe steps | Position error mean / max | Mission |
|---|---|---|---|---|---|
| 136 | 2/2 | 0 | 2 | 18 / 47 cm | 732 s |
| 137 | 3/3 | 0 | 1 | 23 / 39 cm | 601 s |
| 138 | 2/2 | 0 | 3 | 9 / 37 cm | 597 s |
| 139 | 2/2 | 0 | 2 | 13 / 28 cm | 900 s |
| **all** | **9/9** | **0** | **8** | | |

Every mission found the opening itself, flew up and back down on its own decision, and (3 of 4) ended the search
itself. Unsafe steps are counted where the robot really drove (true pose), not along its own estimate.

Fast benchmark, 40 unseen buildings, 15 min budget, no building plan (`outputs/search/bench_report_auto*.md`;
`bench_report_fix*.md` = the same with the plan given, for comparison):

| Policy | Found, normal sensing | All found | Found, recall x0.4 | All found | Unsafe moves (normal / x0.4) |
|---|---|---|---|---|---|
| frontier | 84% | 75% | 63% | 35% | 0 / 0 |
| frontier + 360 deg scan | 90% | 85% | 74% | 52% | 0 / 0 |
| AI search | 97% | 95% | 97% | 95% | 5 / 3 |

With the plan given, the AI search found 98% (normal) and 97% (x0.4); without it, 97% and 97%: working everything
out from its own sensors costs about one survivor in a hundred. The fast benchmark uses the exact position; `--pose-err` (a slowly varying offset of the
whole map) is experimental: it smears walls in a way real scan matching does not, so localisation is judged on
the live runs above.

The detector sees well only up close (recall 98% under 2 m, 32% at 4-6 m), so exploring once is not enough: the AI
search keeps a map of where a survivor could still be and goes back closer to look.

Search rules that matter (search_env.py, policies.py):
* a sighting within 1.5 m (one body length) of a confirmed survivor is the same person, so nobody is reported twice
  (cost: two survivors lying closer than 1.5 m count as one);
* cells the robot has driven over stay traversable and its own track is always a way back, so a wrong scan cannot
  box it in (only the exact track: trusting a 0.3 m band erased wall edges and caused unsafe moves);
* a viewpoint (0.4 m, 30 deg) is counted once: a detector looking again from the same spot repeats its mistake;
* just after a flight, flying straight back must promise twice as much (no ping-pong between floors).

Known limits:
* TravNet was trained only inside buildings and calls the street outside a drop, so live missions start just inside
  the doorway (where the operator puts the robot down); outdoor/entrance captures are needed to start on the street.
* PersonNet sometimes fires on a wooden beam (score ~0.6-0.9); the 0.8 mean-score rule stops it being reported, but
  that rule rests on 9 survivors and 2 false clusters: hard-negative training on beams is the real fix.
* motion is still kinematic (teleport + animation) and odometry drift is simulated; real wheel / IMU odometry and
  the CAD robot with joints come next.

## Sensors (Gazebo topics)

| Topic | Sensor | Notes |
|---|---|---|
| `/lidar_top/points` | Airy, dome up | ceiling, holes, windows, walls |
| `/lidar_bottom/points` | Airy, dome down (rolled 180 deg) | floor, rubble, gaps, drops |
| `/camera` | RGB 640 x 360, 96 deg, pitched 6.8 deg down | |
| `/camera_boxes` | 2-D boxes of labelled objects (label 1 = person), visible part only | simulation-only label source |
| `/imu`, `/odom`, `/ground_truth` | IMU 100 Hz, wheel odometry, true pose | |
| `/cmd_vel` | drive command | |

The Airy runs at 32 x 450 points per sweep for development (integrated graphics); the real sensor is 96 x 900
(`make_world.py --full-res`). On the development laptop (Intel Iris Xe) the sim runs at about 65% real time.

## Findings so far

- **LiDAR blind band.** Each Airy covers a 90 deg hemisphere, so with both mounted flat the lower one sees only below
  its own height (0.19 m above the floor) and the upper one only above 0.41 m: nothing between 0.19 and 0.41 m is
  measured directly, which is exactly the height of debris that stops the robot. TravNet infers it from context
  (a return from the lowest ring already means "taller than a step"), but on the robot consider tilting the lower
  Airy 10-15 deg nose-up, or let the front camera cover that band.
- With a 96 deg lens at the planned mount, the 0.20 m front wheels fill about a quarter of the image (left and
  right edges). On the robot: mount the camera higher or further forward, or use a narrower lens.
- The available human models are all modelled standing; survivors are laid down by rotating them, with the floor
  contact computed from the measured mesh bounds (`PEOPLE` in `make_world.py`).
